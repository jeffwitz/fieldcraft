//! Sharp or finished native volumes use the full three-dimensional parent map.
//! Face sets, SI units, display and live probes follow the regular step.
use super::*;
use column_elasticity::parents::{self, Geometry};
use fieldcraft_mesh::tet::geometry::closest_on_triangle;
use solidcraft_trivariate::{json::parse, section_patches::floor_history::FloorRound};

const ORDER: usize = 8;
const CLAMP_DEPTH: usize = 3;

pub(super) struct Solution {
    geometry: Geometry,
    pub field: parents::Field,
    pub spacing: f64,
}

impl Solution {
    pub fn at(&self, x: [f64; 3], reach: f64) -> Option<column_elasticity::host::Read> {
        let (id, uvw) = self.geometry.locate(x, reach)?;
        let s = self.field.sample(id, uvw).ok()?;
        let t = s.stress;
        Some((s.displacement, [t[0][0], t[1][1], t[2][2], t[0][1], t[0][2], t[1][2]]))
    }
}

// Filter by persistent identity first. Resolve fragments by oriented surface
// witnesses, then compare the integrated area, vector area and first moment.
fn regions(p: &Problem, volumes: &Volumes, g: &Geometry, tag: u32) -> Result<BTreeSet<usize>> {
    use verify::{cross, dot, norm, sub};
    let op = owner(p.part, tag)?;
    let surface = p.part.surface();
    let facets: Vec<_> = surface
        .triangles()
        .iter()
        .zip(surface.tri_face())
        .filter(|(_, t)| **t == tag)
        .map(|(t, _)| t.map(|i| surface.points()[i as usize]))
        .collect();
    let mut ids = BTreeSet::new();
    let mut area = 0.;
    let mut vector = [0.; 3];
    let mut first = [0.; 3];
    for (i, (face, w)) in g.faces.iter().zip(&volumes.body().boundary_regions).enumerate() {
        let line = &w.lineage;
        if line.field("operation_id").and_then(|v| v.text()) != Ok(op.as_str())
            && !line.field("operation_ids").and_then(|v| v.items()).is_ok_and(|ids| ids.iter().any(|id| id.text() == Ok(op.as_str())))
        {
            continue;
        }
        if face.samples.is_empty()
            || !face.samples.iter().all(|&(at, n)| {
                let x = at.map(|d| d * MM);
                facets
                    .iter()
                    .any(|&[a, b, c]| dot(n, cross(sub(b, a), sub(c, a))) > 0. && norm(sub(x, closest_on_triangle(x, a, b, c))) <= 4. * p.tolerance)
            })
        {
            continue;
        }
        ids.insert(i);
        area += face.area * MM.powi(2);
        for j in 0..3 {
            vector[j] += face.vector[j] * MM.powi(2);
            first[j] += face.first[j] * MM.powi(3);
        }
    }
    verify::compare(p, tag, area, vector, first)?;
    Ok(ids)
}

pub(super) fn try_solve(p: &Problem) -> Result<Option<Solved>> {
    let raw = parse(p.history).map_err(refused)?;
    let (source, edit) = match FloorRound::split(&raw).map_err(refused)? {
        Some((source, edit)) => (source, Some(edit)),
        None if matches!(p.resolve, Grading::NativeUniform | Grading::NativeClamps) => (raw, None),
        None => return Ok(None),
    };
    let [bc] = p.supports else { return Err(refused("native volume IGA requires one fixed face")) };
    if bc.fixed != [true; 3] || bc.value != [0.; 3] {
        return Err(refused("native volume IGA requires zero displacement on the entire support"));
    }
    let [loads] = p.loads else { return Err(refused("native volume IGA requires one pressure")) };
    let [Load::Pressure { face, pressure }] = loads.as_slice() else { return Err(refused("select one face for normal pressure on native volumes")) };
    let depth = match p.resolve {
        Grading::Uniform | Grading::NativeUniform => 0,
        Grading::Clamps | Grading::NativeClamps => CLAMP_DEPTH,
        _ => return Err(refused("native volumes support Uniform or Clamps grading")),
    };
    let mut volumes = Volumes::build(&source.to_string()).map_err(refused)?;
    // The edit retains the order of the original faces and appends the
    // blend. Transfer seams in the straight generator before rolling it.
    let tags = BTreeSet::from([bc.face, *face]);
    let cuts = hex::seams::stations(&volumes, p.part, Some(&tags), p.tolerance).map_err(refused)?;
    if let Some(edit) = edit {
        volumes = volumes.with_floor_round(&edit).map_err(refused)?;
    }
    volumes = volumes.with_wall_cuts(cuts).map_err(refused)?;
    let geometry = Geometry::new(volumes.body(), ORDER).map_err(|e| refused(e.to_string()))?;
    verify::geometry(p, geometry.volume, &geometry.boundary)?;
    let fixed = regions(p, &volumes, &geometry, bc.face)?;
    let loaded = regions(p, &volumes, &geometry, *face)?;
    let problem = parents::Problem {
        fixed,
        loaded,
        pressure: *pressure / MPA,
        young: p.material.young / MPA,
        poisson: p.material.poisson,
        spacing: p.spacing / MM,
        depth,
        order: ORDER,
    };
    let field = parents::solve(volumes.body(), &problem).map_err(|e| refused(e.to_string()))?;
    let (area, n) = p.part.area(*face);
    if verify::norm(std::array::from_fn(|i| field.applied[i] + pressure * n[i])) > SAME_AREA * pressure.abs() * area {
        return Err(refused("pressure does not match the host resultant"));
    }
    let reactions = BTreeMap::from([(bc.face, field.reaction)]);
    finish(
        p,
        field.parents,
        field.free,
        field.spans,
        field.energy * MM,
        field.volume * MM.powi(3),
        field.applied,
        field.reaction,
        reactions,
        Live::Parents(Solution { geometry, field, spacing: problem.spacing }),
    )
    .map(Some)
}
