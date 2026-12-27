//! Cross-check the body and every selected face before assembling a system.
use super::*;
use column_elasticity::host::Measures;
use fieldcraft_mesh::tet::geometry::closest_on_triangle;
type Point = [f64; 3];

fn norm(p: Point) -> f64 {
    p.into_iter().map(|x| x * x).sum::<f64>().sqrt()
}
fn sub(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] - b[i])
}
fn bounds(points: &[Point]) -> [Point; 2] {
    let mut b = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
    for p in points {
        for i in 0..3 {
            b[0][i] = b[0][i].min(p[i]);
            b[1][i] = b[1][i].max(p[i]);
        }
    }
    b
}
pub(super) fn body(problem: &Problem, native: &Measures) -> Result<()> {
    let surface = problem.part.surface();
    let points = surface.points();
    let b = bounds(points);
    let extent = norm(sub(b[1], b[0]));
    let host = problem.host_bounds;
    if !(problem.host_volume > 0. && (native.volume * MM.powi(3) - problem.host_volume).abs() <= SAME_AREA * problem.host_volume) {
        return Err(refused("active design and IGA volume disagree"));
    }
    if host.into_iter().zip(b).any(|(x, y)| norm(sub(x, y)) > 4. * problem.tolerance) {
        return Err(refused("host tessellation and active design bounds disagree"));
    }
    let reach = 4. * problem.tolerance;
    let vol = native.volume * MM.powi(3);
    if !reach.is_finite() || !(reach > 0. && extent > 0. && vol > 0.) || (surface.volume() - vol).abs() > SAME_AREA * vol {
        return Err(refused("host and IGA volume disagree"));
    }
    let samples: Vec<_> = native.boundary.iter().map(|p| p.map(|x| x * MM)).collect();
    if bounds(&samples).into_iter().zip(b).any(|(a, h)| norm(sub(a, h)) > reach) {
        return Err(refused("host and IGA bounds disagree"));
    }
    for p in samples {
        let on_surface = surface.triangles().iter().any(|t| {
            let [a, b, c] = t.map(|i| points[i as usize]);
            if (0..3).any(|i| p[i] + reach < a[i].min(b[i]).min(c[i]) || p[i] - reach > a[i].max(b[i]).max(c[i])) {
                return false;
            }
            norm(sub(p, closest_on_triangle(p, a, b, c))) <= reach
        });
        if !on_surface {
            return Err(refused("native boundary outside the host tessellation tolerance"));
        }
    }
    Ok(())
}

pub(super) struct Group {
    pub caps: Vec<Cap>,
    pub area: f64,
    pub centre: Point,
}
pub(super) fn group(problem: &Problem, face: u32, caps: Vec<Cap>, m: &Measures) -> Result<Group> {
    let part = problem.part;
    let (z, _) = level(part, face)?;
    let mut area = 0.;
    let mut first = [0.; 2];
    for &(parent, _) in &caps {
        let s = m.sections.get(&parent).ok_or_else(|| refused("lost native cap measures"))?;
        area += s.area * MM * MM;
        for i in 0..2 {
            first[i] += s.first[i] * MM.powi(3);
        }
    }
    let surface = part.surface();
    let mut host = [0.; 2];
    let facets = part.area(face).0;
    for (tri, id) in surface.triangles().iter().zip(surface.tri_face()) {
        if *id != face {
            continue;
        }
        let [a, b, c] = tri.map(|k| surface.points()[k as usize]);
        let da = sub(b, a);
        let db = sub(c, a);
        let w = (da[0] * db[1] - da[1] * db[0]).abs() / 6.;
        for d in 0..2 {
            host[d] += w * (a[d] + b[d] + c[d]);
        }
    }
    let centre = [first[0] / area, first[1] / area, z];
    let chord_centre = [host[0] / facets, host[1] / facets, z];
    if !(area > 0. && facets > 0. && (area - facets).abs() <= SAME_AREA * area && norm(sub(centre, chord_centre)) <= 4. * problem.tolerance) {
        return Err(refused(format!("face {}: inconsistent area or first moment", part.face_name(face))));
    }
    Ok(Group { caps, area, centre })
}

pub(super) fn face(load: &Load) -> Result<u32> {
    match *load {
        Load::Pressure { face, .. } | Load::Traction { face, .. } | Load::Force { face, .. } => Ok(face),
        Load::Gravity { .. } => Err(refused("gravity on spline volumes")),
    }
}
pub(super) fn apply(problem: &Problem, groups: &BTreeMap<u32, Group>, bc: &mut Conditions) -> Result<([f64; 3], f64)> {
    let mut expected = [0.; 3];
    let mut size = 0.;
    for set in problem.loads {
        // The FCM adapter split a total force by facet area. Recombine it
        // per named load and use one traction over its native area instead.
        let mut force = [0.; 3];
        let mut total = 0.;
        for load in set {
            total += groups[&face(load)?].area;
            if let Load::Force { force: f, .. } = load {
                for d in 0..3 {
                    force[d] += f[d];
                }
            }
        }
        if !(total > 0.) {
            return Err(refused("empty load selection"));
        }
        for load in set {
            let tag = face(load)?;
            let g = &groups[&tag];
            let t = match *load {
                Load::Pressure { pressure, .. } => [0., 0., -pressure * level(problem.part, tag)?.1],
                Load::Traction { traction, .. } => traction,
                Load::Force { .. } => force.map(|x| x / total),
                Load::Gravity { .. } => return Err(refused("unsupported gravity")),
            };
            let resultant = t.map(|x| x * g.area);
            if !g.centre.iter().all(|v| v.is_finite()) {
                return Err(refused("nonfinite load location"));
            }
            size += norm(resultant);
            for d in 0..3 {
                expected[d] += resultant[d];
            }
            for cap in &g.caps {
                let v = bc.traction.entry(*cap).or_insert([0.; 3]);
                for i in 0..3 {
                    v[i] += t[i] / MPA;
                }
            }
        }
    }
    Ok((expected, size))
}
