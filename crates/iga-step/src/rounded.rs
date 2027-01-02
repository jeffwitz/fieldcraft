//! Sharp or finished native volumes use the full three-dimensional parent map.
//! Face sets, SI units, display and live probes follow the regular step.
use super::*;
use column_elasticity::parents::{self, Geometry};
use fieldcraft_mesh::tet::geometry::closest_on_triangle;
use solidcraft_trivariate::{
    json::{Json, parse},
    nurbs_body::WideNurbsBody,
    plane_history::PlaneHistory,
    section_history::{build_from_history, DEFAULT_PIECE_BUDGET},
    section_layout::propose_layered_section,
    section_patches::{
        floor_history::FloorRound,
        solidcraft_columns::{ColumnFrame, Construction},
    },
};

const ORDER: usize = 8;
const CLAMP_DEPTH: usize = 3;
// Insert a midpoint and a quarter point towards each loaded edge.
// The rest of the grid still follows the chosen spacing.
const LOAD_DEPTH: usize = 2;

pub(super) struct Solution {
    pub(super) geometry: Geometry,
    pub field: parents::Field,
    pub bindings: Vec<Binding>,
    pub travel: SurfaceTravel,
    pub spacing: f64,
}

impl Solution {
    /// Preserve the order of the field at the same address used to
    /// read the tensor. Another inverse on a seam may pick a neighbour.
    pub(super) fn at(&self, x: [f64; 3], reach: f64) -> Option<super::LocalReading> {
        let (id, uvw) = self.geometry.locate(x, reach)?;
        let s = self.field.sample(id, uvw).ok()?;
        let t = s.stress;
        let degree = *self.field.degrees().get(id)?.iter().max()?;
        let reading = (s.displacement, [t[0][0], t[1][1], t[2][2], t[0][1], t[0][2], t[1][2]]);
        Some((degree, reading))
    }
}

// Filter by persistent identity first. Resolve fragments by oriented surface
// witnesses, then compare the integrated area, vector area and first moment.
type Facet = [[f64; 3]; 3];
mod continuations;
use continuations::Continuations;

fn regions(
    p: &Problem,
    g: &Geometry,
    tag: u32,
    candidates: &BTreeSet<usize>,
    facets: &[Facet],
    continuations: &mut Continuations<'_>,
) -> Result<BTreeSet<usize>> {
    use verify::{cross, dot, norm, sub};
    let surface = verify::Support::of(p.part, tag);
    let belongs = |i: usize, donor: bool| {
        let Some(face) = g.faces.get(i) else { return false };
        !face.samples.is_empty()
            && face.samples.iter().all(|&(at, n)| {
                let x = at.map(|d| d * MM);
                if !surface.matches(x, n) {
                    return false;
                }
                facets.iter().any(|&tri| {
                    let [a, b, c] = tri;
                    dot(n, cross(sub(b, a), sub(c, a))) > 0.
                        && norm(sub(x, closest_on_triangle(x, a, b, c))) <= 4. * p.tolerance
                        && (!donor || continuations::inside(x, tri))
                })
            })
    };
    if candidates.iter().any(|&i| i >= g.faces.len()) {
        return Err(refused("missing design region"));
    }
    let mut ids = candidates.iter().copied().filter(|&i| belongs(i, false)).collect::<BTreeSet<_>>();
    let check = |ids: &BTreeSet<usize>| {
        let mut area = 0.;
        let mut vector = [0.; 3];
        let mut first = [0.; 3];
        for &i in ids {
            let face = &g.faces[i];
            area += face.area * MM.powi(2);
            for j in 0..3 {
                vector[j] += face.vector[j] * MM.powi(2);
                first[j] += face.first[j] * MM.powi(3);
            }
        }
        (area, verify::compare_facets(p, tag, area, vector, first, facets.iter().copied()))
    };
    let (area, result) = check(&ids);
    // The initial named fragments must themselves be inside the trim.
    // A very narrow adjacent strip inside the distance envelope is not a seed.
    if result.is_err() && surface.is_plane() && area > 0. && area < p.part.area(tag).0 && ids.iter().all(|&i| belongs(i, true)) {
        let before = ids.len();
        continuations.extend(&mut ids, |i| belongs(i, true))?;
        if ids.len() != before {
            check(&ids).1?;
            return Ok(ids);
        }
    }
    result?;
    Ok(ids)
}

type Selection = BTreeMap<u32, BTreeSet<usize>>;

mod windows;

fn owners(body: &WideNurbsBody) -> BTreeMap<&str, BTreeSet<usize>> {
    let mut owners = BTreeMap::<&str, BTreeSet<usize>>::new();
    for (i, w) in body.boundary_regions.iter().enumerate() {
        let line = &w.lineage;
        if let Ok(id) = line.field("operation_id").and_then(|v| v.text()) {
            owners.entry(id).or_default().insert(i);
        }
        if let Ok(ids) = line.field("operation_ids").and_then(|v| v.items()) {
            for id in ids.iter().filter_map(|v| v.text().ok()) {
                owners.entry(id).or_default().insert(i);
            }
        }
        if let Ok(uses) = line.field("source_curve_uses").and_then(|v| v.items()) {
            for id in uses.iter().filter_map(|use_| use_.field("operation_id").and_then(|v| v.text()).ok()) {
                owners.entry(id).or_default().insert(i);
            }
        }
    }
    owners
}

fn selected(p: &Problem, body: &WideNurbsBody, geometry: &Geometry, tags: BTreeSet<u32>) -> Result<Selection> {
    let mut groups = Selection::new();
    let mut owned = BTreeSet::new();
    // One pass over the tessellation and one over design ownership.
    // Repeated loads on a face use the same checked group.
    let mut facets = BTreeMap::<u32, Vec<Facet>>::new();
    let surface = p.part.surface();
    for (tri, &tag) in surface.triangles().iter().zip(surface.tri_face()) {
        if tags.contains(&tag) {
            let [Some(a), Some(b), Some(c)] = tri.map(|i| surface.points().get(i as usize).copied()) else {
                return Err(refused("missing surface vertex"));
            };
            facets.entry(tag).or_default().push([a, b, c]);
        }
    }
    let owners = owners(body);
    let all_regions = (0..geometry.faces.len()).collect::<BTreeSet<_>>();
    let mut continuations = Continuations::new(body);
    for tag in tags {
        let op = owner(p.part, tag)?;
        let triangles = facets.get(&tag).ok_or_else(|| refused("selected face has no surface facets"))?;
        let ids = if let Some(candidates) = owners.get(op.as_str()) {
            match regions(p, geometry, tag, candidates, triangles, &mut continuations) {
                Ok(ids) if !ids.is_empty() => ids,
                _ => {
                    let mut full_search = Continuations::new(body);
                    regions(p, geometry, tag, &all_regions, triangles, &mut full_search)?
                }
            }
        } else {
            // The selected host face is the identity. Cap regions and explicitly
            // unmapped side regions have no source owner, so verify all patches
            // against its support, oriented facets, area and first moment.
            regions(p, geometry, tag, &all_regions, triangles, &mut continuations)?
        };
        if !ids.is_disjoint(&owned) {
            return Err(refused("multiple face owners for a native boundary"));
        }
        owned.extend(ids.iter().copied());
        groups.insert(tag, ids);
    }
    Ok(groups)
}

// A vertical sharp history can retain its original column analysis.
// All other tool frames require the world-space parent map even when no
// edge treatment follows. Frame detection does not build the solid.
fn parent_operations(history: &str, resolve: Grading) -> Result<Option<(Json, Option<FloorRound>)>> {
    let raw = parse(history).map_err(refused)?;
    if let Some((source, edit)) = FloorRound::split(&raw).map_err(refused)? {
        return Ok(Some((source, Some(edit))));
    }
    if !matches!(resolve, Grading::NativeUniform | Grading::NativeClamps | Grading::NativeEdges | Grading::NativeLoads)
        && matches!(ColumnFrame::align(&raw), Ok((frame, _)) if frame == ColumnFrame::default())
    {
        return Ok(None);
    }
    // A failed frame check is not an admission. The kernel alone decides
    // whether a spatial construction exists and validates every operation.
    Ok(Some((raw, None)))
}

fn native_grading(resolve: Grading) -> Result<(usize, parents::Grading)> {
    let supports = |shoulders| parents::Grading::Supports { shoulders };
    match resolve {
        Grading::Uniform | Grading::NativeUniform => Ok((0, supports(false))),
        Grading::Clamps | Grading::NativeClamps => Ok((CLAMP_DEPTH, supports(false))),
        Grading::NativeEdges => Ok((CLAMP_DEPTH, supports(true))),
        Grading::NativeLoads => Ok((LOAD_DEPTH, parents::Grading::SurfaceLoads)),
        _ => Err(refused("choose uniform, clamps, native_edges or native_loads for native volumes")),
    }
}

pub(super) fn uses_parents(history: &str, resolve: Grading) -> Result<bool> {
    let raw = parse(history).map_err(refused)?;
    let planar_section = matches!(
        resolve,
        Grading::Uniform
            | Grading::Clamps
            | Grading::NativeUniform
            | Grading::NativeClamps
            | Grading::NativeEdges
            | Grading::NativeLoads
    ) && PlaneHistory::read(&raw).is_ok();
    let native = planar_section || parent_operations(history, resolve)?.is_some();
    if native {
        native_grading(resolve)?;
    }
    Ok(native)
}

pub(super) fn check_supports(supports: &[Support]) -> Result<()> {
    if supports.is_empty() || supports.iter().any(|bc| !bc.fixed.contains(&true) || bc.value.iter().any(|v| !v.is_finite())) {
        return Err(refused("native volume IGA requires finite displacement components on each support"));
    }
    Ok(())
}

fn selection(groups: &Selection, tag: u32) -> Result<&BTreeSet<usize>> {
    groups.get(&tag).ok_or_else(|| refused("missing native face selection"))
}

// The grid adapter has already apportioned a total force over display facets.
// Recover this one named total before the kernel distributes it by native area.
fn surface_load(set: &[Load], groups: &Selection) -> Result<(BTreeSet<usize>, parents::Load)> {
    let first = set.first().ok_or_else(|| refused("empty native load selection"))?;
    let mut ids = BTreeSet::new();
    let mut total = [0.; 3];
    for load in set {
        let tag = verify::face(load).ok_or_else(|| refused("invalid gravity group"))?;
        let selected = selection(groups, tag)?;
        if !ids.is_disjoint(selected) {
            return Err(refused("repeated face in one native load"));
        }
        ids.extend(selected.iter().copied());
        match (first, load) {
            (Load::Force { .. }, Load::Force { force, .. }) => {
                for (sum, component) in total.iter_mut().zip(force) {
                    *sum += component;
                }
            }
            (Load::Pressure { pressure: a, .. }, Load::Pressure { pressure: b, .. }) if a == b => (),
            (Load::Traction { traction: a, .. }, Load::Traction { traction: b, .. }) if a == b => (),
            _ => return Err(refused("expected one uniform load per named set")),
        }
    }
    let kind = match *first {
        Load::Force { .. } => parents::Load::Force(total),
        Load::Pressure { pressure, .. } => parents::Load::Pressure(pressure / MPA),
        Load::Traction { traction, .. } => parents::Load::Traction(traction.map(|x| x / MPA)),
        Load::Gravity { .. } => return Err(refused("invalid gravity group")),
    };
    Ok((ids, kind))
}

fn study(p: &Problem, groups: &Selection, depth: usize) -> Result<parents::Study> {
    let fixed = p.supports.iter().map(|bc| selection(groups, bc.face).cloned()).collect::<Result<_>>()?;
    let mut body_force = [0.; 3];
    let mut loads = Vec::new();
    for set in p.loads {
        if let [Load::Gravity { acceleration }] = set.as_slice() {
            let density = p.material.density;
            if !(density.is_finite() && density > 0.) {
                return Err(refused("gravity requires positive mass density"));
            }
            for (b, a) in body_force.iter_mut().zip(acceleration) {
                *b += a * density * MM.powi(3);
            }
        } else {
            loads.push(surface_load(set, groups)?);
        }
    }
    Ok(parents::Study {
        fixed,
        loads,
        body_force,
        young: p.material.young / MPA,
        poisson: p.material.poisson,
        spacing: p.spacing / MM,
        depth,
        order: ORDER,
    })
}

// Compare each assembled load separately with the original, unrefined
// geometry. A correct total alone could mask a force on the wrong wall.
fn check_integrals(study: &parents::Study, g: &Geometry, field: &parents::Field) -> Result<()> {
    use verify::{cross, norm, sub};
    let mut total = study.body_force.map(|b| b * field.volume);
    let mut scale = norm(total);
    let radius = g.boundary.iter().map(|&x| norm(x)).fold(0., f64::max);
    if study.loads.len() != field.resultants.len() {
        return Err(refused("lost a native surface load"));
    }
    for ((ids, load), result) in study.loads.iter().zip(&field.resultants) {
        let mut area = 0.;
        let mut vector = [0.; 3];
        let mut first = [0.; 3];
        let mut normal_moment = [0.; 3];
        for &id in ids {
            let face = g.faces.get(id).ok_or_else(|| refused("unknown native boundary"))?;
            area += face.area;
            for d in 0..3 {
                vector[d] += face.vector[d];
                first[d] += face.first[d];
                normal_moment[d] += face.normal_moment[d];
            }
        }
        let (force, moment, size, tolerance) = match *load {
            parents::Load::Force(f) => (f, cross(first.map(|x| x / area), f), norm(f), FORCE_BALANCE),
            parents::Load::Traction(t) => (t.map(|x| x * area), cross(first, t), norm(t) * area, SAME_AREA),
            parents::Load::Pressure(p) => (vector.map(|x| -p * x), normal_moment.map(|x| -p * x), p.abs() * area, SAME_AREA),
        };
        if !(norm(sub(result.force, force)) <= tolerance * size && norm(sub(result.moment, moment)) <= SAME_AREA * size * radius) {
            return Err(refused("native load force or moment disagrees with the selection"));
        }
        scale += size;
        for (sum, f) in total.iter_mut().zip(result.force) {
            *sum += f;
        }
    }
    if !(norm(sub(field.applied, total)) <= FORCE_BALANCE * scale && (field.volume - g.volume).abs() <= SAME_AREA * g.volume) {
        return Err(refused("native load integral or volume mismatch"));
    }
    Ok(())
}

pub(super) fn try_solve(p: &Problem, automatic: bool) -> Result<Option<Solved>> {
    let Some((source, edit)) = parent_operations(p.history, p.resolve)? else {
        return Ok(None);
    };
    check_supports(p.supports)?;
    let (depth, target) = native_grading(p.resolve)?;
    let tags = p.supports.iter().map(|bc| bc.face).chain(p.loads.iter().flatten().filter_map(verify::face)).collect();
    let (mut body, route, bound, contacts) = construct(p, source, edit, &tags)?;
    let mut geometry = Geometry::new(&body, ORDER).map_err(|e| refused(e.to_string()))?;
    verify::geometry(p, geometry.volume, &geometry.boundary, &body)?;
    let groups = match selected(p, &body, &geometry, tags.clone()) {
        Ok(groups) => groups,
        Err(cause) => {
            if !windows::partition(p, &tags, &mut body, &geometry)? {
                return Err(cause);
            }
            geometry = Geometry::new(&body, ORDER).map_err(|e| refused(e.to_string()))?;
            verify::geometry(p, geometry.volume, &geometry.boundary, &body)?;
            selected(p, &body, &geometry, tags)?
        }
    };
    let problem = study(p, &groups, depth)?;
    let values: Vec<_> = p.supports.iter().map(|bc| std::array::from_fn(|i| bc.fixed[i].then_some(bc.value[i] / MM))).collect();
    let (field, spacing) = if automatic {
        parents::solve_automatic(&body, &problem, &values, target)
    } else {
        parents::solve_targeted(&body, &problem, &values, target).map(|field| (field, problem.spacing))
    }
    .map_err(|e| refused(e.to_string()))?;
    let sized = Problem { spacing: if spacing == problem.spacing { p.spacing } else { spacing * MM }, ..*p };
    let p = &sized;
    check_integrals(&problem, &geometry, &field)?;
    let bindings = transfer::bind(p, &geometry, &field, groups)?;
    let peak = field.exterior_displacement().map_err(|e| refused(e.to_string()))?;
    let travel = travel(p, &body, &geometry, &bindings, peak);
    let reactions = p.supports.iter().map(|bc| bc.face).zip(field.reactions.iter().copied()).collect();
    let mut result = finish(
        p,
        field.parents,
        field.free,
        field.spans,
        field.energy * MM,
        field.volume * MM.powi(3),
        field.applied,
        field.reaction,
        reactions,
        Live::Parents(Arc::new(Solution { geometry, field, bindings, travel, spacing })),
    )?;
    result.construction = route;
    result.profile_bound_mm = bound;
    result.contacts = contacts;
    Ok(Some(result))
}

fn travel(p: &Problem, body: &WideNurbsBody, g: &Geometry, bindings: &[Binding], peak: parents::BoundaryPeak) -> SurfaceTravel {
    // A vertex alone does not identify a face. Reuse an audited trace or
    // verify the complete owner face of the winning window. A region can
    // cross an unselected host seam. In that case keep the native address.
    let region = peak.region;
    let face = bindings.iter().find(|f| f.regions.contains(&region)).map(|f| f.tag).or_else(|| {
        let map = owners(body);
        let tags = p.part.surface().tri_face().iter().copied().collect::<BTreeSet<_>>();
        let mut matches = tags.into_iter().filter(|&tag| {
            let Ok(op) = owner(p.part, tag) else { return false };
            map.get(op.as_str()).is_some_and(|ids| ids.contains(&region))
                && selected(p, body, g, BTreeSet::from([tag])).is_ok_and(|set| set[&tag].contains(&region))
        });
        let tag = matches.next()?;
        matches.next().is_none().then_some(tag)
    });
    SurfaceTravel {
        value: peak.value * MM,
        at: peak.position.map(|x| x * MM),
        displacement: peak.displacement.map(|x| x * MM),
        face,
        parent: peak.parent,
        region,
        uvw: peak.uvw,
        upper_estimate: peak.upper_estimate * MM,
        relative_gap: peak.relative_gap(),
        complete: peak.complete(),
        subdivisions: peak.subdivisions,
    }
}

fn planar_section_body(document: &Json) -> std::result::Result<Option<(WideNurbsBody, String)>, String> {
    let history = match PlaneHistory::read(document) {
        Ok(history) => history,
        Err(_) => return Ok(None),
    };
    let input = propose_layered_section(&history).map_err(|error| error.to_string())?;
    let (built, certificate) =
        build_from_history(&input, document, DEFAULT_PIECE_BUDGET).map_err(|error| error.to_string())?;
    let body = WideNurbsBody::from_json(&built.body.to_json()).map_err(|error| error.to_string())?;
    Ok(Some((body, format!("{:.3e}", certificate.maximum_deviation_mm))))
}

fn construct(
    p: &Problem,
    source: Json,
    edit: Option<FloorRound>,
    tags: &BTreeSet<u32>,
) -> Result<(WideNurbsBody, &'static str, Option<String>, crate::ContactBounds)> {
    use solidcraft_trivariate::section_patches::solidcraft_columns::{FinishRoute, GeometryReview};
    let section_error = if edit.is_none() {
        match planar_section_body(&source) {
            Ok(Some((body, bound))) => {
                return Ok((body, "section_layout", Some(bound), crate::ContactBounds::default()));
            }
            Ok(None) => None,
            Err(error) => Some(error),
        }
    } else {
        None
    };
    let plan = Construction::from_operations(source, edit).map_err(|error| {
        let existing = error.to_string();
        match section_error.as_deref() {
            Some(section) => refused(format!("section layout: {section}; existing construction: {existing}")),
            None => refused(existing),
        }
    })?;
    let (route, bound) = plan.description();
    let joints = plan.sketch_joints().map_err(refused)?;
    // Geometry is chosen once by the kernel. A seam or host failure
    // must not be reinterpreted as a reason to try another partition.
    let candidate = Volumes::from_plan(plan, |frame, v| hex::seams::in_frame(frame, v, p.part, Some(tags), p.tolerance)).map_err(refused)?;
    let evidence = candidate.contact_evidence(joints);
    let sketch_contacts = (!evidence.items().map_err(refused)?.is_empty()).then(|| evidence.to_string());
    match candidate {
        GeometryReview::Primary(placed, records) => {
            let construction = if section_error.is_some() {
                "section_layout_fallback"
            } else {
                match placed.route {
                    FinishRoute::Sharp => route,
                    FinishRoute::Compact => "compact",
                    FinishRoute::Layers => "edge_layers",
                }
            };
            let mut bounds = crate::ContactBounds::summarize(&records);
            bounds.sketch_contacts = sketch_contacts;
            Ok((placed.body, construction, bound, bounds))
        }
        GeometryReview::Transition(review) => {
            let bound = review.profile_bound_mm.as_ref().map(ToString::to_string);
            let bounds = crate::ContactBounds {
                sketch_contacts,
                count: review.changes.len(),
                max_mm2: review.maximum_movement_squared().map(|v| v.to_string()),
                material_guides: review.material_guides.into_iter().map(crate::guides::material_guide).collect::<Result<_>>()?,
            };
            let construction = if section_error.is_some() {
                "section_layout_fallback"
            } else if review.rails.is_empty() {
                "column_transition"
            } else {
                "tangent_rail"
            };
            Ok((review.body, construction, bound, bounds))
        }
    }
}
