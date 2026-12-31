//! The isogeometric step: one body of a design, solved on the spline volumes its own history
//! makes, with no mesh. It reads the model as the grid step does (`fieldcraft_fcm_step`): the
//! same sets of whole faces, material, supports and loads, and the same sampled surface.
//!
//! Every number in and out is SI. The volumes and their solver work in mm, N and MPa.

mod guides;
pub use guides::MaterialGuide;
mod rounded;
mod transfer;
pub use transfer::{Binding, Coefficient, TracePage, TraceWindow};
mod verify;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use column_elasticity::host::{Cap, Conditions, Exposed, Field, Surface, Volumes};
use fieldcraft_fcm::{Load, Material, Support};
use fieldcraft_fcm_step::sampled::{self, Read, Sampled};
use fieldcraft_fcm_step::{Error, Part, Peak, Result};
use fieldcraft_model::{short, steps::Grading};

const MM: f64 = 1e-3;
const MPA: f64 = 1e6;
/// Initial automatic spacing as a fraction of the body's diagonal.
pub const RELATIVE_SPACING: f64 = 1.0 / 24.0;
/// Minimum displacement degree. A native parent can require more.
pub const DEGREE: usize = 3;
/// A host face and the caps found on it agree in area within this part of it: the host's is
/// that of its facets.
const SAME_AREA: f64 = 5e-3;
const FORCE_BALANCE: f64 = 1e-8;

/// Keep the default verification tessellation fine enough to measure
/// cylinder-bounded cuts even on a very coarse analysis grid. For chord
/// sagitta h, the area deficit of a circle is at most that of its inner
/// disk of radius R-h. Clipped caps still need the actual moment checks.
pub fn verification_chord(radius: f64) -> f64 {
    radius * (SAME_AREA / 2.)
}

pub struct Problem<'a> {
    pub part: &'a Part,
    pub host_volume: f64,
    pub host_bounds: [[f64; 3]; 2],
    pub material: &'a Material,
    /// The design's history, as `timeline.export_script` gives it.
    pub history: &'a str,
    pub supports: &'a [Support],
    pub loads: &'a [Vec<Load>],
    pub spacing: f64,
    /// Selects the analysis edges for additional cubic knots.
    pub resolve: Grading,
    /// The chordal tolerance of the part's surface.
    pub tolerance: f64,
    pub at: &'a [[f64; 3]],
}

/// Immutable live solution shared with the host for reference-coordinate probes.
/// Identity matters for stale plots. No stiffness matrix or factorisation is kept.
#[derive(Clone)]
pub struct NativeField(Live);

// Share the selected payload in one allocation of its own size. Live
// probes clone only the tagged handle and retain its solve identity.
#[derive(Clone)]
enum Live {
    Columns(Arc<Field>),
    Parents(Arc<rounded::Solution>),
}
type LocalReading = (usize, column_elasticity::host::Read);
impl Live {
    fn read(&self, x: [f64; 3], reach: f64) -> Option<LocalReading> {
        let at = x.map(|c| c / MM);
        let (degree, (u, s)) = match self {
            Self::Columns(f) => (DEGREE, f.at(at, reach)?),
            Self::Parents(f) => f.at(at, reach)?,
        };
        Some((degree, (u.map(|v| v * MM), s.map(|v| v * MPA))))
    }
}

/// Display target for each endpoint of an edge. A native chart can
/// carry different orders in its three directions. Use their maximum
/// since the surface triangle need not follow a parameter line.
fn display_read(base: f64, sample: Option<LocalReading>) -> (f64, Read) {
    match sample {
        Some((degree, value)) => (base / degree as f64, Some(value)),
        None => (f64::INFINITY, None),
    }
}
impl std::fmt::Debug for NativeField {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NativeField")
            .field(
                "unknowns",
                &match &self.0 {
                    Live::Columns(f) => f.unknowns(),
                    Live::Parents(f) => f.field.free,
                },
            )
            .finish()
    }
}
impl PartialEq for NativeField {
    fn eq(&self, other: &Self) -> bool {
        match (&self.0, &other.0) {
            (Live::Columns(a), Live::Columns(b)) => Arc::ptr_eq(a, b),
            (Live::Parents(a), Live::Parents(b)) => Arc::ptr_eq(a, b),
            _ => false,
        }
    }
}
/// Largest displacement norm found on the native exterior, in SI.
/// The upper estimate concerns the discrete spline only. The reported
/// location is an evaluated point and may be shared by several faces.
#[derive(Clone, Copy, Debug)]
pub struct SurfaceTravel {
    pub value: f64,
    pub at: [f64; 3],
    pub displacement: [f64; 3],
    pub parent: usize,
    pub region: usize,
    pub uvw: [f64; 3],
    pub face: Option<u32>,
    pub upper_estimate: f64,
    pub relative_gap: f64,
    pub complete: bool,
    pub subdivisions: usize,
}

/// A parent index and both ends of a closed interval in its parameters.
pub type ParentRail = (usize, [[f64; 3]; 2]);

impl NativeField {
    /// Independent of the triangles used for the colour plot.
    pub fn exterior_travel(&self) -> Option<SurfaceTravel> {
        match &self.0 {
            Live::Parents(f) => Some(f.travel),
            Live::Columns(_) => None,
        }
    }

    /// Distinguish the volume solver from the reference column discretization.
    pub fn parent_vertices(&self) -> Option<&[(usize, [f64; 3])]> {
        match &self.0 {
            Live::Columns(_) => None,
            Live::Parents(f) => Some(&f.field.singular_vertices),
        }
    }

    /// Simple transverse zeros of extruded sketch contacts. One geometric
    /// rail can occupy multiple successive knot spans on the same parent.
    pub fn parent_rails(&self) -> Option<&[ParentRail]> {
        match &self.0 {
            Live::Columns(_) => None,
            Live::Parents(f) => Some(&f.field.singular_rails),
        }
    }

    /// Actual degree range across all directions and Gauss rule range
    /// across all parents. A native blend need not be cubic.
    pub fn parent_ranges(&self) -> Option<([usize; 2], [usize; 2])> {
        fn bounds(values: impl Iterator<Item = usize>) -> [usize; 2] {
            values.fold([usize::MAX, 0], |[a, b], v| [a.min(v), b.max(v)])
        }
        let Live::Parents(f) = &self.0 else {
            return None;
        };
        Some((bounds(f.field.degrees().iter().flatten().copied()), bounds(f.field.quadrature_orders().iter().copied())))
    }

    fn spacing_mm(&self) -> f64 {
        match &self.0 {
            Live::Columns(f) => f.spacing(),
            Live::Parents(f) => f.spacing,
        }
    }

    /// Base spacing used to construct the field, in metres. Grading and
    /// geometric breaks can introduce shorter individual intervals.
    pub fn base_spacing(&self) -> f64 {
        self.spacing_mm() * MM
    }

    /// The edge option produced exactly the support-only knot vectors.
    pub fn redundant_edges(&self) -> bool {
        matches!(&self.0, Live::Parents(f) if f.field.redundant_edges)
    }

    /// At a certified vertex or rail zero, retain the displacement without
    /// reporting a stress from the last nonsingular inverse iterate.
    pub fn isolated_displacement(&self, x: [f64; 3]) -> Option<[f64; 3]> {
        let Live::Parents(f) = &self.0 else {
            return None;
        };
        let reach = f64::EPSILON.sqrt() * self.spacing_mm();
        let (id, uvw) = f.geometry.singular_address(x.map(|a| a / MM), reach)?;
        let (_, u) = f.field.position_and_displacement(id, uvw).ok()?;
        Some(u.map(|a| a * MM))
    }

    /// SI query. Display tessellation tolerance must not bridge a gap in a path or a point probe.
    pub fn at(&self, x: [f64; 3]) -> Read {
        self.0.read(x, f64::EPSILON.sqrt() * self.spacing_mm()).map(|(_, value)| value)
    }
}
/// Displaced Boolean intersections, or moved polygon endpoints for
/// column_transition. The two sources of motion never combine.
/// The figures exclude arc repair and any analysis or meshing error.
#[derive(Default)]
pub struct ContactBounds {
    pub count: usize,
    /// Exact rational upper bound on the largest squared movement in mm².
    pub max_mm2: Option<String>,
    /// Optional JSON array of sketch constraints witnessed by this construction.
    /// Curve identities describe the input. They do not designate analysis faces.
    pub sketch_contacts: Option<String>,
    /// Original owners and the two final analysis supports for host comparison.
    pub material_guides: Vec<MaterialGuide>,
}

impl ContactBounds {
    fn summarize(records: &[solidcraft_trivariate::section_patches::columns::Contact]) -> Self {
        Self {
            count: records.len(),
            sketch_contacts: None,
            material_guides: Vec::new(),
            max_mm2: records.iter().map(|r| &r.bound_mm2).max().map(|v| v.to_string()),
        }
    }
    pub fn warning(&self) -> Option<String> {
        (self.count != 0).then(|| format!(
            "Adjusted {} Boolean intersection(s) within local limits. See contact_bound_mm2 for the squared displacement bound. Check the original shape near these contacts.",
            self.count
        ))
    }
}

pub struct Solved {
    pub contacts: ContactBounds,
    /// Actual sizing input in metres, including any automatic adjustment.
    pub spacing: f64,
    pub construction: &'static str,
    pub profile_bound_mm: Option<String>,
    pub native: NativeField,
    pub volumes: usize,
    pub unknowns: usize,
    pub spans: usize,
    pub strain_energy: f64,
    pub volume: f64,
    pub applied_total: [f64; 3],
    pub reaction_total: [f64; 3],
    /// The reaction of every supported face, by tag.
    pub reactions: Vec<(u32, [f64; 3])>,
    pub sampled: Sampled<Read>,
    pub point_faces: Vec<Option<u32>>,
    pub points: Vec<Read>,
    pub max_von_mises: Option<Peak>,
    /// Maximum among display samples. For parent volumes the step reports
    /// the result of NativeField::exterior_travel separately.
    pub max_displacement: Option<Peak>,
}

fn refused(m: impl Into<String>) -> Error {
    Error::Refused(m.into())
}

/// The face's height and the sign of its outward normal along z, refused unless horizontal.
fn level(part: &Part, face: u32) -> Result<(f64, f64)> {
    let name = part.face_name(face);
    let sign = match part.plane_normal(face) {
        Some([x, y, z]) if x.abs() < 1e-9 && y.abs() < 1e-9 => z.signum(),
        _ => {
            return Err(refused(format!("face `{}` is not a horizontal cap", short(&name))));
        }
    };
    let surface = part.surface();
    let z = surface
        .triangles()
        .iter()
        .zip(surface.tri_face())
        .find(|(_, tag)| **tag == face)
        .and_then(|(t, _)| surface.points().get(t[0] as usize))
        .map(|p| p[2])
        .ok_or_else(|| Error::Params(format!("the surface has no face `{}`", short(&name))))?;
    Ok((z, sign))
}

fn holds(part: &Part, face: u32, x: [f64; 2]) -> bool {
    let surface = part.surface();
    surface.triangles().iter().zip(surface.tri_face()).filter(|(_, tag)| **tag == face).any(|(t, _)| {
        let p = t.map(|i| surface.points().get(i as usize).copied().unwrap_or([f64::NAN; 3]));
        let side = |a: [f64; 3], b: [f64; 3]| (b[0] - a[0]) * (x[1] - a[1]) - (b[1] - a[1]) * (x[0] - a[0]);
        let s = [side(p[0], p[1]), side(p[1], p[2]), side(p[2], p[0])];
        s.iter().all(|v| *v >= 0.0) || s.iter().all(|v| *v <= 0.0)
    })
}

fn owner(part: &Part, face: u32) -> Result<String> {
    let tag = part.face_name(face);
    let id = tag
        .strip_prefix('F')
        .and_then(|v| v.split_once(':'))
        .and_then(|(id, _)| id.parse::<u64>().ok())
        .ok_or_else(|| refused(format!("face {tag} has no feature identity")))?;
    Ok(format!("feature-{id}"))
}

/// The caps of the volumes that lie on host face `face`.
fn caps(part: &Part, exposed: &[Exposed], face: u32) -> Result<(Vec<Cap>, f64)> {
    let (z, sign) = level(part, face)?;
    let owner = owner(part, face)?;
    let found: Vec<Cap> = exposed
        .iter()
        .filter(|e| e.operations.contains(&owner))
        .filter(|e| e.cap.1 == (sign > 0.0) && (e.point[2] * MM - z).abs() < 1e-9 && holds(part, face, [e.point[0] * MM, e.point[1] * MM]))
        .map(|e| e.cap)
        .collect();
    if found.is_empty() {
        return Err(refused(format!("face `{}` has no cap of the volumes on it", short(&part.face_name(face)))));
    }
    Ok((found, sign))
}

/// Use the actual geometry route for both the live preview and solve.
pub fn uses_parents(history: &str, resolve: Grading) -> Result<bool> {
    rounded::uses_parents(history, resolve)
}

/// Inspect the active geometry sets before building the spline volumes.
pub fn check_selections(part: &Part, supports: &[Support], loads: &[Vec<Load>], resolve: Grading, native: bool) -> Result<()> {
    if native {
        rounded::check_supports(supports)?;
    }
    let loaded: BTreeSet<_> = loads.iter().flatten().filter_map(verify::face).collect();
    if resolve == Grading::NativeLoads && loaded.is_empty() {
        return Err(refused("Refining loaded face edges requires a pressure, traction or force. Choose Uniform for gravity alone"));
    }
    let mut upper = false;
    for face in loaded.iter().copied().chain(supports.iter().map(|s| s.face)) {
        owner(part, face)?;
        if verify::horizontal(part, face) {
            upper |= loaded.contains(&face) && level(part, face)?.1 > 0.;
        } else {
            verify::check_wall(part, face, native)?;
        }
        if loaded.contains(&face) && supports.iter().any(|b| b.face == face && b.fixed == [true; 3]) {
            return Err(refused(format!("load on fully prescribed face {}", part.face_name(face))));
        }
    }
    if resolve == Grading::Steps && !upper {
        return Err(refused("At loaded steps needs a loaded upper face. Use Uniform for side loads or gravity alone"));
    }
    Ok(())
}

/// Solves one body.
pub fn solve(problem: &Problem) -> Result<Solved> {
    solve_sized(problem, false)
}

/// Start at the default spacing and let native volumes size the field
/// within the sparse assembly budget. Explicit spacing never enters here.
pub fn solve_automatic(problem: &Problem) -> Result<Solved> {
    solve_sized(problem, true)
}

fn solve_sized(problem: &Problem, automatic: bool) -> Result<Solved> {
    let Problem { part, material, .. } = *problem;
    if let Some(result) = rounded::try_solve(problem, automatic)? {
        return Ok(result);
    }
    let volumes = Volumes::build(problem.history).map_err(|e| {
        refused(format!("the spline volumes of body `{}` (solve.static.grid solves it without them): {}", short(part.name()), e.trim()))
    })?;

    let mut owner = BTreeMap::new();
    let mut selected = BTreeMap::new();
    let mut loaded = BTreeSet::new();
    let mut conditions = Conditions::default();
    let loads: BTreeSet<_> = problem.loads.iter().flatten().filter_map(verify::face).collect();
    let mut tags = loads.clone();
    tags.extend(problem.supports.iter().map(|s| s.face));
    let volumes = hex::seams::resolve(volumes, part, Some(&tags), problem.tolerance).map_err(refused)?;
    let exposed = volumes.caps().map_err(refused)?;
    for tag in tags {
        let group = if verify::horizontal(part, tag) {
            let found = caps(part, &exposed, tag)?.0;
            if loads.contains(&tag) {
                loaded.extend(found.iter().copied());
            }
            Some(found)
        } else {
            None
        };
        selected.insert(tag, group);
    }
    let mut prepared = volumes.prepare_surfaces(problem.spacing / MM, loaded, problem.resolve == Grading::Steps).map_err(refused)?;
    verify::body(problem, prepared.measures(), volumes.body())?;
    let mut groups = BTreeMap::new();
    for (tag, caps) in selected {
        let group = verify::group(problem, tag, caps, prepared.measures())?;
        for &s in &group.surfaces {
            if owner.insert(s, tag).is_some() {
                return Err(refused("multiple face owners for a native boundary"));
            }
            if let Some(bc) = problem.supports.iter().find(|b| b.face == tag) {
                let values = std::array::from_fn(|i| bc.fixed[i].then_some(bc.value[i] / MM));
                if loads.contains(&tag) && bc.fixed == [true; 3] {
                    return Err(refused("load on a fully prescribed face"));
                }
                conditions.supports.insert(s, values);
            }
        }
        groups.insert(tag, group);
    }
    let clamp = matches!(problem.resolve, Grading::Clamps | Grading::Edges);
    let inside = matches!(problem.resolve, Grading::Reentrant | Grading::Edges);
    if clamp || inside {
        let mut fixed = BTreeSet::new();
        if clamp {
            fixed.extend(conditions.supports.iter().filter(|(_, v)| v.iter().all(Option::is_some)).map(|(&s, _)| s));
            if fixed.is_empty() && !inside {
                return Err(refused("Clamp grading needs a face restrained in all three directions"));
            }
        }
        prepared = volumes.refine_edges(prepared, &fixed, inside).map_err(refused)?;
        verify::body(problem, prepared.measures(), volumes.body())?;
    }
    let (expected, size) = verify::apply(problem, &groups, &mut conditions, prepared.measures().volume)?;
    let field = prepared.solve(material.young / MPA, material.poisson, &conditions).map_err(refused)?;
    let applied = field.applied();
    if applied.iter().zip(expected).any(|(a, e)| (a - e).abs() > FORCE_BALANCE * size) {
        return Err(refused("native load integral does not match the selected force"));
    }
    let mut reactions: BTreeMap<u32, [f64; 3]> = BTreeMap::new();
    for (cap, force) in field.reactions() {
        let sum = reactions.entry(*owner.get(cap).ok_or_else(|| refused("lost reaction face"))?).or_insert([0.0; 3]);
        for (s, f) in sum.iter_mut().zip(force) {
            *s += f;
        }
    }
    let reaction_total = reactions.values().fold([0.0; 3], |a, b| [a[0] + b[0], a[1] + b[1], a[2] + b[2]]);
    let mut result = finish(
        problem,
        volumes.count(),
        field.unknowns(),
        field.spans(),
        energy(&field),
        field.volume() * MM.powi(3),
        applied,
        reaction_total,
        reactions,
        Live::Columns(Arc::new(field)),
    )?;
    result.profile_bound_mm = volumes.profile_bound_mm;
    Ok(result)
}

#[allow(clippy::too_many_arguments)]
fn finish(
    problem: &Problem,
    volumes: usize,
    unknowns: usize,
    spans: usize,
    energy: f64,
    volume: f64,
    applied: [f64; 3],
    reaction_total: [f64; 3],
    reactions: BTreeMap<u32, [f64; 3]>,
    live: Live,
) -> Result<Solved> {
    let native = NativeField(live);
    let reach = (4.0 * problem.tolerance / MM).max(1e-6);
    // The guard for extra stress-driven splits keeps its existing
    // physical scale, independently of the order-driven target.
    let contrast_floor = problem.spacing / DEGREE as f64 / 128.;
    let surface = problem.part.surface();
    // A very fine restraint knot at a single corner otherwise colours an
    // entire coarse triangle. Add actual field evaluations when a surface
    // edge traverses a large stress contrast. Never average the peak.
    let scale = (2. * problem.material.young * energy / volume).sqrt();
    let contrast = |a: &Read, b: &Read, h: f64| {
        if h <= contrast_floor {
            return false;
        }
        let (Some((_, sa)), Some((_, sb))) = (a, b) else { return false };
        let (a, b) = (fieldcraft_fem::von_mises(sa), fieldcraft_fem::von_mises(sb));
        a.max(b) > 3. * scale && (a - b).abs() > 0.6 * a.max(b)
    };
    let sampled = sampled::refine_with_edges(
        surface.points(),
        surface.triangles(),
        surface.tri_face(),
        |x, _| display_read(problem.spacing, native.0.read(x, reach)),
        contrast,
    )?;
    let point_faces = sampled.point_faces();
    let (max_von_mises, max_displacement) = peaks(&sampled, &point_faces);
    Ok(Solved {
        spacing: problem.spacing,
        construction: "columns",
        profile_bound_mm: None,
        contacts: ContactBounds::default(),
        volumes,
        unknowns,
        spans,
        strain_energy: energy,
        volume,
        applied_total: applied,
        reaction_total,
        reactions: reactions.into_iter().collect(),
        points: problem.at.iter().map(|x| native.at(*x)).collect(),
        sampled,
        point_faces,
        max_von_mises,
        max_displacement,
        native,
    })
}

/// N mm in J.
fn energy(field: &Field) -> f64 {
    field.strain_energy() * MM
}

fn peaks(sampled: &Sampled<Read>, faces: &[Option<u32>]) -> (Option<Peak>, Option<Peak>) {
    let (mut stress, mut travel) = (None::<Peak>, None::<Peak>);
    for ((at, face), read) in sampled.points.iter().zip(faces).zip(&sampled.values) {
        let (Some(face), Some((u, s))) = (*face, *read) else { continue };
        let value = [fieldcraft_fem::von_mises(&s), u.iter().map(|c| c * c).sum::<f64>().sqrt()];
        for (slot, value) in [&mut stress, &mut travel].into_iter().zip(value) {
            if slot.as_ref().is_none_or(|p| value > p.value) {
                *slot = Some(Peak { value, at: *at, body: 0, face });
            }
        }
    }
    (stress, travel)
}
pub mod hex;

#[cfg(test)]
mod display_tests {
    use super::{DEGREE, display_read, sampled};

    #[test]
    fn surface_spacing_follows_only_the_local_displacement_order() {
        let missing = display_read(1., None);
        assert!(missing.0.is_infinite() && missing.1.is_none());
        for case in 0..50 {
            let degree = 4 + case % 5;
            let unit = 2f64.powi(case as i32 / 5 - 4);
            let base = 5. * unit;
            let points = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [3., 0., 0.], [4., 0., 0.], [3., 1., 0.]].map(|mut p| {
                p.rotate_right(case % 3);
                p.map(|x| (x - 1.) * unit)
            });
            let tri = [[0, 1, 2], [3, 4, 5]];
            let out = sampled::refine(&points, &tri, &[0, 1], |p, face| {
                let order = if face == Some(0) { DEGREE } else { degree };
                display_read(base, Some((order, (p, [0.; 6]))))
            })
            .unwrap();
            assert!(out.stopped.is_none());
            assert_eq!(out.tri_face.iter().filter(|&&id| id == 0).count(), 1);
            assert!(out.tri_face.iter().filter(|&&id| id == 1).count() > 1);
            for (t, id) in out.triangles.iter().zip(&out.tri_face) {
                let target = base / if *id == 0 { 3. } else { degree as f64 };
                for (i, j) in sampled::sides(*t) {
                    let p = out.points[i as usize];
                    let q = out.points[j as usize];
                    let square = p.into_iter().zip(q).map(|(a, b)| (a - b).powi(2)).sum::<f64>();
                    assert!(square <= target * target);
                    assert_eq!(out.values[i as usize], Some((p, [0.; 6])));
                }
            }
        }
    }
}
