//! Cross-check the body and every selected face before assembling a system.
use super::*;
use solidcraft_trivariate::nurbs_body::WideNurbsBody;
mod extrema;
use column_elasticity::host::Measures;
use fieldcraft_mesh::tet::geometry::closest_on_triangle;
type Point = [f64; 3];

pub(super) fn norm(p: Point) -> f64 {
    p.into_iter().map(|x| x * x).sum::<f64>().sqrt()
}
pub(super) fn sub(a: Point, b: Point) -> Point {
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
pub(super) fn body(problem: &Problem, native: &Measures, trivariates: &WideNurbsBody) -> Result<()> {
    geometry(problem, native.volume, &native.boundary, trivariates)
}
pub(super) fn geometry(problem: &Problem, volume: f64, boundary: &[Point], trivariates: &WideNurbsBody) -> Result<()> {
    let surface = problem.part.surface();
    let points = surface.points();
    let b = bounds(points);
    let extent = norm(sub(b[1], b[0]));
    let host = problem.host_bounds;
    if !(problem.host_volume > 0. && (volume * MM.powi(3) - problem.host_volume).abs() <= SAME_AREA * problem.host_volume) {
        return Err(refused("active design and IGA volume disagree"));
    }
    if host.into_iter().zip(b).any(|(x, y)| norm(sub(x, y)) > 4. * problem.tolerance) {
        return Err(refused("host tessellation and active design bounds disagree"));
    }
    let reach = 4. * problem.tolerance;
    let vol = volume * MM.powi(3);
    if !reach.is_finite() || !(reach > 0. && extent > 0. && vol > 0.) || (surface.volume() - vol).abs() > SAME_AREA * vol {
        return Err(refused("host and IGA volume disagree"));
    }
    let agrees = |s: &[Point]| bounds(s).into_iter().zip(b).all(|(a, h)| norm(sub(a, h)) <= reach);
    let mut samples: Vec<_> = boundary.iter().map(|p| p.map(|x| x * MM)).collect();
    if !agrees(&samples) {
        // A sparse span stencil can miss an off-axis extremum. Retain the
        // original checks, including distances for all six new witnesses.
        let extra = extrema::witnesses(trivariates, reach / (8. * MM))?;
        samples.extend(extra.map(|p| p.map(|x| x * MM)));
        if !agrees(&samples) {
            return Err(refused("host and IGA bounds disagree"));
        }
    }
    // Query the same closed boxes as the exhaustive scan. The index
    // only prunes boxes, every witness still needs its metric test.
    let index = surface.facet_search();
    for p in samples {
        let on_surface =
            index.any_in_box(p.map(|x| x - reach), p.map(|x| x + reach), |_, [a, b, c]| norm(sub(p, closest_on_triangle(p, a, b, c))) <= reach);
        if !on_surface {
            return Err(refused("native boundary outside the host tessellation tolerance"));
        }
    }
    Ok(())
}

pub(super) struct Group {
    pub surfaces: Vec<Surface>,
    pub area: f64,
    pub vector: Point,
}

pub(super) fn cross([a, b, c]: Point, [x, y, z]: Point) -> Point {
    [b * z - c * y, c * x - a * z, a * y - b * x]
}
pub(super) fn dot(a: Point, b: Point) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}

pub(super) fn horizontal(part: &Part, face: u32) -> bool {
    part.plane_normal(face).is_some_and(|[x, y, _]| x.abs() < 1e-9 && y.abs() < 1e-9)
}

pub(super) fn check_wall(part: &Part, face: u32, native: bool) -> Result<()> {
    let plane = part.plane_normal(face).is_some_and(|n| native || n[2].abs() < 1e-9);
    // Analytic eligibility is only a preflight. The parent route
    // verifies ownership, oriented witnesses, area and moments on the
    // complete selected face before any degree of freedom is fixed.
    let supported = part.curved(|tag| tag == face).iter().any(|(_, shape)| {
        use fieldcraft_fcm::Curved;
        match shape {
            Curved::Cylinder { axis, .. } => native || (axis[0].abs() < 1e-9 && axis[1].abs() < 1e-9),
            Curved::Sphere { .. } | Curved::Cone { .. } | Curved::Torus { .. } => native,
            _ => false,
        }
    });
    let name = part.face_name(face);
    if !plane && !supported {
        let expected =
            if native { "plane, cylinder, cone, sphere or torus in the native design" } else { "horizontal or vertical plane or an axial cylinder" };
        return Err(refused(format!("{name}: expected a {expected}")));
    }
    Ok(())
}

fn wall_faces(problem: &Problem, face: u32, m: &Measures) -> Result<Vec<Surface>> {
    let part = problem.part;
    check_wall(part, face, false)?;
    let name = part.face_name(face);
    let op = owner(part, face)?;
    let surface = part.surface();
    let facets: Vec<_> = surface
        .triangles()
        .iter()
        .zip(surface.tri_face())
        .filter(|(_, tag)| **tag == face)
        .map(|(t, _)| t.map(|i| surface.points()[i as usize]))
        .collect();
    let belongs = |p: Point, n: Point| {
        let p = p.map(|x| x * MM);
        facets.iter().any(|&[a, b, c]| {
            let area = cross(sub(b, a), sub(c, a));
            dot(area, n) > 0. && norm(sub(p, closest_on_triangle(p, a, b, c))) <= 4. * problem.tolerance
        })
    };
    let mut matched = vec![];
    for (i, w) in m.walls.iter().enumerate() {
        if w.operation.as_ref() != Some(&op) {
            continue;
        }
        if w.samples.iter().all(|&(p, n)| belongs(p, n)) {
            matched.push(Surface::Wall(i));
        }
    }
    if matched.is_empty() {
        return Err(refused(format!("{name}: no matching exterior wall from {op}")));
    }
    Ok(matched)
}

pub(super) fn group(problem: &Problem, face: u32, caps: Option<Vec<Cap>>, m: &Measures) -> Result<Group> {
    let part = problem.part;
    let mut area = 0.;
    let mut vector = [0.; 3];
    let mut first = [0.; 3];
    let surfaces = if let Some(caps) = caps {
        let (z, sign) = level(part, face)?;
        for &(parent, _) in &caps {
            let s = m.sections.get(&parent).ok_or_else(|| refused("lost native cap measures"))?;
            area += s.area * MM * MM;
            for (component, moment) in first.iter_mut().zip(&s.first) {
                *component += moment * MM.powi(3);
            }
        }
        vector[2] = area * sign;
        first[2] = area * z;
        caps.into_iter().map(Surface::Cap).collect()
    } else {
        let walls = wall_faces(problem, face, m)?;
        for &s in &walls {
            let Surface::Wall(id) = s else { unreachable!() };
            let w = &m.walls[id];
            area += w.area * MM * MM;
            for d in 0..3 {
                vector[d] += w.vector_area[d] * MM * MM;
                first[d] += w.centre[d] * w.area * MM.powi(3);
            }
        }
        walls
    };
    compare(problem, face, area, vector, first)?;
    Ok(Group { surfaces, area, vector })
}

pub(super) fn compare(problem: &Problem, face: u32, area: f64, vector: Point, first: Point) -> Result<()> {
    let surface = problem.part.surface();
    let triangles =
        surface.triangles().iter().zip(surface.tri_face()).filter(|(_, tag)| **tag == face).map(|(tri, _)| tri.map(|k| surface.points()[k as usize]));
    compare_facets(problem, face, area, vector, first, triangles)
}

pub(super) fn compare_facets(
    problem: &Problem,
    face: u32,
    area: f64,
    vector: Point,
    first: Point,
    triangles: impl Iterator<Item = [Point; 3]>,
) -> Result<()> {
    let part = problem.part;
    let (facets, normal) = part.area(face);
    let mut host = [0.; 3];
    for [a, b, c] in triangles {
        let w = norm(cross(sub(b, a), sub(c, a))) / 6.;
        for d in 0..3 {
            host[d] += w * (a[d] + b[d] + c[d]);
        }
    }
    if !(area > 0.
        && facets > 0.
        && (area - facets).abs() <= SAME_AREA * area
        && norm(sub(vector, normal)) <= SAME_AREA * area
        && norm(sub(first.map(|x| x / area), host.map(|x| x / facets))) <= 4. * problem.tolerance)
    {
        return Err(refused(format!(
            "face {}: inconsistent area, normal or first moment (native {area:.8e} m², facets {facets:.8e} m², vector difference {:.8e} m², centroid difference {:.8e} m, reach {:.8e} m)",
            part.face_name(face),
            norm(sub(vector, normal)),
            norm(sub(first.map(|x| x / area), host.map(|x| x / facets))),
            4. * problem.tolerance
        )));
    }
    Ok(())
}

pub(super) fn face(load: &Load) -> Option<u32> {
    match *load {
        Load::Pressure { face, .. } | Load::Traction { face, .. } | Load::Force { face, .. } => Some(face),
        Load::Gravity { .. } => None,
    }
}

pub(super) fn apply(problem: &Problem, groups: &BTreeMap<u32, Group>, bc: &mut Conditions, volume: f64) -> Result<(Point, f64)> {
    let mut expected = [0.; 3];
    let mut size = 0.;
    for set in problem.loads {
        if let [Load::Gravity { acceleration }] = set.as_slice() {
            let density = problem.material.density;
            if !(density > 0. && density.is_finite()) {
                return Err(refused("gravity requires positive mass density"));
            }
            let b = acceleration.map(|a| a * density * MM.powi(3));
            for d in 0..3 {
                bc.body_force[d] += b[d];
                expected[d] += b[d] * volume;
            }
            size += norm(b) * volume;
            continue;
        }
        // Reunite each named total force before dividing by native area.
        let mut force = [0.; 3];
        let mut total = 0.;
        for load in set {
            total += groups[&face(load).ok_or_else(|| refused("invalid gravity group"))?].area;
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
            let g = &groups[&face(load).ok_or_else(|| refused("invalid gravity group"))?];
            let (t, p) = match *load {
                Load::Pressure { pressure, .. } => ([0.; 3], pressure),
                Load::Traction { traction, .. } => (traction, 0.),
                Load::Force { .. } => (force.map(|x| x / total), 0.),
                Load::Gravity { .. } => return Err(refused("invalid gravity group")),
            };
            size += (norm(t) + p.abs()) * g.area;
            for d in 0..3 {
                expected[d] += t[d] * g.area - p * g.vector[d];
            }
            for &surface in &g.surfaces {
                match surface {
                    Surface::Cap(cap) => {
                        let v = bc.traction.entry(cap).or_default();
                        for i in 0..3 {
                            v[i] += t[i] / MPA;
                        }
                        v[2] += if cap.1 { -p / MPA } else { p / MPA };
                    }
                    Surface::Wall(id) => {
                        let v = bc.walls.entry(id).or_default();
                        for (component, value) in v.traction.iter_mut().zip(t) {
                            *component += value / MPA;
                        }
                        v.pressure += p / MPA;
                    }
                }
            }
        }
    }
    Ok((expected, size))
}

/// Analytic support of a named face. A sliver adjoining a sharp edge
/// can fit inside the chord envelope of both incident surfaces. The
/// triangulation gives the side of the material, not the exact normal.
#[derive(Clone, Copy)]
pub(super) enum Support {
    Plane(Point),
    Round(fieldcraft_fcm::Curved),
    Unknown,
}

impl Support {
    pub(super) fn of(part: &Part, tag: u32) -> Self {
        if let Some(axis) = part.plane_normal(tag) {
            Self::Plane(axis)
        } else {
            part.curved(|face| face == tag).into_iter().next().map_or(Self::Unknown, |(_, c)| Self::Round(c))
        }
    }

    pub(super) fn is_plane(self) -> bool {
        matches!(self, Self::Plane(_))
    }

    pub(super) fn matches(self, point: Point, native: Point) -> bool {
        let dir = match self {
            Self::Plane(n) => Some(n),
            Self::Round(surface) => surface.normal_direction(point),
            Self::Unknown => None,
        };
        dir.is_some_and(|axis| {
            let scale = norm(axis) * norm(native);
            scale.is_finite() && scale > 0. && norm(cross(axis, native)) <= SAME_AREA * scale
        })
    }
}

#[cfg(test)]
mod directions {
    use super::*;
    use fieldcraft_fcm::Curved;

    #[test]
    fn cylindrical_wall_and_floor_have_one_edge_but_distinct_normals() {
        let mut seed = 0x126e7_u64;
        for i in 0..60 {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            let d = [0.01, 1., 12., 50., 2.][i % 5];
            let angle = (seed >> 32) as f64 / u32::MAX as f64 * std::f64::consts::TAU;
            let (s, c) = angle.sin_cos();
            let permute = |mut a: Point| {
                a.rotate_left(i % 3);
                a
            };
            let origin = permute([d, -d, 2. * d]);
            let axis = permute([0., 0., if i % 2 == 0 { 1. } else { -1. }]);
            let radial = permute([c, s, 0.]);
            let edge = std::array::from_fn(|k| origin[k] + d * (radial[k] + axis[k]));
            let wall = Support::Round(Curved::Cylinder { origin, axis });
            let floor = Support::Plane(axis);
            for sign in [1., -1.] {
                let v = radial.map(|x| sign * d * x);
                assert!(wall.matches(edge, v));
                assert!(!wall.matches(edge, axis));
                assert!(floor.matches(edge, axis));
                assert!(!floor.matches(edge, v));
            }
            assert!(!wall.matches(origin, radial));
            assert!(!wall.matches(edge, [0.; 3]));
            assert!(!Support::Unknown.matches(edge, axis));
        }
    }

    #[test]
    fn curved_normals_follow_the_analytic_surface_and_reject_undefined_points() {
        let centre = [0.; 3];
        let axis = [0., 0., 1.];
        let sphere = Support::Round(Curved::Sphere { centre });
        let cone = Support::Round(Curved::Cone { axis, apex: centre, half_angle: std::f64::consts::FRAC_PI_4 });
        let torus = Support::Round(Curved::Torus { centre, axis, major: 2. });
        assert!(cone.matches([1., 0., 1.], [1., 0., -1.]));
        assert!(!cone.matches([1., 0., 1.], [1., 0., 1.]));
        assert!(sphere.matches([1., 0., 1.], [1., 0., 1.]));
        assert!(torus.matches([2., 0., 1.], axis));
        assert!(!torus.matches([2., 0., 1.], [1., 0., 0.]));
        assert!(!sphere.matches(centre, axis));
        assert!(!cone.matches(centre, axis));
        assert!(!torus.matches([2., 0., 0.], axis));
    }
}
