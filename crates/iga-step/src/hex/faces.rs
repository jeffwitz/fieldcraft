//! Resolve design lineage first, then verify every boundary node against the host.
use super::*;
use crate::{MM, SAME_AREA, owner};
use fieldcraft_fcm_step::Part;
use fieldcraft_mesh::tet::geometry::closest_on_triangle;
use std::collections::{BTreeMap, BTreeSet};

pub fn named(history: &str, h: f64, part: &Part, volume: f64, bounds: [[f64; 3]; 2], tolerance: f64) -> Check<(Mesh, Vec<u32>)> {
    graded(history, h, part, volume, bounds, tolerance, &Refinement::default())
}

pub fn graded(
    history: &str,
    h: f64,
    part: &Part,
    volume: f64,
    bounds: [[f64; 3]; 2],
    tolerance: f64,
    refine: &Refinement,
) -> Check<(Mesh, Vec<u32>)> {
    let (built, records) = column_elasticity::host::Volumes::build_traced(history)?;
    let volumes = seams::resolve(built, part, None, tolerance)?;
    let b = volumes.body();
    let mut fixed = BTreeSet::new();
    if !refine.clamps.is_empty() {
        let base = generate(b, h)?;
        let (base, tags) = identify(b, base, part, volume, bounds, tolerance)?;
        // Determine one restraint status per already partitioned window.
        let mut state = BTreeMap::new();
        for (&(_, _, id), tag) in base.skin.iter().zip(tags) {
            let yes = refine.clamps.contains(&tag);
            if state.insert(id, yes).is_some_and(|prior| yes != prior) {
                return Err("restraint divides an unresolved window".into());
            }
            if yes {
                fixed.insert(id);
            }
        }
    }
    let mut mesh = generate_with(b, h, &fixed, refine.reentrant, refine.levels)?;
    mesh.contacts = crate::ContactBounds::summarize(&records);
    mesh.profile_bound_mm = volumes.profile_bound_mm.clone();
    identify(b, mesh, part, volume, bounds, tolerance)
}
fn identify(b: &Body, mesh: Mesh, part: &Part, volume: f64, bounds: [[f64; 3]; 2], tolerance: f64) -> Check<(Mesh, Vec<u32>)> {
    let surface = part.surface();
    if volume <= 0. || (mesh.volume - volume).abs() > SAME_AREA * volume || (surface.volume() / MM.powi(3) - volume).abs() > SAME_AREA * volume {
        return Err("host volume disagreement".into());
    }
    for k in 0..3 {
        let lo = mesh.nodes.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min);
        let hi = mesh.nodes.iter().map(|p| p[k]).fold(f64::NEG_INFINITY, f64::max);
        if (lo - bounds[0][k]).abs().max((hi - bounds[1][k]).abs()) * MM > 4. * tolerance {
            return Err("host bounds disagreement".into());
        }
    }
    let mut faces = BTreeMap::new();
    for (&id, t) in surface.tri_face().iter().zip(surface.triangles()) {
        let (_, facets) = faces.entry(id).or_insert((owner(part, id).map_err(|e| e.to_string())?, Vec::new()));
        facets.push(t.map(|j| surface.points()[j as usize]));
    }
    let mut sources = vec![];
    for r in &b.boundary_regions {
        let ids = if let Ok(op) = r.lineage.field("operation_id") {
            vec![op.text().map_err(|e| e.to_string())?]
        } else {
            r.lineage
                .field("operation_ids")
                .and_then(|v| v.items())
                .map_err(|e| e.to_string())?
                .iter()
                .map(|s| s.text().map_err(|e| e.to_string()))
                .collect::<Check<Vec<_>>>()?
        };
        sources.push(ids);
    }
    let mut hits = BTreeSet::new();
    let mut tags = vec![];
    let mut cache = HashMap::new();
    for &(i, s, r) in &mesh.skin {
        let row = mesh.elements[i];
        let pos = |n: usize| mesh.nodes[row[n] as usize].map(|x| x * MM);
        let side = HEX.faces()[s];
        let v = |k: usize| pos(side[k]);
        // Serendipity centre and oriented tangents from the midside nodes.
        let centre = std::array::from_fn(|d| (0..4).map(|k| 0.5 * v(k + 4)[d] - 0.25 * v(k)[d]).sum());
        let mut normal = cross(sub(v(6), v(4)), sub(v(7), v(5)));
        // A curved sliver can put the vertex centroid outside. Determine
        // the sign on the reference cube, whose orientation was certified.
        let reference = |k: usize| CORNERS[side[k]].map(|x| x as f64);
        let origin = reference(0);
        let n = cross(sub(reference(1), origin), sub(reference(3), origin));
        if dot(n, sub(origin, [0.5; 3])) < 0. {
            normal = normal.map(|x| -x)
        }
        let mut candidates = vec![];
        for (&face, (op, facets)) in &faces {
            if !sources[r].contains(&op.as_str()) {
                continue;
            }
            let distance = facets
                .iter()
                .filter_map(|&[a, b, c]| {
                    let n = cross(sub(b, a), sub(c, a));
                    let alignment = dot(n, normal);
                    if alignment <= 0. || 2. * alignment * alignment < dot(n, n) * dot(normal, normal) {
                        return None;
                    }
                    Some(dist(centre, [a, b, c]))
                })
                .fold(f64::INFINITY, f64::min);
            if distance > (4. * tolerance).powi(2) {
                continue;
            }
            if side
                .iter()
                .all(|&k| *cache.entry((face, row[k])).or_insert_with(|| facets.iter().any(|&tri| dist(pos(k), tri) <= (4. * tolerance).powi(2))))
            {
                candidates.push((distance, face));
            }
        }
        candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
        let Some((best, tag)) = candidates.first() else {
            return Err(format!(
                "missing oriented host face at element {}, side {}, region {} centre {:?}",
                i + 1,
                s + 1,
                b.boundary_regions[r].feature,
                centre
            ));
        };
        if candidates.get(1).is_some_and(|(next, _)| next - best <= f64::EPSILON * tolerance * tolerance) {
            return Err(format!("ambiguous host face at element {}, side {}", i + 1, s + 1));
        }
        hits.insert(*tag);
        tags.push(*tag);
    }
    if hits.len() != faces.len() {
        return Err("uncovered host face".into());
    }
    Ok((mesh, tags))
}

type P = [f64; 3];
fn sub(a: P, b: P) -> P {
    std::array::from_fn(|i| a[i] - b[i])
}
fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross([a, b, c]: P, [x, y, z]: P) -> P {
    [b * z - c * y, c * x - a * z, a * y - b * x]
}
fn dist(p: P, [a, b, c]: [P; 3]) -> f64 {
    let v = sub(p, closest_on_triangle(p, a, b, c));
    dot(v, v)
}
