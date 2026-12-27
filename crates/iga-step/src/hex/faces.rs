//! Resolve design lineage first, then verify every boundary node against the host.
use super::*;
use crate::{MM, SAME_AREA, owner};
use fieldcraft_fcm_step::Part;
use fieldcraft_mesh::tet::geometry::closest_on_triangle;
use std::collections::{BTreeMap, BTreeSet};

pub fn named(history: &str, h: f64, part: &Part, volume: f64, bounds: [[f64; 3]; 2], tolerance: f64) -> Check<(Mesh, Vec<u32>)> {
    let (mesh, b) = build(history, h)?;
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
        let mut candidates = vec![];
        for (&face, (op, facets)) in &faces {
            if !sources[r].contains(&op.as_str()) {
                continue;
            }
            let fits = HEX.faces()[s].iter().all(|&k| {
                let label = mesh.elements[i][k];
                *cache.entry((face, label)).or_insert_with(|| {
                    let p = mesh.nodes[label as usize].map(|x| x * MM);
                    facets.iter().any(|&[a, b, c]| {
                        let q = closest_on_triangle(p, a, b, c);
                        (0..3).map(|d| (p[d] - q[d]).powi(2)).sum::<f64>() <= (4. * tolerance).powi(2)
                    })
                })
            });
            if fits {
                candidates.push(face)
            }
        }
        let [tag] = candidates.as_slice() else {
            return Err(format!(
                "ambiguous or missing host face at element {}, side {}, region {} ({:?})",
                i + 1,
                s + 1,
                b.boundary_regions[r].feature,
                candidates
            ));
        };
        hits.insert(*tag);
        tags.push(*tag);
    }
    if hits.len() != faces.len() {
        return Err("uncovered host face".into());
    }
    Ok((mesh, tags))
}
