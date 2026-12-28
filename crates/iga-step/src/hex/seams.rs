//! Transfer vertical *topological* seams, never arbitrary tessellation
//! vertices, to temporary analysis windows in parent coordinates.
use super::*;
use crate::{MM, owner};
use column_elasticity::host::Volumes;
use fieldcraft_fcm_step::Part;
use solidcraft_trivariate::{constraint_system::Ratio, section_patches::solidcraft_columns::ColumnFrame};
use std::collections::{BTreeMap, BTreeSet};

struct Seam {
    op: String,
    xy: V,
    height: [f64; 2],
}

fn seams(frame: ColumnFrame, part: &Part, selected: Option<&BTreeSet<u32>>) -> Check<Vec<Seam>> {
    let surf = part.surface();
    let mut edges = BTreeMap::new();
    let mut out = vec![];
    for (tri, &tag) in surf.triangles().iter().zip(surf.tri_face()) {
        for i in 0..3 {
            let mut ids = [tri[i], tri[(i + 1) % 3]];
            ids.sort_unstable();
            let [a, b] = ids.map(|j| frame.local(surf.points()[j as usize].map(|x| x / MM)));
            let dz = (a[2] - b[2]).abs();
            if dz == 0. || (a[0] - b[0]).hypot(a[1] - b[1]) > dz * f64::EPSILON.sqrt() {
                continue;
            }
            let Some(other) = edges.insert(ids, tag) else { continue };
            if other == tag || selected.is_some_and(|s| !s.contains(&tag) && !s.contains(&other)) {
                continue;
            }
            let op = owner(part, tag).map_err(|e| e.to_string())?;
            if op == owner(part, other).map_err(|e| e.to_string())? {
                out.push(Seam { op, xy: [a[0], a[1]], height: [a[2].min(b[2]), a[2].max(b[2])] });
            }
        }
    }
    Ok(out)
}

fn real(r: Ratio) -> f64 {
    r.numerator() as f64 / r.denominator() as f64
}

// Invert a single restricted lateral span. The host edge is a design
// vertex in section, so require a point match, not a chord-sized gap.
fn station(c: &chart::Chart, axis: usize, end: f64, target: V, eps: f64) -> Option<f64> {
    let sample = |t| if axis == 0 { c.eval(end, t) } else { c.eval(t, end) };
    let residual = |p: V| [p[0] - target[0], p[1] - target[1]];
    let dist = |t| {
        let v = residual(sample(t)[0]);
        dot(v, v)
    };
    if dist(0.) <= eps * eps {
        return Some(0.);
    }
    if dist(1.) <= eps * eps {
        return Some(1.);
    }
    let mut t = (0..=8).map(|i| i as f64 / 8.).min_by(|a, b| dist(*a).total_cmp(&dist(*b)))?;
    for _ in 0..24 {
        let v = sample(t);
        let d = v[2 - axis];
        let f = residual(v[0]);
        if dot(f, f) <= eps * eps {
            return Some(t);
        }
        let next = (t - dot(d, f) / dot(d, d)).clamp(0., 1.);
        if next == t || !next.is_finite() {
            break;
        }
        t = next;
    }
    None
}

pub(crate) fn resolve(volumes: Volumes, part: &Part, selected: Option<&BTreeSet<u32>>, tolerance: f64) -> Check<Volumes> {
    let cuts = stations(&volumes, part, selected, tolerance)?;
    volumes.with_wall_cuts(cuts)
}

pub(crate) fn stations(volumes: &Volumes, part: &Part, selected: Option<&BTreeSet<u32>>, tolerance: f64) -> Check<BTreeMap<usize, Vec<Ratio>>> {
    in_frame(ColumnFrame::default(), volumes, part, selected, tolerance)
}

pub(crate) fn in_frame(
    frame: ColumnFrame,
    volumes: &Volumes,
    part: &Part,
    selected: Option<&BTreeSet<u32>>,
    tolerance: f64,
) -> Check<BTreeMap<usize, Vec<Ratio>>> {
    let seams = seams(frame, part, selected)?;
    let b = volumes.body();
    let mut cuts = BTreeMap::new();
    for (i, w) in b.boundary_regions.iter().enumerate() {
        let r = &w.region;
        if r.axis >= 2 {
            continue;
        }
        let Ok(op) = w.lineage.field("operation_id").and_then(|v| v.text()) else { continue };
        let walls: Vec<_> = seams.iter().filter(|s| s.op == op).collect();
        if walls.is_empty() {
            continue;
        }
        let p = b.parents.iter().find(|p| p.id == r.parent_id).ok_or("lost parent")?;
        let map = chart::Map::new(p)?;
        let a = 1 - r.axis;
        let [lo, hi] = r.domain[0].map(real);
        for pair in p.knots[a].windows(2) {
            let (l, h) = (real(pair[0]).max(lo), real(pair[1]).min(hi));
            if l >= h {
                continue;
            }
            let mut limits = [[0., 1.]; 3];
            limits[a] = [l, h];
            limits[2] = r.domain[1].map(real);
            let span = map.restrict(limits)?;
            for s in &walls {
                if s.height[1] <= span.z[0] || s.height[0] >= span.z[1] {
                    continue;
                }
                let eps = tolerance / MM * f64::EPSILON.sqrt();
                let Some(t) = station(&span, r.axis, r.upper as u8 as f64, s.xy, eps) else { continue };
                let x = l + (h - l) * t;
                if x <= lo || x >= hi {
                    continue;
                }
                // Keep an existing native knot exactly. Otherwise use a
                // dyadic station and let the usual host checks verify it.
                let denom = 1i128 << 48;
                let cut = if t == 0. {
                    pair[0]
                } else if t == 1. {
                    pair[1]
                } else {
                    Ratio::new((x * denom as f64).round() as i128, denom)?
                };
                cuts.entry(i).or_insert_with(Vec::new).push(cut);
            }
        }
    }
    Ok(cuts)
}
