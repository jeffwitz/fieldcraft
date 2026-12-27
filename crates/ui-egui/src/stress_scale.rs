//! An optional colour limit. Always retain extrema, probes and unmodified field values.
//! Measure the displayed linear interpolant over the reference triangles. Counting
//! nodes equally biases the scale toward deliberately refined zones.
use fieldcraft_render::DisplayMesh;

fn fraction([a, b, c]: [f64; 3], x: f64) -> f64 {
    if x < a {
        0.
    } else if x >= c {
        1.
    } else if x < b {
        ((x - a) / (b - a)) * ((x - a) / (c - a))
    } else {
        1. - ((c - x) / (c - a)) * ((c - x) / (c - b))
    }
}

fn percentile(triangles: &[(f64, [f64; 3])]) -> Option<f64> {
    let area = triangles.iter().map(|t| t.0).sum::<f64>();
    if !area.is_finite() || area <= 0. {
        return None;
    }
    let mut lo = 0.0;
    let mut hi = triangles.iter().map(|t| t.1[2]).fold(0., f64::max);
    for _ in 0..40 {
        let q = lo + (hi - lo) * 0.5;
        let below = triangles.iter().map(|&(w, v)| w * fraction(v, q)).sum::<f64>();
        if below < 0.99 * area {
            lo = q;
        } else {
            hi = q;
        }
    }
    Some(hi)
}

pub fn surface_limit(mesh: &DisplayMesh, nodes: &[u32], values: &[f64]) -> Option<f64> {
    let mut pieces = Vec::with_capacity(mesh.tris.len());
    for tri in &mesh.tris {
        let [a, b, c] = tri.p;
        let weight = (b - a).cross(c - a).len();
        if weight == 0. {
            continue;
        }
        let mut v = tri.nodes.map(|node| nodes.binary_search(&node).ok().and_then(|i| values.get(i)).copied().unwrap_or(f64::NAN));
        if v.iter().any(|s| !s.is_finite() || *s < 0.) {
            return None;
        }
        v.sort_unstable_by(f64::total_cmp);
        pieces.push((weight, v));
    }
    percentile(&pieces)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn scale_follows_area_and_not_the_number_of_facets() {
        assert_eq!(percentile(&[]), None);
        assert_eq!(percentile(&[(1., [7.; 3])]), Some(7.));
        assert_eq!(fraction([1., 1., 2.], 1.), 0.);
        assert_eq!(fraction([1., 2., 2.], 2.), 1.);
        for i in 1..=50 {
            let k = i as f64;
            // Triangular ramp, also subdivided along the 50 percent isoline.
            let a = percentile(&[(k, [0., 0., k])]).unwrap();
            let b = percentile(&[(k, [0., 0., k / 2.]), (k / 2., [0., k / 2., k / 2.]), (k / 2., [k / 2., k / 2., k])]).unwrap();
            assert!((a - 0.9 * k).abs() < 1e-10 && (a - b).abs() < 1e-10);
        }
    }
}
