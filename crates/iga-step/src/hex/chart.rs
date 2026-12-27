//! Numerical evaluation of one restricted upright tensor span.
use super::*;
use solidcraft_trivariate::nurbs_volume::WideNurbsVolume;
pub(super) struct Map<'a> {
    p: &'a WideNurbsVolume,
    knots: [Vec<f64>; 3],
}
pub(super) struct Chart {
    net: [[[f64; 3]; 4]; 4],
    pub z: [f64; 2],
}
fn basis(knots: &[f64], p: usize, t: f64) -> Vec<f64> {
    let mut b = vec![0.; knots.len() - 1];
    let i = knots.partition_point(|x| *x <= t).saturating_sub(1).min(knots.len() - 2 - p);
    b[i] = 1.;
    for d in 1..=p {
        for j in 0..b.len() - d {
            let term = |a: usize, x: f64| if knots[a + d] > knots[a] { b[a] * x / (knots[a + d] - knots[a]) } else { 0. };
            b[j] = term(j, t - knots[j]) + term(j + 1, knots[j + d + 1] - t);
        }
    }
    b.truncate(knots.len() - 1 - p);
    b
}
impl<'a> Map<'a> {
    pub fn new(p: &'a WideNurbsVolume) -> Check<Self> {
        if p.degrees[2] != 1 || p.degrees.iter().any(|&x| !(1..=3).contains(&x)) {
            return Err("unsupported column degree".into());
        }
        let knots = std::array::from_fn(|k| p.knots[k].iter().map(|r| r.numerator() as f64 / r.denominator() as f64).collect());
        for row in p.controls.chunks_exact(p.shape[2]) {
            for (i, c) in row.iter().enumerate() {
                if c[3] <= 0
                    || [0, 1, 3].iter().any(|&k| c[k] != row[0][k])
                    || (c[2] as f64 / c[3] as f64 - p.controls[i][2] as f64 / p.controls[i][3] as f64).abs()
                        > 1e-10 * (c[2] as f64 / c[3] as f64).abs()
                {
                    return Err("expected upright columns".into());
                }
            }
        }
        Ok(Self { p, knots })
    }
    pub fn restrict(&self, b: [[f64; 2]; 3]) -> Check<Chart> {
        let [_, ny, nz] = self.p.shape;
        let axis = |k: usize, i: usize| basis(&self.knots[k], self.p.degrees[k], b[k][0] + (b[k][1] - b[k][0]) * i as f64 / 3.);
        let z = [0, 3].map(|i| {
            axis(2, i)
                .iter()
                .enumerate()
                .map(|(k, f)| {
                    let h = self.p.controls[k];
                    f * (h[2] as f64 / h[3] as f64)
                })
                .sum::<f64>()
        });
        if z[1] <= z[0] {
            return Err("invalid column height".into());
        }
        let net = std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                let mut a = [0.; 3];
                let y = axis(1, j);
                for (u, s) in axis(0, i).iter().enumerate() {
                    for (v, t) in y.iter().enumerate() {
                        let h = self.p.controls[(u * ny + v) * nz];
                        for (l, k) in [0, 1, 3].into_iter().enumerate() {
                            a[l] += s * t * h[k] as f64
                        }
                    }
                }
                a
            })
        });
        Ok(Chart { net, z })
    }
}
fn cubic(t: f64) -> [[f64; 2]; 4] {
    let mut ans = [[1., 0.]; 4];
    for (i, a) in ans.iter_mut().enumerate() {
        for j in 0..4 {
            if j != i {
                let scale = 1. / (i as f64 - j as f64);
                let f = (3. * t - j as f64) * scale;
                *a = [a[0] * f, a[1] * f + 3. * a[0] * scale];
            }
        }
    }
    ans
}
pub(super) fn lag(t: f64) -> [[f64; 2]; 3] {
    [[(1. - t) * (1. - 2. * t), 4. * t - 3.], [4. * t * (1. - t), 4. - 8. * t], [t * (2. * t - 1.), 4. * t - 1.]]
}
impl Chart {
    pub fn eval(&self, u: f64, v: f64) -> [V; 3] {
        let mut h = [[0.; 3]; 3];
        let b = cubic(v);
        for (i, s) in cubic(u).iter().enumerate() {
            for (j, t) in b.iter().enumerate() {
                for (a, f) in h.iter_mut().zip([s[0] * t[0], s[1] * t[0], s[0] * t[1]]) {
                    for (x, c) in a.iter_mut().zip(self.net[i][j]) {
                        *x += c * f
                    }
                }
            }
        }
        let point = [h[0][0] / h[0][2], h[0][1] / h[0][2]];
        let d = |a: [f64; 3]| std::array::from_fn(|k| (a[k] - point[k] * a[2]) / h[0][2]);
        [point, d(h[1]), d(h[2])]
    }
}
pub(super) fn coeff(u: f64, v: f64) -> [[f64; 9]; 3] {
    let (a, b) = (lag(u), lag(v));
    [(0, 0), (1, 0), (0, 1)].map(|(du, dv)| std::array::from_fn(|i| a[i / 3][du] * b[i % 3][dv]))
}
pub(super) fn add(p: V, ids: &[usize; 9], x: &[V], w: &[f64; 9], scale: f64) -> V {
    let mut a = p;
    for (&i, &f) in ids.iter().zip(w) {
        a[0] += scale * f * x[i][0];
        a[1] += scale * f * x[i][1];
    }
    a
}
