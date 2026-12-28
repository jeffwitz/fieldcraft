//! Symmetric Dirichlet objective on control grids. The determinant barrier
//! only guides iteration. The actual finite elements must pass the host check.
use super::*;
use std::collections::BTreeSet;
struct Tile {
    ids: [usize; 9],
    strip: [usize; 3],
    samples: Vec<[V; 2]>,
}
type Basis = Vec<[[f64; 9]; 3]>;
fn lengths(tiles: &[Tile], x: &[V], basis: &Basis) -> Vec<f64> {
    let n = tiles.iter().flat_map(|t| t.strip).max().unwrap() + 1;
    let mut lens = vec![0.; n];
    let mut counts = vec![0usize; n];
    for t in tiles {
        for (j, s) in t.samples.iter().enumerate() {
            for k in 0..2 {
                let a = chart::add(s[k], &t.ids, x, &basis[j][k + 1], 1.);
                lens[t.strip[k]] += dot(a, a).sqrt();
                counts[t.strip[k]] += 1;
            }
        }
    }
    lens.into_iter().zip(counts).map(|(x, n)| x / n.max(1) as f64).collect()
}
fn cost(tiles: &[Tile], basis: &Basis, x: &[V], l: &[f64]) -> (f64, Vec<V>) {
    let mut sum = 0.;
    let mut grad = vec![[0.; 2]; x.len()];
    for t in tiles {
        let [u, v, _] = t.strip.map(|j| 1. / l[j]);
        for (s, w) in t.samples.iter().zip(basis) {
            let a = chart::add(s[0], &t.ids, x, &w[1], 1.).map(|z| z * u);
            let b = chart::add(s[1], &t.ids, x, &w[2], 1.).map(|z| z * v);
            let det = a[0] * b[1] - a[1] * b[0];
            if det <= 0. || !det.is_finite() {
                return (f64::INFINITY, grad);
            }
            let norm = dot(a, a) + dot(b, b);
            let r = 1. / det;
            let e = 0.25 * norm * (1. + r * r);
            sum += e * e;
            let ds = e * (1. + r * r);
            let dd = -e * norm * r * r * r;
            let da = [ds * a[0] + dd * b[1], ds * a[1] - dd * b[0]];
            let db = [ds * b[0] - dd * a[1], ds * b[1] + dd * a[0]];
            for (i, &id) in t.ids.iter().enumerate() {
                for k in 0..2 {
                    grad[id][k] += w[1][i] * u * da[k] + w[2][i] * v * db[k];
                }
            }
        }
    }
    grad[0] = [0.; 2];
    (sum, grad)
}
fn inner(a: &[V], b: &[V]) -> f64 {
    a.iter().zip(b).map(|(&x, &y)| dot(x, y)).sum()
}
fn axpy(x: &mut [V], f: f64, y: &[V]) {
    for (a, b) in x.iter_mut().zip(y) {
        for k in 0..2 {
            a[k] += f * b[k]
        }
    }
}
fn direction(g: &[V], mem: &[(Vec<V>, Vec<V>, f64)]) -> Vec<V> {
    let mut q = g.to_vec();
    let mut alpha = Vec::new();
    for (s, y, d) in mem.iter().rev() {
        let a = inner(s, &q) / d;
        axpy(&mut q, -a, y);
        alpha.push(a)
    }
    let f = if let Some((_, y, d)) = mem.last() { d / inner(y, y) } else { 1. / inner(g, g).sqrt().max(f64::MIN_POSITIVE) };
    for a in &mut q {
        *a = a.map(|z| z * f)
    }
    for ((s, y, d), a) in mem.iter().zip(alpha.into_iter().rev()) {
        let r = a - inner(y, &q) / d;
        axpy(&mut q, r, s)
    }
    q
}
fn minimise(x: &mut Vec<V>, f: impl Fn(&[V]) -> (f64, Vec<V>)) -> Check<()> {
    let (mut value, mut g) = f(x);
    let mut mem = vec![];
    let mut stall = 0;
    for iter in 0..500 {
        if iter % 10 == 0 {
            fieldcraft_model::progress::check().map_err(|e| e.to_string())?
        }
        let dir = direction(&g, &mem);
        let slope = inner(&dir, &g);
        if slope <= 0. || !slope.is_finite() {
            break;
        }
        let mut step = 1.;
        let (next, w, h) = loop {
            let mut next = x.clone();
            axpy(&mut next, -step, &dir);
            let (w, h) = f(&next);
            if w.is_finite() && w <= value - 1e-4 * step * slope {
                break (next, w, h);
            }
            step *= 0.5;
            if step < 1e-14 {
                return Ok(());
            }
        };
        let mut s = next.clone();
        axpy(&mut s, -1., x);
        let mut y = h.clone();
        axpy(&mut y, -1., &g);
        let d = inner(&s, &y);
        if d > 1e-14 * (inner(&s, &s) * inner(&y, &y)).sqrt() {
            if mem.len() == 20 {
                mem.remove(0);
            }
            mem.push((s, y, d));
        }
        stall = if value - w < 1e-7 * value.abs() { stall + 1 } else { 0 };
        *x = next;
        g = h;
        value = w;
        if stall > 8 {
            break;
        }
    }
    Ok(())
}

pub(super) fn optimise(cells: &[Cell], free: usize) -> Check<Vec<V>> {
    let mut x = vec![[0., 0.]; free + 1];
    if free == 0 {
        return Ok(x);
    }
    let points: Vec<_> = (0..7).flat_map(|i| (0..7).map(move |j| (i as f64 / 6., j as f64 / 6.))).collect();
    let basis = points.iter().map(|&(u, v)| chart::coeff(u, v)).collect();
    let mut visited = BTreeSet::new();
    let mut tiles = vec![];
    for c in cells {
        // Include fixed tiles in shared strip length estimates below.
        let mut key = c.plane;
        key.sort();
        if visited.insert(key) {
            let samples = points
                .iter()
                .map(|&(u, v)| {
                    let [_, a, b] = c.chart.eval(u, v);
                    [a, b]
                })
                .collect();
            tiles.push(Tile { ids: c.ids, strip: c.strip, samples })
        }
    }
    for _ in 0..4 {
        let l = lengths(&tiles, &x, &basis);
        minimise(&mut x, |v| cost(&tiles, &basis, v, &l))?;
    }
    Ok(x)
}
