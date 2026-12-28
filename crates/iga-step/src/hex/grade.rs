//! Conforming tensor grading on the temporary lattice only.
use super::*;
use std::collections::{BTreeMap, BTreeSet};

type Mask = [[bool; 2]; 3];
type Edge = [usize; 2];
type P = [f64; 3];

#[derive(Default)]
pub struct Refinement {
    pub clamps: BTreeSet<u32>,
    pub reentrant: bool,
    pub levels: usize,
}

fn edge(c: &Cell, d: usize, bits: [usize; 3]) -> Edge {
    [0, 1].map(|t| {
        let mut v = bits;
        v[d] = t;
        c.corners[CORNERS.iter().position(|&b| b == v).unwrap()]
    })
}
struct Side {
    fixed: bool,
    outward: P,
    inward: P,
}
fn dot3(a: P, b: P) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

fn side(c: &Cell, face: usize, bits: [usize; 3], along: usize, fixed: bool) -> Side {
    let normal = face / 2;
    let transverse = 3 - normal - along;
    let mut uv = bits.map(|i| i as f64);
    uv[along] = 0.5;
    let [_, u, v] = c.chart.eval(uv[0], uv[1]);
    let vecs = [[u[0], u[1], 0.], [v[0], v[1], 0.], [0., 0., 1.]];
    let mut n = match normal {
        0 => [v[1], -v[0], 0.],
        1 => [-u[1], u[0], 0.],
        _ => [0., 0., 1.],
    };
    if bits[normal] == 0 {
        n = n.map(|x| -x)
    }
    let inward = vecs[transverse].map(|x| if bits[transverse] == 1 { -x } else { x });
    Side { fixed, outward: n, inward }
}
fn inside(a: &Side, b: &Side) -> bool {
    let n = a.outward;
    let v = b.inward;
    dot3(n, v) > f64::EPSILON.sqrt() * (dot3(n, n) * dot3(v, v)).sqrt()
}

// At an inside edge the other boundary extends outside this tangent plane.
// Use design tangents so moving the interior cannot change the classification.
fn targets(cells: &[Cell], fixed: &BTreeSet<usize>, reentrant: bool) -> Check<BTreeSet<Edge>> {
    let mut boundary: BTreeMap<Edge, Vec<Side>> = BTreeMap::new();
    for c in cells {
        for (face, r) in c.walls.iter().enumerate() {
            let Some(r) = r else { continue };
            for d in (0..3).filter(|k| *k != face / 2) {
                for e in [0, 1] {
                    let mut b = [0; 3];
                    b[face / 2] = face % 2;
                    b[3 - d - face / 2] = e;
                    let mut key = edge(c, d, b);
                    key.sort_unstable();
                    boundary.entry(key).or_default().push(side(c, face, b, d, fixed.contains(r)));
                }
            }
        }
    }
    let mut out = BTreeSet::new();
    for (key, sides) in boundary {
        let [a, b] = sides.as_slice() else { return Err("nonmanifold exterior edge".into()) };
        if a.fixed != b.fixed || (reentrant && inside(a, b) && inside(b, a)) {
            out.insert(key);
        }
    }
    Ok(out)
}

pub(super) fn masks(cells: &[Cell], fixed: &BTreeSet<usize>, reentrant: bool) -> Check<Vec<Mask>> {
    let marked = targets(cells, fixed, reentrant)?;
    // Equivalent directed edges start at the same end of a shared strip,
    // even when a neighbouring chart reverses its own parameter.
    let mut ids = plan::Union::new(cells.len() * 6);
    let mut edges = HashMap::new();
    let mut seeds = vec![];
    for (i, c) in cells.iter().enumerate() {
        for d in 0..3 {
            for b in CORNERS.into_iter().filter(|b| b[d] == 0) {
                let mut key = edge(c, d, b);
                for e in [0, 1] {
                    let id = 6 * i + 2 * d + e;
                    if let Some(old) = edges.insert(key, id) {
                        ids.join(old, id)
                    }
                    key.reverse();
                }
                key.sort_unstable();
                if marked.contains(&key) {
                    for k in (0..3).filter(|&k| k != d) {
                        seeds.push(6 * i + 2 * k + b[k]);
                    }
                }
            }
        }
    }
    let active: BTreeSet<_> = seeds.into_iter().map(|j| ids.root(j)).collect();
    Ok((0..cells.len()).map(|i| [0, 1, 2].map(|d| [0, 1].map(|e| active.contains(&ids.root(6 * i + 2 * d + e))))).collect())
}

#[derive(Clone, Copy)]
pub(super) struct Grid {
    pub n: usize,
    pub ends: [usize; 2],
}
impl Grid {
    pub fn count(self) -> usize {
        self.n + self.ends[0] + self.ends[1]
    }
    fn knot(self, i: usize) -> f64 {
        if i == 0 {
            return 0.;
        }
        let j = self.count() - i;
        if j == 0 {
            return 1.;
        }
        let [a, b] = self.ends;
        let n = self.n as f64;
        if i <= a {
            0.25f64.powi((a + 1 - i) as i32) / n
        } else if j <= b {
            1. - 0.25f64.powi((b + 1 - j) as i32) / n
        } else {
            (i - a) as f64 / n
        }
    }
    pub fn at(self, i: usize) -> f64 {
        if i.is_multiple_of(2) { self.knot(i / 2) } else { (self.knot(i / 2) + self.knot(i / 2 + 1)) / 2. }
    }
}

#[test]
fn reverse_graded_strip() {
    for n in 1..=50 {
        let a = Grid { n, ends: [n % 4, (n / 4) % 4] };
        let b = Grid { n, ends: [a.ends[1], a.ends[0]] };
        for i in 0..2 * a.count() {
            assert!(a.at(i) < a.at(i + 1));
            assert!((a.at(i) + b.at(2 * a.count() - i) - 1.).abs() < 1e-14);
        }
    }
}
