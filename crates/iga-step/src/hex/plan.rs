//! Exact propagation of tangential breakpoints and shared interval counts.
use super::*;
use num_traits::ToPrimitive;
use solidcraft_trivariate::{constraint_system::Ratio, exact::bezier::Q, nurbs_interface::BoundaryRegion};
use std::collections::{BTreeSet, VecDeque};

fn q(x: Ratio) -> Q {
    Q::new(x.numerator().into(), x.denominator().into())
}
fn real(x: &Q) -> f64 {
    x.to_f64().unwrap_or(f64::NAN)
}
fn axes(r: &BoundaryRegion) -> [usize; 2] {
    match r.axis {
        0 => [1, 2],
        1 => [0, 2],
        _ => [0, 1],
    }
}

#[derive(Clone)]
struct Window {
    parent: usize,
    side: usize,
    axes: [usize; 2],
    limits: [[Q; 2]; 2],
}
impl Window {
    fn new(b: &Body, r: &BoundaryRegion) -> Check<Self> {
        let parent = b.parents.iter().position(|p| p.id == r.parent_id).ok_or("lost parent")?;
        Ok(Self { parent, side: 2 * r.axis + r.upper as usize, axes: axes(r).map(|k| 3 * parent + k), limits: r.domain.map(|s| s.map(q)) })
    }
    fn interval(&self, k: usize, m: &[Vec<Q>]) -> Check<[usize; 2]> {
        let a = &m[self.axes[k]];
        let [l, h] = &self.limits[k];
        let index = |x: &Q| a.binary_search(x).map_err(|_| "missing exact mark");
        Ok([index(l)?, index(h)?])
    }
    fn point(&self, u: usize, v: usize, m: &[Vec<Q>], base: &[usize]) -> usize {
        let mut ijk = [0; 3];
        let a = self.side / 2;
        ijk[a] = (self.side % 2) * (m[3 * self.parent + a].len() - 1);
        ijk[self.axes[0] % 3] = u;
        ijk[self.axes[1] % 3] = v;
        vertex(self.parent, ijk, m, base)
    }
}
fn vertex(p: usize, [i, j, k]: [usize; 3], m: &[Vec<Q>], base: &[usize]) -> usize {
    base[p] + (i * m[3 * p + 1].len() + j) * m[3 * p + 2].len() + k
}
type Link = (Window, Window, [bool; 2]);

fn closure(b: &Body, links: &[Link], skin: &[Window]) -> Check<Vec<Vec<Q>>> {
    let mut marks: Vec<BTreeSet<Q>> = b.parents.iter().flat_map(|p| p.knots.iter().map(|a| a.iter().copied().map(q).collect())).collect();
    for w in skin.iter().chain(links.iter().flat_map(|(a, b, _)| [a, b])) {
        for k in 0..2 {
            marks[w.axes[k]].extend(w.limits[k].clone());
        }
    }
    let mut wires = vec![vec![]; marks.len()];
    for (a, b, rev) in links {
        for (s, t) in [(a, b), (b, a)] {
            for (k, &flip) in rev.iter().enumerate() {
                let mut end = t.limits[k].clone();
                if flip {
                    end.reverse()
                }
                wires[s.axes[k]].push((s.limits[k].clone(), t.axes[k], end));
            }
        }
    }
    let mut queue = VecDeque::new();
    for (i, set) in marks.iter().enumerate() {
        queue.extend(set.iter().map(|x| (i, x.clone())))
    }
    while let Some((i, x)) = queue.pop_front() {
        for ([l, h], j, [u, v]) in &wires[i] {
            if l <= &x && &x <= h {
                let y = u + (&x - l) * (v - u) / (h - l);
                if marks[*j].insert(y.clone()) {
                    if marks[*j].len() > 512 {
                        return Err("interface propagation budget".into());
                    }
                    queue.push_back((*j, y))
                }
            }
        }
    }
    Ok(marks.into_iter().map(|s| s.into_iter().collect()).collect())
}

pub(super) struct Union(Vec<usize>);
impl Union {
    pub fn new(n: usize) -> Self {
        Self((0..n).collect())
    }
    pub fn root(&mut self, mut i: usize) -> usize {
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }
    pub fn join(&mut self, i: usize, j: usize) {
        let (a, b) = (self.root(i), self.root(j));
        self.0[a.max(b)] = a.min(b)
    }
}
fn join(links: &[Link], m: &[Vec<Q>], base: &[usize], offset: &[usize], ids: &mut Union, strips: &mut Union) -> Check<()> {
    for (a, b, flip) in links {
        let mut indices = [vec![], vec![]];
        for k in 0..2 {
            let [u, v] = a.interval(k, m)?;
            let [s, t] = b.interval(k, m)?;
            if v - u != t - s {
                return Err("incompatible interval counts".into());
            }
            for i in u..=v {
                let j = if flip[k] { t - (i - u) } else { s + i - u };
                indices[k].push((i, j));
                if i < v {
                    strips.join(offset[a.axes[k]] + i, offset[b.axes[k]] + if flip[k] { j - 1 } else { j })
                }
            }
        }
        for &(i, j) in &indices[0] {
            for &(k, l) in &indices[1] {
                ids.join(a.point(i, k, m, base), b.point(j, l, m, base))
            }
        }
    }
    Ok(())
}

pub(super) fn build(b: &Body) -> Check<(Vec<Cell>, usize)> {
    if !b.embedded_edges.is_empty() || b.parents.is_empty() {
        return Err("expected regular columns".into());
    }
    let mut links = vec![];
    for it in &b.interfaces {
        if it.orientation.swap {
            return Err("swapped column axes".into());
        }
        links.push((Window::new(b, &it.first)?, Window::new(b, &it.second)?, [it.orientation.flip_first, it.orientation.flip_second]));
    }
    let skin = b.boundary_regions.iter().map(|r| Window::new(b, &r.region)).collect::<Check<Vec<_>>>()?;
    let m = closure(b, &links, &skin)?;
    let mut n = 0;
    let mut base = vec![];
    let mut offset = vec![];
    let mut ns = 0;
    for axes in m.as_chunks::<3>().0 {
        base.push(n);
        n += axes.iter().map(Vec::len).product::<usize>();
        if n > 300_000 {
            return Err("coarse lattice budget".into());
        }
        for a in axes {
            offset.push(ns);
            ns += a.len() - 1
        }
    }
    let mut ids = Union::new(n);
    let mut strips = Union::new(ns);
    join(&links, &m, &base, &offset, &mut ids, &mut strips)?;
    let mut plane = Union::new(n);
    let mut cells = vec![];
    for (p, parent) in b.parents.iter().enumerate() {
        let shape: [usize; 3] = std::array::from_fn(|k| m[3 * p + k].len() - 1);
        let map = chart::Map::new(parent)?;
        for i in 0..shape[0] {
            for j in 0..shape[1] {
                for k in 0..shape[2] {
                    let index = [i, j, k];
                    let corners = CORNERS.map(|v| ids.root(vertex(p, std::array::from_fn(|d| index[d] + v[d]), &m, &base)));
                    for t in 0..4 {
                        plane.join(corners[t], corners[t + 4]);
                    }
                    let bounds = std::array::from_fn(|d| [0, 1].map(|s| real(&m[3 * p + d][index[d] + s])));
                    let strip = std::array::from_fn(|d| strips.root(offset[3 * p + d] + index[d]));
                    let mut walls = [None; 6];
                    for (r, w) in skin.iter().enumerate().filter(|(_, w)| w.parent == p) {
                        let a = w.side / 2;
                        if index[a] + w.side % 2 != shape[a] * (w.side % 2) {
                            continue;
                        }
                        if (0..2).all(|t| {
                            let h = w.axes[t];
                            let u = index[h % 3];
                            w.limits[t][0] <= m[h][u] && m[h][u + 1] <= w.limits[t][1]
                        }) && walls[w.side].replace(r).is_some()
                        {
                            return Err("overlapping exterior".into());
                        }
                    }
                    cells.push(Cell { plane: [0; 4], corners, strip, walls, ids: [0; 9], chart: map.restrict(bounds)? });
                }
            }
        }
    }
    let mut nodes = HashMap::new();
    let mut fixed = BTreeSet::new();
    for c in &mut cells {
        let corners = c.corners.map(|i| plane.root(i));
        c.plane.copy_from_slice(&corners[..4]);
        for i in 0..3 {
            for j in 0..3 {
                let key = support(&corners, [i, j, 0], [2, 2, 1]);
                let next = nodes.len();
                let id = *nodes.entry(key).or_insert(next);
                c.ids[3 * i + j] = id;
                if [(0, i), (1, 2 - i), (2, j), (3, 2 - j)].iter().any(|&(s, t)| t == 0 && c.walls[s].is_some()) {
                    fixed.insert(id);
                }
            }
        }
    }
    let mut free = 0;
    let mut remap = vec![0; nodes.len()];
    for (i, x) in remap.iter_mut().enumerate() {
        if !fixed.contains(&i) {
            free += 1;
            *x = free
        }
    }
    for c in &mut cells {
        c.ids = c.ids.map(|i| remap[i])
    }
    Ok((cells, free))
}
