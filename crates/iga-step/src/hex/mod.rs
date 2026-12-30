mod faces;
pub(crate) mod seams;
pub use faces::{graded, named};
mod grade;
pub use grade::Refinement;
// Analysis-only structured Hex20 on the declared interfaces of vertical columns.
mod balance;
mod chart;
mod plan;
use fieldcraft_mesh::quality::{Metric, Validity, element_quality};
use fieldcraft_model::ElementKind;
use solidcraft_trivariate::nurbs_body::WideNurbsBody as Body;
use std::collections::HashMap;
type Check<T> = Result<T, String>;
type V = [f64; 2];
const CORNERS: [[usize; 3]; 8] = [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]];
const HEX: ElementKind = ElementKind::Hex20;
const LIMIT: usize = 1_000_000;
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
struct Cell {
    corners: [usize; 8],
    plane: [usize; 4],
    strip: [usize; 3],
    walls: [Option<usize>; 6],
    ids: [usize; 9],
    chart: chart::Chart,
}
/// Multilinear corner coordinates are canonical even on flipped interfaces.
/// Omit constant factors along directions normal to the incident subentity.
fn support(c: &[usize; 8], x: [usize; 3], n: [usize; 3]) -> Vec<(usize, usize)> {
    let mut key = Vec::with_capacity(8);
    for (&id, b) in c.iter().zip(CORNERS) {
        let mut w = 1;
        for k in 0..3 {
            let s = if b[k] == 1 { x[k] } else { n[k] - x[k] };
            if s != n[k] {
                w *= s;
            }
        }
        if w != 0 {
            key.push((id, w))
        }
    }
    key.sort_unstable();
    key
}

#[derive(Default)]
pub struct Mesh {
    pub contacts: crate::ContactBounds,
    /// Input profile enclosure, separate from the element interpolation error.
    pub profile_bound_mm: Option<String>,
    pub nodes: Vec<[f64; 3]>,
    pub elements: Vec<[u32; 20]>,
    /// Zero-based element and local side, native design region index.
    pub skin: Vec<(usize, usize, usize)>,
    pub minimum: f64,
    pub ratio: f64,
    pub low: usize,
    pub fraction: f64,
    pub volume: f64,
}

fn divisions(cells: &[Cell], x: &[V], scale: f64, h: f64) -> Check<Vec<usize>> {
    let n = cells.iter().flat_map(|t| t.strip).max().ok_or("empty lattice")? + 1;
    let mut lens = vec![0_f64; n];
    for c in cells {
        let mut lengths = [[0.; 13]; 2];
        for i in 0..13 {
            for j in 0..13 {
                let (u, v) = (i as f64 / 12., j as f64 / 12.);
                let w = chart::coeff(u, v);
                let jac = c.chart.eval(u, v);
                for k in 0..2 {
                    let a = chart::add(jac[k + 1], &c.ids, x, &w[k + 1], scale);
                    lengths[k][[j, i][k]] += dot(a, a).sqrt() / 13.;
                }
            }
        }
        for (line, l) in lengths.into_iter().zip(c.strip) {
            lens[l] = line.into_iter().fold(lens[l], f64::max)
        }
        let s = c.strip[2];
        lens[s] = lens[s].max(c.chart.z[1] - c.chart.z[0]);
    }
    let div: Vec<_> = lens.iter().map(|l| ((l / h - 1e-9).ceil() as usize).max(1)).collect();
    if div.iter().any(|&v| v > LIMIT) {
        return Err("size exceeds division budget".into());
    }
    let mut budget = LIMIT;
    for c in cells {
        let [a, b, d] = c.strip.map(|j| div[j]);
        budget = budget.checked_sub(a.saturating_mul(b).saturating_mul(d)).ok_or("element budget")?;
    }
    Ok(div)
}

fn emit(c: &Cell, grid: [grade::Grid; 3], x: &[V], scale: f64, ids: &mut HashMap<Vec<(usize, usize)>, u32>, m: &mut Mesh, eps: f64) -> Check<()> {
    let n = grid.map(grade::Grid::count);
    let [a, b, d] = n;
    let size = n.map(|i| 2 * i);
    let mut node = |at: [usize; 3]| -> Check<u32> {
        let key = support(&c.corners, at, size);
        let [u, v, w] = std::array::from_fn(|k| grid[k].at(at[k]));
        let [s, t] = chart::add(c.chart.eval(u, v)[0], &c.ids, x, &chart::coeff(u, v)[0], scale);
        let p = [s, t, c.chart.z[0] + (c.chart.z[1] - c.chart.z[0]) * w];
        if !p.iter().all(|v| v.is_finite()) {
            return Err("nonfinite lattice".into());
        }
        let id = *ids.entry(key).or_insert_with(|| {
            m.nodes.push(p);
            m.nodes.len() as u32 - 1
        });
        if m.nodes[id as usize].iter().zip(p).any(|(a, b)| (a - b).abs() > eps) {
            return Err("oriented node map mismatch".into());
        }
        Ok(id)
    };
    for i in 0..a {
        for j in 0..b {
            for k in 0..d {
                let base = [i, j, k];
                let pos = CORNERS.map(|v| std::array::from_fn::<_, 3, _>(|h| 2 * (base[h] + v[h])));
                let mut e = [0; 20];
                for l in 0..8 {
                    e[l] = node(pos[l])?
                }
                for edge in HEX.edges() {
                    e[edge[2]] = node(std::array::from_fn(|h| (pos[edge[0]][h] + pos[edge[1]][h]) / 2))?;
                }
                for (s, r) in c.walls.iter().enumerate() {
                    if let Some(tag) = r
                        && base[s / 2] + s % 2 == n[s / 2] * (s % 2)
                    {
                        m.skin.push((m.elements.len(), [5, 3, 2, 4, 0, 1][s], *tag))
                    }
                }
                m.elements.push(e);
            }
        }
    }
    Ok(())
}

fn face(e: &[u32; 20], s: usize) -> [u32; 4] {
    let mut key = std::array::from_fn(|i| e[HEX.faces()[s][i]]);
    key.sort_unstable();
    key
}
fn validate(m: &mut Mesh) -> Check<()> {
    let mut sides = HashMap::new();
    let mut mids = HashMap::new();
    for (i, e) in m.elements.iter().enumerate() {
        if i % 1024 == 0 {
            fieldcraft_model::progress::check().map_err(|e| e.to_string())?
        }
        for edge in HEX.edges() {
            let mut key = [e[edge[0]], e[edge[1]]];
            key.sort_unstable();
            if mids.insert(key, e[edge[2]]).is_some_and(|v| v != e[edge[2]]) {
                return Err("incompatible midsides".into());
            }
        }
        for s in 0..6 {
            *sides.entry(face(e, s)).or_insert(0usize) += 1;
        }
        let r = element_quality(HEX, &e.map(|n| m.nodes[n as usize])).map_err(|e| e.to_string())?;
        if r.validity() != Some(Validity::Valid) {
            return Err(format!("Hex20 {} lacks positive Jacobian", i + 1));
        }
        let j = r.get(Metric::ScaledJacobian).ok_or("missing quality")?;
        m.minimum = m.minimum.min(j);
        m.ratio = m.ratio.max(r.get(Metric::EdgeRatio).ok_or("missing edge ratio")?);
        m.low += usize::from(j < 0.2);
        m.volume += r.size;
    }
    for &(i, s, _) in &m.skin {
        if sides.remove(&face(&m.elements[i], s)) != Some(1) {
            return Err("skin incidence".into());
        }
    }
    if sides.values().any(|&v| v != 2) {
        return Err("unmatched interior".into());
    }
    Ok(())
}

pub fn generate(body: &Body, h: f64) -> Check<Mesh> {
    generate_with(body, h, &Default::default(), false, 0)
}
fn generate_with(body: &Body, h: f64, fixed: &std::collections::BTreeSet<usize>, reentrant: bool, levels: usize) -> Check<Mesh> {
    if !h.is_finite() || h <= 0. || levels > 3 {
        return Err("expected positive spacing".into());
    }
    let (cells, free) = plan::build(body)?;
    let masks = if levels == 0 { vec![[[false; 2]; 3]; cells.len()] } else { grade::masks(&cells, fixed, reentrant)? };
    let extent = cells.iter().map(|c| c.chart.z[1] - c.chart.z[0]).fold(0., f64::max);
    let make = |x: &[V], scale: f64| -> Check<Mesh> {
        let div = divisions(&cells, x, scale, h)?;
        let mut m = Mesh { minimum: 1., fraction: scale, ..Mesh::default() };
        let mut ids = HashMap::new();
        let mut budget = LIMIT;
        for (c, mask) in cells.iter().zip(&masks) {
            let grid = [0, 1, 2].map(|d| grade::Grid { n: div[c.strip[d]], ends: mask[d].map(|b| if b { levels } else { 0 }) });
            let [a, b, d] = grid.map(grade::Grid::count);
            budget = budget.checked_sub(a.saturating_mul(b).saturating_mul(d)).ok_or("graded element budget")?;
            emit(c, grid, x, scale, &mut ids, &mut m, extent * 1e-9)?
        }
        validate(&mut m)?;
        Ok(m)
    };
    let native = make(&vec![[0.; 2]; free + 1], 0.);
    if free == 0 {
        return native;
    }
    let x = balance::optimise(&cells, free)?;
    for factor in [1., 0.5, 0.25, 0.125, 0.0625] {
        fieldcraft_model::progress::check().map_err(|e| e.to_string())?;
        if let Ok(m) = make(&x, factor) {
            if let Ok(old) = &native
                && m.minimum <= old.minimum
                && m.ratio >= old.ratio
            {
                return native;
            }
            return Ok(m);
        }
    }
    native
}

pub fn build(history: &str, h: f64) -> Check<(Mesh, Body)> {
    let json = solidcraft_trivariate::json::parse(history).map_err(|e| e.to_string())?;
    let (part, records) = solidcraft_trivariate::section_patches::columns::placed_cells_wide(&json, None).map_err(|e| e.to_string())?;
    let mut m = generate(&part.body, h)?;
    m.contacts = crate::ContactBounds::summarize(&records);
    m.profile_bound_mm = part.profile_bound_mm.map(|v| v.to_string());
    Ok((m, part.body))
}
