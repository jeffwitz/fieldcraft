//! The lifetime of a boundary transfer is exactly that of its native solution.
//! The parent solver uses mm internally. Host areas below are SI.
use super::{BTreeMap, BTreeSet, Live, MM, NativeField, Problem, Result, refused};
use column_elasticity::parents::{Field, Geometry};

/// Counts are unions within one CAD face. Two different faces can share
/// a coefficient or even a volume span. Never add counts to recover DOFs.
pub struct Binding {
    pub name: String,
    pub tag: u32,
    pub support: Option<usize>,
    pub regions: BTreeSet<usize>,
    pub parents: usize,
    /// Degrees on both tangents of the active traces, excluding the normal.
    pub trace_degrees: [usize; 2],
    pub spans: usize,
    pub controls: usize,
    pub free_vectors: usize,
    pub area: f64,
}

pub(super) fn bind(p: &Problem, geometry: &Geometry, field: &Field, groups: BTreeMap<u32, BTreeSet<usize>>) -> Result<Vec<Binding>> {
    let mut result = Vec::new();
    let mut names = BTreeSet::new();
    for (tag, regions) in groups {
        let name = p.part.face_name(tag);
        if !names.insert(name.clone()) {
            return Err(refused("ambiguous selected face name"));
        }
        let support = p.supports.iter().position(|s| s.face == tag);
        let mut parents = BTreeSet::new();
        let mut spans = BTreeSet::new();
        let mut controls = BTreeSet::new();
        let mut free = BTreeSet::new();
        let mut area = 0.;
        let mut trace_degrees = [usize::MAX, 0];
        let map = &field.boundary;
        for id in &regions {
            let t = map.traces.get(id).ok_or_else(|| refused("no analysis trace for a selected region"))?;
            area += geometry.faces.get(*id).ok_or_else(|| refused("missing design region"))?.area * MM.powi(2);
            let degree = field.degrees().get(t.parent).ok_or_else(|| refused("missing parent space on the selected face"))?;
            for (axis, &p) in degree.iter().enumerate() {
                if axis != t.region.axis {
                    trace_degrees = [trace_degrees[0].min(p), trace_degrees[1].max(p)];
                }
            }
            parents.insert(t.parent);
            spans.extend(t.spans.iter().map(|&s| (t.parent, s)));
            for &c in &t.controls {
                if controls.insert((t.parent, c)) {
                    let rows = map.component_rows(t.parent, c).ok_or_else(|| refused("missing trace coefficient"))?;
                    for (axis, row) in rows.iter().enumerate() {
                        if support.is_some_and(|id| p.supports[id].fixed[axis]) && row.iter().any(|&(i, _)| i >= map.prescribed) {
                            return Err(refused("free coefficient remaining on a prescribed component"));
                        }
                        free.extend(row.iter().filter_map(|&(i, _)| i.checked_sub(map.prescribed)));
                    }
                }
            }
        }
        if parents.is_empty() {
            return Err(refused("selected face without an analysis parent"));
        }
        result.push(Binding {
            name,
            tag,
            support,
            regions,
            parents: parents.len(),
            trace_degrees,
            spans: spans.len(),
            controls: controls.len(),
            free_vectors: free.len(),
            area,
        });
    }
    Ok(result)
}

pub struct Coefficient<'a> {
    pub index: usize,
    pub point: [f64; 3],
    pub weight: f64,
    pub displacement_coefficient: [f64; 3],
    pub reduction: Option<&'a [(usize, f64)]>,
    pub component_rows: &'a [Vec<(usize, f64)>; 3],
    pub area: Option<f64>,
    pub vector_area: Option<[f64; 3]>,
}

/// A window in the finished CAD parent's parameter space. Region
/// numbers address this solve only. A host seam can split a window.
pub struct TraceWindow<'a> {
    pub parent: usize,
    pub parent_id: &'a str,
    pub axis: usize,
    pub upper: bool,
    pub domain: [[String; 2]; 2],
    pub degrees: [usize; 3],
}

pub struct TracePage<'a> {
    pub parent: usize,
    pub parent_id: &'a str,
    pub axis: usize,
    pub upper: bool,
    pub domain: [[String; 2]; 2],
    pub shape: [usize; 3],
    pub degrees: [usize; 3],
    pub knots: &'a [Vec<f64>; 3],
    pub spans: &'a [[usize; 3]],
    pub controls: Vec<Coefficient<'a>>,
    pub prescribed: usize,
    pub next: Option<usize>,
}

impl NativeField {
    pub fn face_bindings(&self) -> Option<&[Binding]> {
        match &*self.0 {
            Live::Parents(f) => Some(&f.bindings),
            Live::Columns(_) => None,
        }
    }

    /// Address a selected window without collecting any basis coefficients.
    pub fn trace_window(&self, region: usize) -> Option<TraceWindow<'_>> {
        let Live::Parents(f) = &*self.0 else { return None };
        let t = f.field.boundary.traces.get(&region)?;
        Some(TraceWindow {
            parent: t.parent,
            parent_id: &t.region.parent_id,
            axis: t.region.axis,
            upper: t.region.upper,
            degrees: *f.field.degrees().get(t.parent)?,
            domain: t.region.domain.map(|d| d.map(|r| format!("{}/{}", r.numerator(), r.denominator()))),
        })
    }

    /// The span page and control page share an offset and independent lengths.
    pub fn trace_page(&self, region: usize, offset: usize) -> Option<TracePage<'_>> {
        const PAGE: usize = 128;
        let Live::Parents(f) = &*self.0 else { return None };
        let m = &f.field.boundary;
        let t = m.traces.get(&region)?;
        let size = t.spans.len().max(t.controls.len());
        if offset >= size {
            return None;
        }
        let end = offset.saturating_add(PAGE);
        let mut controls = Vec::new();
        for &index in t.controls.iter().skip(offset).take(PAGE) {
            let w = t.integrals.get(&index);
            let &[x, y, z, weight] = f.field.geometry().get(t.parent)?.get(index)?;
            controls.push(Coefficient {
                index,
                point: [x, y, z].map(|v| v * MM),
                weight,
                displacement_coefficient: f.field.coefficients().get(t.parent)?.get(index)?.map(|v| v * MM),
                reduction: m.reduction(t.parent, index),
                component_rows: m.component_rows(t.parent, index)?,
                area: w.map(|(v, _)| v * MM.powi(2)),
                vector_area: w.map(|(_, v)| v.map(|a| a * MM.powi(2))),
            });
        }
        let TraceWindow { parent, parent_id, axis, upper, domain, degrees } = self.trace_window(region)?;
        let knots = f.field.knots().get(parent)?;
        Some(TracePage {
            parent,
            parent_id,
            axis,
            upper,
            domain,
            degrees,
            knots,
            shape: std::array::from_fn(|i| knots[i].len() - degrees[i] - 1),
            spans: t.spans.get(offset..end.min(t.spans.len())).unwrap_or_default(),
            controls,
            prescribed: m.prescribed,
            next: (end < size).then_some(end),
        })
    }
}
