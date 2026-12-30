//! A Boolean can erase the seam between two tools. Start on a named
//! operation. Follow only sewn coplanar traces of the same design role
//! within this single host trim. Never search the model for a nearby face.
use super::*;

pub(super) struct Continuations<'a> {
    body: &'a WideNurbsBody,
    links: Option<Vec<Vec<usize>>>,
}

impl<'a> Continuations<'a> {
    pub(super) fn new(body: &'a WideNurbsBody) -> Self {
        Self { body, links: None }
    }

    fn role(&self, id: usize) -> Option<&str> {
        let line = &self.body.boundary_regions.get(id)?.lineage;
        let op = line.field("operation_id").ok()?.text().ok()?;
        let role = line.field("role").ok()?.text().ok()?;
        (!op.is_empty() && !role.is_empty()).then_some(role)
    }

    fn links(&mut self) -> Result<&[Vec<usize>]> {
        if self.links.is_none() {
            let mut rows = vec![vec![]; self.body.boundary_regions.len()];
            for [i, j] in self.body.planar_boundary_links().map_err(refused)? {
                if self.role(i).is_some_and(|role| self.role(j) == Some(role)) {
                    rows[i].push(j);
                    rows[j].push(i);
                }
            }
            self.links = Some(rows);
        }
        Ok(self.links.as_deref().unwrap_or_default())
    }

    pub(super) fn extend(&mut self, ids: &mut BTreeSet<usize>, admit: impl Fn(usize) -> bool) -> Result<()> {
        if ids.is_empty() {
            return Ok(());
        }
        let links = self.links()?;
        let mut pending = ids.iter().copied().collect::<Vec<_>>();
        let mut seen = ids.clone();
        while let Some(i) = pending.pop() {
            for &j in &links[i] {
                if seen.insert(j) && admit(j) {
                    ids.insert(j);
                    pending.push(j);
                }
            }
        }
        Ok(())
    }
}

/// A donor needs evidence inside the trim. Mere proximity in a chord
/// envelope could also describe a very thin neighbouring wall.
pub(super) fn inside(x: [f64; 3], [a, b, c]: Facet) -> bool {
    use verify::{cross, dot, sub};
    let n = cross(sub(b, a), sub(c, a));
    [(a, b), (b, c), (c, a)].into_iter().all(|(u, v)| dot(n, cross(sub(v, u), sub(x, u))) >= 0.)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn projected_trim_excludes_adjacent_coplanar_slivers() {
        let [a, b, c] = [[0., 0., 0.], [1., 0., 1.], [0., 1., 0.]];
        for tri in [[a, b, c], [a, c, b]] {
            assert!(inside([0.25, 0.25, 0.25], tri));
            assert!(inside([0.5, 0.5, 0.5], tri));
            assert!(!inside([0.5, 0.5 + f64::EPSILON, 0.5], tri));
            assert!(!inside([0.25, -f64::EPSILON, 0.25], tri));
        }
    }
}
