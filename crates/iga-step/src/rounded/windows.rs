//! Recover analysis windows from connected boundaries between host faces.
//! Keep the owner's identifiers and the original parent charts. A curved
//! seam need not be vertical or run along a single CAD volume.
use super::*;

type Edges = BTreeMap<usize, BTreeSet<usize>>;

fn adjacency(p: &Problem, tags: &BTreeSet<u32>) -> BTreeMap<[u32; 2], Edges> {
    let surf = p.part.surface();
    let mut first = BTreeMap::new();
    let mut links = BTreeMap::<_, Edges>::new();
    for (tri, &tag) in surf.triangles().iter().zip(surf.tri_face()) {
        for i in 0..3 {
            let (a, b) = (tri[i] as usize, tri[(i + 1) % 3] as usize);
            let Some(other) = first.insert([a.min(b), a.max(b)], tag) else { continue };
            if other == tag || !(tags.contains(&tag) || tags.contains(&other)) {
                continue;
            }
            let edge = links.entry([other.min(tag), other.max(tag)]).or_default();
            edge.entry(a).or_default().insert(b);
            edge.entry(b).or_default().insert(a);
        }
    }
    links
}

fn components(mut graph: Edges) -> Vec<Vec<usize>> {
    let mut paths = Vec::new();
    while let Some(&v) = graph.keys().next() {
        let mut path = vec![];
        let mut stack = vec![v];
        while let Some(i) = stack.pop() {
            if let Some(adj) = graph.remove(&i) {
                path.push(i);
                stack.extend(adj);
            }
        }
        paths.push(path);
    }
    paths
}

pub(super) fn partition(p: &Problem, tags: &BTreeSet<u32>, body: &mut WideNurbsBody, geometry: &Geometry) -> Result<bool> {
    let mut cuts = BTreeMap::<_, Vec<_>>::new();
    let owners = owners(body);
    let index = body.parents.iter().enumerate().map(|(i, f)| (&f.id, i)).collect::<BTreeMap<_, _>>();
    let surf = p.part.surface();
    for ([a, b], links) in adjacency(p, tags) {
        let (Ok(first), Ok(second)) = (owner(p.part, a), owner(p.part, b)) else { continue };
        if first != second {
            continue;
        }
        let Some(ids) = owners.get(first.as_str()) else { continue };
        for path in components(links) {
            let points = path.iter().map(|&i| surf.points()[i].map(|x| x / MM)).collect::<Vec<_>>();
            // The geometric scale is local. A large translation only
            // affects roundoff, never the host verification envelope.
            let (lo, hi) = points.iter().fold(([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]), |(lo, hi), x| {
                (std::array::from_fn(|i| lo[i].min(x[i])), std::array::from_fn(|i| hi[i].max(x[i])))
            });
            let diameter = verify::norm(verify::sub(hi, lo));
            let roundoff = verify::norm(lo).max(verify::norm(hi)) * f64::EPSILON;
            let reach = (p.tolerance / MM).min(diameter * f64::EPSILON.sqrt() + roundoff);
            for &i in ids {
                let r = &body.boundary_regions[i].region;
                let id = *index.get(&r.parent_id).ok_or_else(|| refused("missing parent at face seam"))?;
                if let Some((axis, t)) = geometry.seam_station(id, r, &points, reach) {
                    cuts.entry((i, axis)).or_default().push(t);
                }
            }
        }
    }
    if cuts.is_empty() {
        return Ok(false);
    }
    column_elasticity::host::split_windows(body, cuts).map_err(refused)?;
    Ok(true)
}
