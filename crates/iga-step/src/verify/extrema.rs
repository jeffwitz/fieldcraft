//! Adaptive extremal witnesses for the host comparison. Sample the *clipped*
//! exterior only. Never use a control point as if it were a surface point.
use super::{Point, Result, refused};
use num_traits::ToPrimitive;
use solidcraft_trivariate::{
    constraint_system::Ratio,
    exact::{
        bezier::{self, Q},
        spline::{MAX_CONTROLS, SplineError},
        spline_tensor::{coordinates, index, map_axis},
    },
    nurbs_body::WideNurbsBody,
    nurbs_interface::{BoundaryRegion, tangent_axes},
    nurbs_volume::BezierCellView,
};

type Net = Vec<[f64; 4]>;

fn ratio(x: Ratio) -> Q {
    Q::new(x.numerator().into(), x.denominator().into())
}

fn clipped(cell: &BezierCellView<i128>, r: &BoundaryRegion) -> Result<Option<([usize; 3], Net)>> {
    let [u, v] = tangent_axes(r.axis);
    let src = &cell.block;
    let degree = [src.degrees[u], src.degrees[v], 0];
    let shape = degree.map(|d| d + 1);
    let mut net: Vec<_> = coordinates(shape)
        .map(|[i, j, _]| {
            let mut a = [0; 3];
            a[u] = i;
            a[v] = j;
            if r.upper {
                a[r.axis] = src.degrees[r.axis];
            }
            src.controls[index(src.degrees.map(|d| d + 1), a)].map(|c| Q::from_integer(c.into()))
        })
        .collect();
    for (axis, k) in [u, v].into_iter().enumerate() {
        let [l, h] = cell.domain[k].map(ratio);
        let [a, b] = r.domain[axis].map(ratio);
        if b <= l || h <= a {
            return Ok(None);
        }
        if l < a || b < h {
            let span = &h - &l;
            let x = (a.max(l.clone()) - &l) / &span;
            let y = (b.min(h) - l) / span;
            (_, net) = map_axis(shape, &net, axis, |row| bezier::restrict(row, &x, &y).map_err(|_| SplineError::OutsideDomain))
                .map_err(|_| refused("cannot restrict an exterior spline span"))?;
        }
    }
    let raw = net.into_iter().map(|p| p.map(|x| x.to_f64().unwrap_or(f64::NAN))).collect();
    Ok(Some((degree, raw)))
}

#[derive(Default)]
struct Extrema([Option<Point>; 6]);

impl Extrema {
    fn sample(&mut self, p: Point) {
        for d in 0..3 {
            if self.0[2 * d].is_none_or(|a| p[d] < a[d]) {
                self.0[2 * d] = Some(p);
            }
            if self.0[2 * d + 1].is_none_or(|a| p[d] > a[d]) {
                self.0[2 * d + 1] = Some(p);
            }
        }
    }

    fn excess(&self, p: Point) -> f64 {
        (0..3).fold(0.0_f64, |v, d| v.max(self.0[2 * d].unwrap()[d] - p[d]).max(p[d] - self.0[2 * d + 1].unwrap()[d]))
    }

    // With positive weights the convex hull bounds the whole patch. Split
    // through an interior index of its most extreme control, including when
    // the extremum lies on an edge. Only child corners become witnesses.
    fn visit(&mut self, degree: [usize; 3], net: Net, resolution: f64) -> Result<()> {
        if net.iter().any(|p| p[3] <= 0. || !p.iter().all(|x| x.is_finite())) {
            return Err(refused("invalid exterior spline control"));
        }
        let shape = degree.map(|d| d + 1);
        let mut queue = vec![(net, 0)];
        let mut budget = MAX_CONTROLS;
        while let Some((net, turn)) = queue.pop() {
            if budget == 0 {
                return Err(refused("spline bounds refinement budget exceeded"));
            }
            budget -= 1;
            let at = |a| {
                let p = net[index(shape, a)];
                [p[0] / p[3], p[1] / p[3], p[2] / p[3]]
            };
            for i in [0, degree[0]] {
                for j in [0, degree[1]] {
                    self.sample(at([i, j, 0]));
                }
            }
            let mut gap = resolution;
            let mut split = None;
            for a in coordinates(shape) {
                let value = self.excess(at(a));
                if value > gap {
                    split = [turn, 1 - turn].into_iter().find(|&k| a[k] != 0 && a[k] != degree[k]);
                    gap = value;
                }
            }
            if let Some(axis) = split {
                let (l, r) = bezier::bisect_tensor_f64(degree, &net, axis).map_err(refused)?;
                queue.extend([(l, 1 - axis), (r, 1 - axis)]);
            }
        }
        Ok(())
    }
}

pub(super) fn witnesses(body: &WideNurbsBody, resolution: f64) -> Result<[Point; 6]> {
    if !resolution.is_finite() || resolution <= 0. {
        return Err(refused("invalid host resolution"));
    }
    let mut extrema = Extrema::default();
    for parent in &body.parents {
        let domain = parent.domain().map_err(|_| refused("invalid spline domain"))?;
        let cells = parent.extract_bezier().map_err(|_| refused("cannot extract spline spans for bounds"))?;
        for face in body.boundary_regions.iter().filter(|f| f.region.parent_id == parent.id) {
            let r = &face.region;
            let side = usize::from(r.upper);
            for cell in &cells {
                if cell.domain[r.axis][side] == domain[r.axis][side] {
                    if let Some((degree, net)) = clipped(cell, r)? {
                        extrema.visit(degree, net, resolution)?;
                    }
                }
            }
        }
    }
    if extrema.0.contains(&None) {
        return Err(refused("empty spline boundary"));
    }
    Ok(extrema.0.map(Option::unwrap))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn extrema_at_a_non_dyadic_station_are_evaluated_on_the_surface() {
        let mut e = Extrema::default();
        // z = 2u - 3u^2 + 3v - 4v^2, maximum at (1/3, 3/8).
        let controls = [0., 1., -1.]
            .into_iter()
            .enumerate()
            .flat_map(|(i, a)| [0., 1.5, -1.].into_iter().enumerate().map(move |(j, b)| [i as f64 / 2., j as f64 / 2., a + b, 1.]))
            .collect();
        let delta = 1e-8;
        e.visit([2, 2, 0], controls, delta).unwrap();
        let [x, y, z] = e.0[5].unwrap();
        assert!((z - (1. / 3. + 9. / 16.)).abs() <= delta);
        assert!((z - (2. * x - 3. * x * x + 3. * y - 4. * y * y)).abs() <= f64::EPSILON);
        assert_eq!(e.0[4].unwrap()[2], -2.);
        assert!(e.visit([1, 1, 0], vec![[0.; 4]; 4], delta).is_err());
    }
    #[test]
    fn only_the_exposed_part_of_a_rational_wall_contributes() {
        use solidcraft_trivariate::bracket::BezierBlock;
        let (lo, hi) = (Ratio::zero(), Ratio::one());
        let mut cell = BezierCellView {
            parent_id: "tube".to_owned(),
            domain: [[lo, hi]; 3],
            block: BezierBlock {
                id: "span".to_owned(),
                degrees: [1; 3],
                controls: coordinates([2; 3])
                    .map(|[u, v, z]| {
                        let w = 1 + u as i128;
                        [2 * u as i128, w * v as i128, w * z as i128, w]
                    })
                    .collect(),
            },
        };
        let r = |a, b| Ratio::new(a, b).unwrap();
        let region = BoundaryRegion { parent_id: "tube".to_owned(), axis: 1, upper: true, domain: [[r(1, 3), r(1, 2)], [r(1, 4), r(3, 4)]] };
        let (degree, net) = clipped(&cell, &region).unwrap().unwrap();
        let mut e = Extrema::default();
        e.visit(degree, net, f64::EPSILON).unwrap();
        let p = e.0.map(Option::unwrap);
        assert_eq!([p[0][0], p[1][0]], [0.5, 2. / 3.]);
        assert_eq!([p[2][1], p[3][1]], [1., 1.]);
        assert_eq!([p[4][2], p[5][2]], [0.25, 0.75]);
        cell.domain[2][1] = r(1, 4);
        assert!(clipped(&cell, &region).unwrap().is_none());
    }
}
