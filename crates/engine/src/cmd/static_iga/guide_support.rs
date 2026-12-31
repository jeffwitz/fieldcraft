//! A tangent to a construction circle is evidence of design intent. The
//! cylinder on the rebuilt body belongs to a material feature. Check all
//! the named supports of that feature, independently of the face sets.
//! These are support measurements, not distances to a trimmed face.
use fieldcraft_geometry::{Design, Face, FaceSurface, Shape};
use fieldcraft_iga_step::MaterialGuide;
use serde_json::{Value, json};

use super::{Result, refused};
use std::collections::BTreeMap;
type Inventory = BTreeMap<String, Vec<usize>>;

type Support<'a> = (&'a str, FaceSurface);

/// A history split can leave several pieces of the same plane or
/// cylinder. Resolve every one by name before inspecting any geometry.
fn pieces<'a>(faces: &'a [Face], surfaces: &[Option<FaceSurface>], lineage: &Inventory, owner: Option<&str>) -> Option<Vec<Support<'a>>> {
    let mut found = Vec::new();
    for &index in lineage.get(owner?)? {
        let face = faces.get(index)?;
        if !face.exact || !face.members.is_empty() {
            return None;
        }
        found.push((face.name.as_str(), (*surfaces.get(index)?)?));
    }
    found.sort_unstable_by_key(|s| s.0);
    (!found.is_empty() && found.windows(2).all(|w| w[0].0 != w[1].0)).then_some(found)
}

#[derive(Default)]
struct Check {
    low: Option<f64>,
    high: Option<f64>,
    plane: f64,
    cylinder: f64,
}

impl Check {
    /// Maximum distance from a segment to a plane occurs at an endpoint.
    /// Center drift plus radius drift bounds the radial support error.
    /// Keep a signed clearance for every combination of named fragments.
    fn include(&mut self, g: &MaterialGuide, plane: FaceSurface, disk: FaceSurface) -> Option<()> {
        let FaceSurface::Plane { normal: [nx, ny, nz], point: [x, y, _] } = plane else { return None };
        let FaceSurface::Cylinder { axis: [ax, ay, az], origin: [cx, cy, _], radius } = disk else { return None };
        if nz != 0. || ax != 0. || ay != 0. || az == 0. || !az.is_finite() || !(radius > 0.) {
            return None;
        }
        let length = nx.hypot(ny);
        let distance = |[px, py]: [f64; 2]| nx.mul_add(px - x, ny * (py - y)).abs() / length;
        let [a, b] = g.segment_mm.map(distance);
        let delta = (cx - g.center_mm[0]).hypot(cy - g.center_mm[1]) + (radius - g.radius_mm).abs();
        let gap = distance([cx, cy]) - radius;
        if ![a, b, delta, gap].into_iter().all(f64::is_finite) {
            return None;
        }
        self.low = Some(self.low.unwrap_or(gap).min(gap));
        self.high = Some(self.high.unwrap_or(gap).max(gap));
        self.plane = self.plane.max(a).max(b);
        self.cylinder = self.cylinder.max(delta);
        Some(())
    }
}

fn measure(g: &MaterialGuide, walls: &[Support], disks: &[Support]) -> Option<Check> {
    let mut check = Check::default();
    for &(_, plane) in walls {
        for &(_, disk) in disks {
            check.include(g, plane, disk)?;
        }
    }
    Some(check)
}

fn observation(g: &MaterialGuide, faces: &[Face], surfaces: &[Option<FaceSurface>], lineage: &Inventory) -> Result<Value> {
    let mut row = json!({"line":g.line, "guide":g.guide, "line_origin":g.wall,"cylinder_origin":g.cylinder,"limit_mm":g.limit_mm});
    let walls = pieces(faces, surfaces, lineage, g.wall.as_deref());
    let disks = pieces(faces, surfaces, lineage, g.cylinder.as_deref());
    let (Some(walls), Some(disks)) = (walls, disks) else {
        row["state"] = json!("unresolved_ownership");
        return Ok(row);
    };
    row["line_faces"] = json!(walls.iter().map(|p| p.0).collect::<Vec<_>>());
    row["cylinder_faces"] = json!(disks.iter().map(|p| p.0).collect::<Vec<_>>());
    let Some(check) = measure(g, &walls, &disks) else {
        row["state"] = json!("unsupported_surface");
        return Ok(row);
    };
    if check.plane > g.limit_mm || check.cylinder > g.limit_mm {
        return Err(refused(format!(
            "Sketch guide {} to {} disagrees with the rebuilt material supports. Line {} mm, cylinder {} mm, local limit {} mm. Check the original sketch and disk.",
            g.line, g.guide, check.plane, check.cylinder, g.limit_mm
        )));
    }
    row["state"] = json!("measured");
    row["clearance_mm"] = json!([check.low, check.high]);
    row["line_error_mm"] = json!(check.plane);
    row["cylinder_error_mm"] = json!(check.cylinder);
    Ok(row)
}

pub(super) fn observe(design: &Design, shape: &Shape, guides: &[MaterialGuide], warnings: &mut Vec<String>) -> Result<Vec<Value>> {
    if guides.is_empty() {
        return Ok(Vec::new());
    }
    let stems = guides.iter().flat_map(|g| [g.wall.as_deref(), g.cylinder.as_deref()]).flatten().collect();
    let lineage = design.material_face_sources(shape, stems)?;
    let surfaces = shape.face_surfaces()?;
    let faces = shape.faces();
    if faces.len() != surfaces.len() {
        return Err(refused("The body has no consistent face and analytic support inventory for its sketch guides".to_string()));
    }
    let rows = guides.iter().map(|g| observation(g, faces, &surfaces, &lineage)).collect::<Result<Vec<_>>>()?;
    let missing = rows.iter().filter(|row| row["state"] != "measured").count();
    if missing > 0 {
        warnings.push(format!(
            "Could not measure the material supports for {missing} sketch guide(s). Check the original faces and the guide_supports record."
        ));
    }
    Ok(rows)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    fn face(name: &str) -> Face {
        Face { name: name.into(), exact: true, members: vec![], kept_surface: None }
    }

    fn sources() -> Inventory {
        Inventory::from([("F7:side:segment".into(), vec![1]), ("F8:side".into(), vec![0, 2])])
    }

    fn design(a: f64, scale: f64) -> (MaterialGuide, [Face; 4], [Option<FaceSurface>; 4]) {
        let c = scale * a.cos();
        let s = scale * a.sin();
        let origin = [7. * scale, -3. * scale, 2. * scale];
        let at = |u: f64| [origin[0] + c - u * s, origin[1] + s + u * c];
        let g = MaterialGuide {
            line: "line".into(),
            guide: "guide".into(),
            wall: Some("F7:side:segment".into()),
            cylinder: Some("F8:side".into()),
            center_mm: [origin[0], origin[1]],
            segment_mm: [at(-3.), at(2.)],
            radius_mm: scale,
            limit_mm: scale * 1e-6,
        };
        let plane = Some(FaceSurface::Plane { point: [at(0.)[0], at(0.)[1], 0.], normal: [-c / scale, -s / scale, 0.] });
        let disk = Some(FaceSurface::Cylinder { origin, axis: [0., 0., -1.], radius: scale });
        let faces = [face("F8:side#[b]"), face("F7:side:segment"), face("F8:side#[a]"), face("F8:side:inner")];
        (g, faces, [disk, plane, disk, None])
    }

    #[test]
    fn verify_every_split_support_in_the_original_frame() {
        for i in 0..50 {
            let a = (37 * i % 97) as f64 * TAU / 97.;
            for scale in [0.125, 1., 128.] {
                let (g, faces, mut parts) = design(a, scale);
                let mut disk = parts[0].unwrap();
                let FaceSurface::Cylinder { radius, .. } = &mut disk else { unreachable!() };
                *radius -= g.limit_mm / 3.;
                parts[0] = Some(disk);
                let row = observation(&g, &faces, &parts, &sources()).unwrap();
                assert_eq!(row["state"], "measured");
                assert_eq!(row["cylinder_faces"], json!(["F8:side#[a]", "F8:side#[b]"]));
                assert!(row["clearance_mm"][0].as_f64().unwrap().abs() < 1e-12 * scale);
                assert!((row["clearance_mm"][1].as_f64().unwrap() - g.limit_mm / 3.).abs() < 1e-12 * scale);
                assert!(row["line_error_mm"].as_f64().unwrap() < 1e-12 * scale);
            }
        }
    }

    #[test]
    fn no_recovery_by_proximity_or_by_selecting_only_the_first_piece() {
        let (g, mut faces, mut parts) = design(0., 1.);
        assert_eq!(observation(&g, &faces, &parts, &Inventory::new()).unwrap()["state"], "unresolved_ownership");
        // The modelling history can coalesce a coplanar side into an earlier one.
        faces[1].name = "F2:side:other".into();
        let row = observation(&g, &faces, &parts, &sources()).unwrap();
        assert_eq!(row["line_origin"], "F7:side:segment");
        assert_eq!(row["line_faces"], json!(["F2:side:other"]));
        faces[0].exact = false;
        assert_eq!(observation(&g, &faces, &parts, &sources()).unwrap()["state"], "unresolved_ownership");
        faces[0].exact = true;
        faces[1].members.push("absorbed".into());
        assert_eq!(observation(&g, &faces, &parts, &sources()).unwrap()["state"], "unresolved_ownership");
        faces[1].members.clear();
        parts[2] = parts[1];
        assert_eq!(observation(&g, &faces, &parts, &sources()).unwrap()["state"], "unsupported_surface");
        parts[2] = Some(FaceSurface::Cylinder { origin: [7., -3., 0.], axis: [0., 0., 1.], radius: 1. + 2. * g.limit_mm });
        assert!(observation(&g, &faces, &parts, &sources()).is_err());
        parts[2] = parts[0];
        parts[1] = Some(FaceSurface::Plane { point: [8., -3., 0.], normal: [0., 1., 0.] });
        assert!(observation(&g, &faces, &parts, &sources()).is_err());
        parts[1] = Some(FaceSurface::Plane { point: [8., -3., 0.], normal: [0., 0., 1.] });
        assert_eq!(observation(&g, &faces, &parts, &sources()).unwrap()["state"], "unsupported_surface");
    }
}
