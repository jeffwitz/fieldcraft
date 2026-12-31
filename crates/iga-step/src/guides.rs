//! Explicit material ownership for a sketch tangent. An auxiliary circle
//! may have no face of its own. Only the selected complete disk supplies
//! the cylinder. Pass names and the measured frame to the host together.
use super::{Result, refused};
use num_traits::ToPrimitive;
use solidcraft_trivariate::section_patches::columns::GuideSupport;

pub struct MaterialGuide {
    pub line: String,
    pub guide: String,
    pub wall: Option<String>,
    pub cylinder: Option<String>,
    pub segment_mm: [[f64; 2]; 2],
    pub center_mm: [f64; 2],
    pub radius_mm: f64,
    pub limit_mm: f64,
}

fn feature(operation: &str) -> Option<u64> {
    operation.strip_prefix("feature-")?.parse().ok()
}

fn sketch_curve<'a>(operation: &str, curve: &'a str) -> Option<&'a str> {
    let (sketch, entity) = curve.strip_prefix(operation)?.strip_prefix("/sketch-")?.split_once('/')?;
    sketch.parse::<u64>().ok()?;
    // '#' introduces a split in a host face identity. Do not invent a
    // correspondence when the unescaped entity itself contains one.
    (!entity.is_empty() && !entity.contains('#')).then_some(entity)
}

fn wall(operation: &str, curve: &str) -> Option<String> {
    Some(format!("F{}:side:{}", feature(operation)?, sketch_curve(operation, curve)?))
}

fn cylinder<'a>(operation: &str, pieces: impl IntoIterator<Item = &'a str>) -> Option<String> {
    // All the generated arc names must refer to the same material circle.
    let mut origin = None;
    for name in pieces {
        let (source, arc) = name.rsplit_once('/')?;
        arc.parse::<usize>().ok()?;
        if origin.replace(source).is_some_and(|s| s != source) {
            return None;
        }
    }
    let source = origin?;
    if source == operation { Some(format!("F{}:side", feature(operation)?)) } else { wall(operation, source) }
}

fn mm(length: impl ToPrimitive) -> Result<f64> {
    length.to_f64().filter(|v| v.is_finite()).ok_or_else(|| refused("A tangent support coordinate exceeds the verification range"))
}

fn distance(length2: impl ToPrimitive) -> Result<f64> {
    let d = mm(length2)?.sqrt();
    if !(d > 0.) {
        return Err(refused("A tangent support length is outside the verification range"));
    }
    Ok(d)
}

pub(crate) fn material_guide(record: GuideSupport) -> Result<MaterialGuide> {
    let [[ax, ay], [bx, by]] = record.segment_mm;
    let [x, y] = record.center_mm;
    Ok(MaterialGuide {
        wall: wall(&record.line_operation, &record.line),
        cylinder: cylinder(&record.disk_operation, record.disk_entities.iter().map(String::as_str)),
        line: record.line,
        guide: record.guide,
        segment_mm: [[mm(ax)?, mm(ay)?], [mm(bx)?, mm(by)?]],
        center_mm: [mm(x)?, mm(y)?],
        radius_mm: distance(record.radius_mm2)?,
        limit_mm: distance(record.limit_mm2)?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn only_a_unique_material_owner_names_the_cylinder() {
        let op = "feature-7";
        assert_eq!(cylinder(op, ["feature-7/1", "feature-7/0"]).as_deref(), Some("F7:side"));
        assert_eq!(cylinder(op, ["feature-7/sketch-5/rim/0", "feature-7/sketch-5/rim/2"]).as_deref(), Some("F7:side:rim"));
        assert_eq!(wall(op, "feature-7/sketch-5/inner/wall").as_deref(), Some("F7:side:inner/wall"));
        assert!(wall(op, "feature-72/sketch-5/line").is_none());
        assert!(wall(op, "feature-7/sketch-5/doc#1").is_none());
        assert!(cylinder(op, ["feature-8/0"]).is_none());
        assert!(cylinder(op, ["feature-7/sketch-5/rim/0", "feature-7/sketch-5/bore/1"]).is_none());
        assert!(cylinder(op, []).is_none());
    }
}
