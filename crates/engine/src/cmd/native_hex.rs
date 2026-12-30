//! Quadratic mesh on one constructive design. Commit only after all checks.
use crate::{CommandKind, CommandSpec, EngineError, Result, Session, requirement::Requirement};
use fieldcraft_model::{ElementKind, GeometryRef};
use serde_json::{Value, json};

pub const COMMAND: CommandSpec = CommandSpec {
    id: "mesh.hex.native",
    label: "Trivariate Hex20",
    params: r#"{"size":6.0} — mesh a single constructive design from its spline volumes. Supply a target element length. Uses automatic compatible subdivisions, independent of edge seeds. Keeps the design and geometry sets. Set resolve to clamps, reentrant or edges. Use step for restrained faces and levels from 1 to 3."#,
    form: Some(super::forms::NATIVE_HEX),
    kind: CommandKind::Model,
    requires: &[Requirement::IgaSource],
    run,
};

fn run(s: &mut Session, p: &Value) -> Result<Value> {
    s.require_iga_source()?;
    let design = s.design.as_deref().ok_or_else(|| EngineError::Params("open a design first".into()))?;
    let [shape] = design.bodies.as_slice() else { return Err(EngineError::Params("Trivariate Hex20 requires one solid".into())) };
    let size = super::hex::number(p, "size")?.ok_or_else(|| EngineError::Params("specify target size".into()))?;
    let tol = fieldcraft_mesh::DEFAULT_RELATIVE_TOLERANCE * shape.size()? * 1e-3;
    let part = super::static_grid::part(shape, tol)?;
    let geom = shape.measure()?;
    let mut warnings = vec![];
    use fieldcraft_model::steps::Grading;
    let mode = super::opt::<Grading>(p, "resolve")?.unwrap_or_default();
    if matches!(mode, Grading::NativeUniform | Grading::NativeClamps | Grading::NativeEdges | Grading::NativeLoads) {
        return Err(EngineError::Params("Native volume grading is available only in the IGA step".into()));
    }
    if mode == Grading::Steps {
        return Err(EngineError::Params("Use reentrant to grade inside edges".into()));
    }
    let depth = super::opt::<usize>(p, "levels")?.unwrap_or(1);
    if !(1..=3).contains(&depth) {
        return Err(EngineError::Params("Expected 1 to 3 edge levels".into()));
    }
    let mut refine = fieldcraft_iga_step::hex::Refinement {
        reentrant: matches!(mode, Grading::Reentrant | Grading::Edges),
        levels: if mode == Grading::Uniform { 0 } else { depth },
        ..Default::default()
    };
    if matches!(mode, Grading::Clamps | Grading::Edges) {
        let step = fieldcraft_fcm_step::step(&s.model, super::opt::<String>(p, "step")?.as_deref())?;
        let supports = fieldcraft_fcm_step::iga_supports(&s.model, &[&part], step, &mut warnings)?;
        refine.clamps.extend(supports.into_iter().flatten().filter(|s| s.fixed == [true; 3]).map(|s| s.face));
        if refine.clamps.is_empty() && mode == Grading::Clamps {
            return Err(EngineError::Params("Clamp grading needs a fully fixed face on the selected static step".into()));
        }
    }
    let (m, tags) =
        fieldcraft_iga_step::hex::graded(&design.history_script()?, size, &part, geom.volume, [geom.bbox_min, geom.bbox_max], tol, &refine)
            .map_err(EngineError::Params)?;
    let mut model = s.model.clone();
    let cleared = super::replace::clear(&mut model, [shape.name.as_str()]);
    let (base, first) = super::fresh_labels(&model, m.nodes.len(), m.elements.len())?;
    for (i, &point) in m.nodes.iter().enumerate() {
        model.set_node(base + i as u32, point)?;
    }
    let body = model.geometry_tag(&GeometryRef::body(shape.name.as_str())?)?;
    for (i, row) in m.elements.iter().enumerate() {
        let label = first + i as u32;
        model.set_element(label, ElementKind::Hex20, row.iter().map(|j| base + j).collect())?;
        model.tag_element(label, body)?;
    }
    for (&(e, face, _), tag) in m.skin.iter().zip(tags) {
        let owner = model.geometry_tag(&GeometryRef::face(shape.name.as_str(), part.face_name(tag))?)?;
        model.tag_element_face(first + e as u32, face as u8 + 1, owner)?;
    }
    if m.low > 0 {
        warnings.push(format!("{} Hex20 below 0.2 scaled Jacobian. Review mesh quality before solving.", m.low));
    }
    if m.fraction == 0. {
        warnings.push("Kept the native grid after checking mesh quality.".to_string())
    }
    if let Some(message) = m.contacts.warning() {
        warnings.push(message);
    }
    if m.profile_bound_mm.is_some() {
        warnings.push("Rounded sketch inputs were reconciled within the reported profile bound.".to_string());
    }
    let result = json!({"kind":"hex20","profile_bound_mm":m.profile_bound_mm,"displaced_contacts":m.contacts.count,"contact_bound_mm2":m.contacts.max_mm2,"resolve":mode,"levels":refine.levels,"nodes":m.nodes.len(),"elements":m.elements.len(),"boundary_faces":m.skin.len(),"motion_fraction":m.fraction,"min_scaled_jacobian":m.minimum,"max_edge_ratio":m.ratio,"marked":m.low,"warnings":warnings});
    s.model = model;
    Ok(cleared.report(s, result))
}
