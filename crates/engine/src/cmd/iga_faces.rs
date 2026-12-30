//! Inspect the boundary correspondence of a live native solve without remeshing.
use super::{
    opt,
    results::{Want, step_for},
};
use crate::{CommandKind, CommandSpec, EngineError, Result, Session, requirement::Requirement};
use serde_json::{Value, json};

pub const FACES: CommandSpec = CommandSpec {
    id: "results.iga.faces",
    label: "IGA Face Map",
    params: r#"{"step":"Load","face":"Wall","region":0,"offset":0} — list the CAD faces with active supports or loads, their native regions, volumes, incident spans, control counts and tangential degree ranges. The base spacing is the target used by the solved step before local refinement. Omit face to list all. Without a region filter, each window gives its parent, side and exact parameter intervals. Give a face name and one of its region IDs for support bounds, span starts, control indices and their reduction rows. Read subsequent pages with next as offset. All indices are local to the current native solution."#,
    form: Some(super::forms::IGA_FACES),
    kind: CommandKind::Session,
    requires: &[Requirement::Result, Requirement::NativeFaceMap],
    run,
};

pub(super) fn summary(links: &[fieldcraft_iga_step::Binding], name: Option<&str>) -> Vec<Value> {
    links
        .iter()
        .filter(|l| name.is_none_or(|n| n == l.name))
        .map(|l| {
            json!({
                "face":l.name,"support":l.support,"regions":l.regions,"volumes":l.parents,
                "spans":l.spans,"trace_degree_range":l.trace_degrees,"controls":l.controls,"free_vectors":l.free_vectors,"area":l.area
            })
        })
        .collect()
}

fn run(s: &mut Session, p: &Value) -> Result<Value> {
    let step = step_for(s, p, Want::NativeFaces)?;
    let Some((result, true)) = s.latest_result(&step) else {
        return Err(EngineError::Params("Run Solve again to obtain a current IGA face map".into()));
    };
    let native =
        result.grid().and_then(|g| g.native.as_ref()).ok_or_else(|| EngineError::Params("The selected step has no live IGA solution".into()))?;
    let links = native.face_bindings().ok_or_else(|| EngineError::Params("Select a native volume IGA method and solve again".into()))?;
    let name = opt::<String>(p, "face")?;
    let region = opt::<usize>(p, "region")?;
    let offset = opt::<usize>(p, "offset")?;
    let faces = summary(links, name.as_deref());
    if faces.is_empty() {
        return Err(EngineError::invalid("face", "expected an active support or load face"));
    }
    let mut reply = json!({"step":step,"spacing":native.base_spacing(),"faces":faces});
    let Some(id) = region else {
        if offset.is_some() {
            return Err(EngineError::invalid("offset", "requires a region"));
        }
        let mut windows = Vec::new();
        for l in links.iter().filter(|l| name.as_ref().is_none_or(|s| s == &l.name)) {
            for &id in &l.regions {
                let w = native.trace_window(id).ok_or_else(|| EngineError::Params("Incomplete native window map".into()))?;
                windows.push(json!({"region":id,"parent":w.parent,"parent_id":w.parent_id,
                    "axis":w.axis,"upper":w.upper,"domain":w.domain,"degrees":w.degrees}));
            }
        }
        reply["windows"] = Value::Array(windows);
        return Ok(reply);
    };
    if !links.iter().any(|l| Some(l.name.as_str()) == name.as_deref() && l.regions.contains(&id)) {
        return Err(EngineError::invalid("region", "choose a region listed for the given face"));
    }
    let page = native.trace_page(id, offset.unwrap_or_default()).ok_or_else(|| EngineError::invalid("offset", "outside this region"))?;
    let controls: Vec<_> = page
        .controls
        .iter()
        .map(|c| {
            json!({
                "index":c.index, "row":c.reduction,"component_rows":c.component_rows, "point":c.point,"weight":c.weight,
                "displacement_coefficient":c.displacement_coefficient, "area":c.area,"vector_area":c.vector_area
            })
        })
        .collect();
    reply["trace"] = json!({
        "region":id,"parent":page.parent,"parent_id":page.parent_id,"axis":page.axis,"upper":page.upper,
        "domain":page.domain,"degrees":page.degrees,"knots":page.knots,"shape":page.shape,"spans":page.spans,
        "controls":controls,"prescribed":page.prescribed,"offset":offset.unwrap_or_default(),"next":page.next
    });
    Ok(reply)
}
