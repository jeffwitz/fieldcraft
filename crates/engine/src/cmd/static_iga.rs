//! `solve.static.iga`: a linear static step of one body of the open design, solved on the
//! spline volumes the design's own history makes, with no mesh ([`fieldcraft_iga_step`]). It
//! reads the model as `solve.static.grid` does and keeps its result the same way.

use fieldcraft_fcm::Options;
use fieldcraft_fcm_step::{Body, MAX_AT};
use fieldcraft_iga_step::{Problem, RELATIVE_SPACING};
use fieldcraft_mesh::MIN_RELATIVE_TOLERANCE;
use fieldcraft_solver::StaticResult;
use serde_json::{Value, json};

use super::opt;
use super::static_grid::{bodies, length_in, part, refused, settled, word};
use crate::requirement::Requirement;
use crate::results::{DesignStamp, FaceReaction, GridFace, GridResult};
use crate::{CommandKind, CommandSpec, Result, Session, StepResult};

pub const STATIC_IGA: CommandSpec = CommandSpec {
    id: "solve.static.iga",
    label: "Solve Static IGA",
    params: r#"{"step": "Load", "body": "Bracket", "spacing": 4.0, "resolve": "uniform", "tolerance": 0.005, "at": [[0, 0, 0]]} — solves a linear static step (the only one when `step` is left out) for one body of the open design (the only one when `body` is left out) with no mesh, on the spline volumes the design's own features make: cubic in displacement, with knots `spacing` apart (a twenty-fourth of the bounding-box diagonal when left out). With `resolve` `"steps"` the knots close up towards the inner corner under a loaded step. The material, the step, its supports and its loads are the model's, as solve.static.grid reads them. For now a support clamps whole horizontal faces, and a load (pressure, traction, force) acts on whole horizontal faces; anything else is refused by name, as is a design whose features make no volumes. `tolerance` is that of the triangles the result is drawn on. Returns the `volumes`, the `unknowns`, the largest displacement and von Mises stress with where they are, the reaction of every supported face, the applied and reaction totals, the `volume`, the strain energy and the `points` read. The result is kept as the step's: the results display draws it, and solve.probe, results.reactions and results.export.csv read it; the model file does not keep it"#,
    form: Some(super::forms::SOLVE_STATIC_IGA),
    kind: CommandKind::Model,
    requires: &[Requirement::Design, Requirement::Material, Requirement::Section, Requirement::Step],
    run,
};

fn run(s: &mut Session, p: &Value) -> Result<Value> {
    let resolve = word(p, "resolve", &[("uniform", false), ("steps", true)])?.unwrap_or(false);
    let at = if p.get("at").is_some() { super::points(p, "at", MAX_AT)? } else { Vec::new() };
    let mut warnings = Vec::new();
    let shapes = bodies(s, p, &mut warnings)?;
    let [shape] = shapes.as_slice() else {
        return Err(refused("several bodies on spline volumes: give one `body` (solve.static.grid solves bonded bodies)".into()));
    };
    let model = &s.model;
    let step = fieldcraft_fcm_step::step(model, opt::<String>(p, "step")?.as_deref())?;
    let (material, material_name) = fieldcraft_fcm_step::material(model, &shape.name, &mut warnings)?;
    let diagonal = crate::units::geometry_length(shape.size()?);
    let spacing = length_in(s, p, "spacing", (1e-3, 1.0), diagonal)?.unwrap_or(RELATIVE_SPACING * diagonal);
    let options = Options::new(spacing);
    let tolerance = match length_in(s, p, "tolerance", (MIN_RELATIVE_TOLERANCE, 1.0), diagonal)? {
        Some(tolerance) => tolerance,
        None => fieldcraft_fcm_step::tolerance(&options, diagonal)?,
    };
    if !model.bonds().is_empty() || !model.connectors().is_empty() {
        return Err(refused("IGA supports one body without bonds or connectors".into()));
    }
    let measured = shape.measure()?;
    let part = part(shape, tolerance)?;
    let body = [Body { part: &part, material: &material, material_name, options: &options, tolerance }];
    let supports = fieldcraft_fcm_step::supports(model, &[&part], step, &mut warnings)?.pop().unwrap_or_default();
    let mut loads = vec![];
    for name in &step.loads {
        let mut single = step.clone();
        single.loads = std::collections::BTreeSet::from([name.clone()]);
        loads.push(fieldcraft_fcm_step::loads(model, &body, &single, &mut warnings)?.pop().unwrap_or_default());
    }
    let design = s.design.as_deref().ok_or_else(|| refused("no open design".into()))?;
    if design.bodies.len() != 1 {
        return Err(refused("IGA requires a design with one solid body".into()));
    }
    let history = design.history_script()?;
    warnings.push("IGA surface stresses are sampled. A peak at a sharp re-entrant edge is not a converged material stress.".into());
    fieldcraft_model::progress::check()?;
    let solved = fieldcraft_iga_step::solve(&Problem {
        host_volume: measured.volume * 1e-9,
        host_bounds: [measured.bbox_min, measured.bbox_max].map(|p| p.map(crate::units::geometry_length)),
        part: &part,
        material: &material,
        history: &history,
        supports: &supports,
        loads: &loads,
        spacing,
        resolve,
        tolerance,
        at: &at,
    })?;
    let unread = solved.sampled.values.iter().filter(|v| v.is_none()).count();
    if unread > 0 {
        warnings.push(format!("{unread} points of the drawn surface are on no volume: they show no value"));
    }
    let norm = |v: [f64; 3]| v.iter().map(|c| c * c).sum::<f64>().sqrt();
    let forces = norm(solved.applied_total) + solved.reactions.iter().map(|(_, f)| norm(*f)).sum::<f64>();
    let reactions: Vec<FaceReaction> = solved
        .reactions
        .iter()
        .map(|(face, force)| FaceReaction { body: part.name().to_string(), face: part.face_name(*face), force: *force })
        .collect();
    let peak =
        |p: Option<fieldcraft_fcm_step::Peak>| p.map(|p| json!({"value": p.value, "at": p.at, "body": part.name(), "face": part.face_name(p.face)}));
    let points: Vec<Value> = at
        .iter()
        .zip(&solved.points)
        .map(|(x, read)| {
            json!({
                "at": x,
                "displacement": read.map(|(u, _)| u),
                "stress": read.map(|(_, stress)| stress),
                "von_mises": read.map(|(_, stress)| fieldcraft_fem::von_mises(&stress)),
            })
        })
        .collect();
    let reply = json!({
        "step": step.name,
        "method": "iga", "solved_by": "IGA",
        "body": part.name(),
        "material": material_name,
        "volumes": solved.volumes,
        "degree": fieldcraft_iga_step::DEGREE,
        "spacing": spacing,
        "resolve": if resolve { "steps" } else { "uniform" },
        "tolerance": tolerance,
        "samples": solved.sampled.points.len(),
        "unknowns": solved.unknowns,
        "max_von_mises": peak(solved.max_von_mises),
        "max_displacement": peak(solved.max_displacement),
        "applied_total": settled(solved.applied_total, forces),
        "reaction_total": settled(solved.reaction_total, forces),
        "reactions": reactions.iter().map(|r| json!({"body": r.body, "face": r.face, "force": r.force})).collect::<Vec<_>>(),
        "volume": solved.volume,
        "strain_energy": solved.strain_energy,
        "points": points,
        "warnings": warnings,
    });
    let display = super::static_grid::display(&solved.sampled)?;
    let values = &solved.sampled.values;
    let result = StaticResult {
        step: step.name.clone(),
        nodes: display.nodes.iter().map(|node| node.label).collect(),
        displacement: values.iter().map(|read| read.map_or([f64::NAN; 3], |(u, _)| u)).collect(),
        rotation: Vec::new(),
        reaction: Vec::new(),
        reaction_moment: Vec::new(),
        stress: values.iter().map(|read| read.map_or([f64::NAN; 6], |(_, stress)| stress)).collect(),
        von_mises: values.iter().map(|read| read.map_or(f64::NAN, |(_, stress)| fieldcraft_fem::von_mises(&stress))).collect(),
        elements: Vec::new(),
        shells: Vec::new(),
        beams: Vec::new(),
        reference_points: Vec::new(),
        applied_total: solved.applied_total,
        reaction_total: solved.reaction_total,
        stats: fieldcraft_solver::Stats { dofs: solved.unknowns, equations: solved.unknowns, factor_entries: 0, lanczos_vectors: 0 },
        warnings,
        table_ranges: Vec::new(),
        temperature: None,
        nonlinear: None,
        contacts: Vec::new(),
        plastic_strain: Vec::new(),
    };
    let tags = solved.sampled.tri_face.iter().copied().max().map_or(0, |t| t + 1);
    let grid = GridResult {
        iga: true,
        design: DesignStamp::of(s.design.as_ref()),
        bodies: vec![part.name().to_string()],
        result,
        display,
        point_face: solved.point_faces,
        faces: (0..tags).map(|tag| GridFace { body: 0, name: part.face_name(tag) }).collect(),
        reactions,
    };
    s.store_result(StepResult::Grid(Box::new(grid)));
    Ok(reply)
}
