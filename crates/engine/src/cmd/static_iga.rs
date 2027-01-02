//! `solve.static.iga`: a linear static step of one body of the open design, solved on the
//! spline volumes the design's own history makes, with no mesh ([`fieldcraft_iga_step`]). It
//! reads the model as `solve.static.grid` does and keeps its result the same way.

mod guide_support;

use fieldcraft_fcm::Options;
use fieldcraft_fcm_step::{Body, MAX_AT, Part};
use fieldcraft_iga_step::{Problem, RELATIVE_SPACING};
use fieldcraft_mesh::MIN_RELATIVE_TOLERANCE;
use fieldcraft_solver::StaticResult;
use serde_json::{Value, json};
use std::sync::Arc;

use super::opt;
use super::static_grid::{bodies, length_in, part, refused, settled};
use crate::requirement::Requirement;
use crate::results::{DesignStamp, FaceReaction, GridFace, GridResult};
use crate::{CommandKind, CommandSpec, Result, Session, StepResult};

pub const STATIC_IGA: CommandSpec = CommandSpec {
    id: "solve.static.iga",
    label: "Solve Static IGA",
    params: r#"{"step": "Load", "body": "Bracket", "spacing": 4.0, "resolve": "uniform", "tolerance": 0.005, "at": [[0, 0, 0]]} — solves a linear static step (the only one when `step` is left out) for one body of the open design (the only one when `body` is left out) with no mesh, on the spline volumes the design's own features make: at least cubic in displacement, with knots `spacing` apart (automatic sizing starts at a twenty-fourth of the bounding-box diagonal and doubles the spacing when the native grid estimate reaches the sparse assembly budget). Set `resolve` to `"clamps"` at fixed face edges, `"reentrant"` at inside corners, `"edges"` for both or `"steps"` at a loaded shoulder. Use `"native_loads"` to refine the edges of pressure, traction and force selections on native volumes. The material, the step, its supports and its loads are the model's, as solve.static.grid reads them. Native volumes accept complete analytic faces from the design, including cylindrical, conical, spherical and toroidal finishes. Column volumes accept horizontal or vertical planes or axial cylinders. Fixed supports, axis components, planar symmetry, frictionless planes, pressure, traction, total force and gravity are supported. Native volumes (native_uniform, native_clamps or native_edges, also uniform or clamps on transverse tools or supported terminal finishes) accept prescribed Cartesian translations on each support face. Loaded-step grading requires upper caps at one elevation. `tolerance` is that of the triangles the result is drawn on. Returns the `volumes`, the `unknowns`, the largest displacement and von Mises stress with where they are, the reaction of every supported face, the applied and reaction totals, the `volume`, the strain energy and the `points` read. The result is kept as the step's: the results display draws it, and solve.probe, results.reactions and results.export.csv read it; live spline probes require solving the active study"#,
    form: Some(super::forms::SOLVE_STATIC_IGA),
    kind: CommandKind::Model,
    requires: &[Requirement::IgaSource, Requirement::Material, Requirement::Section, Requirement::Step],
    run,
};

use fieldcraft_model::{
    Diagnostic, Severity,
    steps::{Grading, StaticMethod},
};

pub const MESH_IGA: CommandSpec = CommandSpec {
    id: "mesh.iga",
    label: "IGA Mesh",
    params: r#"{"step":"Load","spacing":4.0,"resolve":"uniform"} — select IGA with a minimum degree of three and save its target knot spacing and grading on a static step. Use native_uniform, native_clamps, native_edges or native_loads for native volumes with prescribed translations and any combination of pressures, tractions, total forces and gravity. Use native_edges for shoulders at partial contacts and native_loads for two levels at the edges of loaded faces. The latter requires a surface load. Transverse tools and supported terminal finishes select native volumes automatically. Omit spacing for automatic sizing. Other grading choices are uniform, steps, clamps, reentrant and edges. Solve builds the spans without changing the design or a FEM mesh."#,
    form: Some(super::forms::MESH_IGA),
    kind: CommandKind::Model,
    requires: &[Requirement::IgaSource, Requirement::Step],
    run: settings,
};

fn settings(s: &mut Session, p: &Value) -> Result<Value> {
    let name: &str = super::req(p, "step")?;
    let mut step = s.model.step(name).cloned().ok_or_else(|| crate::EngineError::Params(format!("no step `{name}`")))?;
    let shapes = bodies(s, p, &mut Vec::new())?;
    let [shape] = shapes.as_slice() else { return Err(refused("IGA needs one design body".into())) };
    let spacing = length_in(s, p, "spacing", (1e-3, 1.0), crate::units::geometry_length(shape.size()?))?;
    let resolve = opt(p, "resolve")?.unwrap_or_default();
    step.method = StaticMethod::Iga { spacing, resolve };
    s.model.replace_step(step)?;
    Ok(json!({"step":name,"method":"iga","degree":fieldcraft_iga_step::DEGREE,"degree_policy":"minimum","spacing":spacing,"resolve":resolve}))
}

#[derive(Clone, Copy, PartialEq)]
enum Action {
    Checklist,
    CheckFaces,
    Solve,
}

/// A single, immutable tessellation shared by snapshots of the study. Neither the
/// selected sets nor anything derived from a load, the mesh or a solve is cached.
/// DesignStamp holds a weak identity, including splits, name changes and edits.
pub(crate) struct IgaWall {
    design: DesignStamp,
    tolerance: f64,
    surface: Arc<Part>,
}

impl std::fmt::Debug for IgaWall {
    fn fmt(&self, fmt: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        fmt.debug_struct("IgaWall").field("tolerance", &self.tolerance).finish_non_exhaustive()
    }
}

impl Session {
    /// Only single-body designs reach IGA. Obtain the shape from the very same
    /// immutable design that we stamp, even when two bodies would share a name.
    pub(crate) fn iga_part(&self, tolerance: f64) -> Result<Arc<Part>> {
        let design = self.design.as_ref().ok_or_else(|| refused("no open design".into()))?;
        let [shape] = design.bodies.as_slice() else {
            return Err(refused("IGA requires a design with one solid body".into()));
        };
        fieldcraft_model::progress::check()?;
        if let Ok(guard) = self.iga_wall.lock()
            && let Some(hit) = guard.as_ref().filter(|hit| hit.tolerance == tolerance && hit.design.is(Some(design)))
        {
            return Ok(hit.surface.clone());
        }
        // Never hold the session lock while meshing. Concurrent misses can
        // compute independently. Each caller returns its own matching result.
        let surface = Arc::new(part(shape, tolerance)?);
        if let Ok(mut guard) = self.iga_wall.lock() {
            *guard = Some(IgaWall { design: DesignStamp::of(Some(design)), tolerance, surface: surface.clone() });
        }
        Ok(surface)
    }
}

impl Session {
    /// A fast source check for ribbon, step forms, stored methods and scripts.
    pub fn iga_source_issue(&self) -> Option<&'static str> {
        match self.design.as_deref() {
            None => Some("Open a SolidCraft solid with construction history to use IGA."),
            Some(design) => design.iga_source_issue(),
        }
    }

    pub(super) fn require_iga_source(&self) -> Result<()> {
        if let Some(reason) = self.iga_source_issue() {
            return Err(refused(format!("IGA unavailable. {reason}")));
        }
        Ok(())
    }

    /// Check the data the selected method actually consumes. No CAD reconstruction,
    /// matrix assembly or factorization in the UI checklist.
    pub fn setup_diagnostics(&self) -> Vec<Diagnostic> {
        self.iga_diagnostics(Action::Checklist)
    }

    pub(crate) fn check_faces(&self) -> Vec<Diagnostic> {
        self.iga_diagnostics(Action::CheckFaces)
    }

    fn iga_diagnostics(&self, action: Action) -> Vec<Diagnostic> {
        let steps = self.model.steps();
        let mut out =
            if !steps.is_empty() && steps.iter().all(|st| matches!(st.method, StaticMethod::Iga { .. })) { Vec::new() } else { self.model.check() };
        for st in steps.iter().filter(|st| matches!(st.method, StaticMethod::Iga { .. })) {
            let mut params = json!(st.method);
            params["step"] = json!(st.name);
            let subject = format!("IGA step `{}`", st.name);
            let mut warnings = Vec::new();
            if let Err(e) = evaluate(self, &params, &mut warnings, action) {
                out.push(Diagnostic { severity: Severity::Error, subject: subject.clone(), message: e.to_string() });
            }
            out.extend(warnings.into_iter().map(|message| Diagnostic { severity: Severity::Warning, subject: subject.clone(), message }));
        }
        out
    }
}

fn run(s: &mut Session, p: &Value) -> Result<Value> {
    let (reply, result) = evaluate(s, p, &mut Vec::new(), Action::Solve)?
        .ok_or_else(|| crate::EngineError::Params("The IGA step returned no solution. Check its active faces and solve again.".into()))?;
    s.store_result(result);
    Ok(reply)
}

fn evaluate(s: &Session, p: &Value, warnings: &mut Vec<String>, action: Action) -> Result<Option<(Value, StepResult)>> {
    s.require_iga_source()?;
    let resolve = opt::<Grading>(p, "resolve")?.unwrap_or_default();
    let at = if p.get("at").is_some() { super::points(p, "at", MAX_AT)? } else { Vec::new() };
    let shapes = bodies(s, p, warnings)?;
    let [shape] = shapes.as_slice() else {
        return Err(refused("several bodies on spline volumes: give one `body` (solve.static.grid solves bonded bodies)".into()));
    };
    let model = &s.model;
    let step = fieldcraft_fcm_step::step(model, opt::<String>(p, "step")?.as_deref())?;
    let (material, material_name) = fieldcraft_fcm_step::material(model, &shape.name, warnings)?;
    if !model.bonds().is_empty() || !model.connectors().is_empty() {
        return Err(refused("IGA supports one body without bonds or connectors".into()));
    }
    if step.loads.is_empty() && !step.boundary_conditions.iter().any(|name| model.boundary_condition(name).is_some_and(|bc| bc.drives())) {
        return Err(refused("activate a load or prescribe a nonzero displacement on this step".into()));
    }
    let design = s.design.as_deref().ok_or_else(|| refused("no open design".into()))?;
    if design.bodies.len() != 1 {
        return Err(refused("IGA requires a design with one solid body".into()));
    }
    if step.boundary_conditions.is_empty() {
        return Err(refused("activate at least one support on a geometry face set".into()));
    }
    // Opening the study and editing a definition must never tessellate the CAD body.
    if action == Action::Checklist {
        return Ok(None);
    }
    let diagonal = crate::units::geometry_length(shape.size()?);
    let requested = length_in(s, p, "spacing", (1e-3, 1.0), diagonal)?;
    let spacing = requested.unwrap_or(RELATIVE_SPACING * diagonal);
    let history = design.history_script()?;
    let native = fieldcraft_iga_step::uses_parents(&history, resolve)?;
    let options = Options::new(spacing);
    let tolerance = match length_in(s, p, "tolerance", (MIN_RELATIVE_TOLERANCE, 1.0), diagonal)? {
        Some(tolerance) => tolerance,
        None => {
            let mut chord = fieldcraft_fcm_step::tolerance(&options, diagonal)?;
            if native {
                use fieldcraft_geometry::FaceSurface;
                for surface in shape.face_surfaces()?.into_iter().flatten() {
                    let radius = match surface {
                        FaceSurface::Cylinder { radius, .. } | FaceSurface::Sphere { radius, .. } => radius,
                        FaceSurface::Torus { minor, .. } => minor,
                        _ => continue,
                    };
                    chord = chord.min(fieldcraft_iga_step::verification_chord(crate::units::geometry_length(radius)));
                }
            }
            chord.max(MIN_RELATIVE_TOLERANCE * diagonal)
        }
    };
    let part = s.iga_part(tolerance)?;
    let body = [Body { part: &part, material: &material, material_name, options: &options, tolerance }];
    let supports = fieldcraft_fcm_step::iga_supports(model, &[&part], step, warnings)?.pop().unwrap_or_default();
    let mut loads = vec![];
    for name in &step.loads {
        let mut single = step.clone();
        single.loads = std::collections::BTreeSet::from([name.clone()]);
        loads.push(fieldcraft_fcm_step::loads(model, &body, &single, warnings)?.pop().unwrap_or_default());
    }
    fieldcraft_iga_step::check_selections(&part, &supports, &loads, resolve, native)?;
    if action == Action::CheckFaces {
        return Ok(None);
    }
    let measured = shape.measure()?;
    let mut warnings = std::mem::take(warnings);
    match solved.construction {
        "section_layout" => warnings.push(
            "Native IGA used the certified planar section layout. See construction and profile_bound_mm in the solve reply.".into(),
        ),
        "section_layout_fallback" => warnings.push(
            "The certified planar section layout did not build this history; native IGA used its existing fallback construction.".into(),
        ),
        _ => {}
    }
    warnings.push("The project keeps IGA settings only. Run Solve again after reopening to display the fields.".into());
    warnings.push("IGA surface stresses are sampled. A peak at a sharp edge or the boundary of a clamp may grow under refinement, even with a fillet. Compare probes at fixed distances.".into());
    fieldcraft_model::progress::check()?;
    let solver = if requested.is_none() { fieldcraft_iga_step::solve_automatic } else { fieldcraft_iga_step::solve };
    let solved = solver(&Problem {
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
    let guide_supports = guide_support::observe(design, shape, &solved.contacts.material_guides, &mut warnings)?;
    let sketch_contacts: Vec<Value> = solved
        .contacts
        .sketch_contacts
        .as_deref()
        .map(serde_json::from_str)
        .transpose()
        .map_err(|_| refused("Invalid sketch contact evidence".into()))?
        .unwrap_or_default();
    if sketch_contacts.iter().any(|e| e["radius_bound_mm"].is_string()) {
        warnings.push("Experimental height transition. A guide adjusted a circular support while both profile endpoints stayed fixed. See radius_bound_mm for the input correction and guide_supports for the separate check on the rebuilt body.".into());
    } else if solved.construction == "column_transition" {
        warnings.push(format!(
            "Experimental height transition. Adjusted {} profile endpoints. Check contact_bound_mm2 and compare material with the original drawing before interpreting results.",
            solved.contacts.count
        ));
    } else if let Some(message) = solved.contacts.warning() {
        warnings.push(message);
    }
    if solved.profile_bound_mm.is_some() {
        warnings.push("The geometry includes a bounded profile approximation. See profile_bound_mm in the solve summary.".into());
    }
    if solved.native.redundant_edges() {
        warnings.push(
            "Reentrant edge grading added no knots beyond clamp grading at this spacing. Check the sharp edges and compare a finer solution.".into(),
        );
    }
    if spacing != solved.spacing {
        warnings.push(format!(
            "Automatic IGA spacing increased by a factor of {} to fit the estimated sparse matrix budget. Check convergence before using stress peaks.",
            solved.spacing / spacing
        ));
    }
    let spacing = solved.spacing;
    let vertices = solved.native.parent_vertices();
    let rails = solved.native.parent_rails();
    if let Some(lines) = rails.filter(|v| !v.is_empty()) {
        warnings.push(format!(
            "Native IGA used two-sector quadrature on {} tangent rail intervals. Stress is undefined on the closed rails. Displacement remains available.",
            lines.len()
        ));
    }
    let ranges = solved.native.parent_ranges();
    let degrees = ranges.map_or([fieldcraft_iga_step::DEGREE; 2], |(degrees, _)| degrees);
    if let Some(points) = vertices.filter(|v| !v.is_empty()) {
        warnings.push(format!(
            "Native IGA used singular quadrature at {} isolated map vertices. Stress is undefined at these points. Check probes away from them.",
            points.len()
        ));
    }
    use fieldcraft_fcm_step::sampled::{MOST_POINTS, MOST_ROUNDS, Stopped};
    let display_limit = solved.sampled.stopped.map(|reason| {
        let (kind, cap) = match reason {
            Stopped::Points => ("points", MOST_POINTS),
            Stopped::Rounds => ("rounds", MOST_ROUNDS),
        };
        warnings.push(format!(
            "Surface sampling reached its refinement limit ({cap} {kind}). This affects only the plot. Use a path through the native field to check local peaks."
        ));
        json!({"kind":kind, "cap":cap})
    });
    let mut unread = 0;
    let mut value_only = 0;
    let displacement = solved
        .sampled
        .points
        .iter()
        .zip(&solved.sampled.values)
        .map(|(&x, read)| {
            if let Some((u, _)) = *read {
                u
            } else if let Some(u) = solved.native.isolated_displacement(x) {
                value_only += 1;
                u
            } else {
                unread += 1;
                [f64::NAN; 3]
            }
        })
        .collect::<Vec<_>>();
    if unread > 0 {
        warnings.push(format!("No verified IGA reading at {unread} points of the drawn surface. These points have no value."));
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
                "displacement": read.map(|(u, _)| u).or_else(|| solved.native.isolated_displacement(*x)),
                "stress": read.map(|(_, stress)| stress),
                "von_mises": read.map(|(_, stress)| fieldcraft_fem::von_mises(&stress)),
            })
        })
        .collect();
    let sampled_travel = peak(solved.max_displacement);
    let maximum = if let Some(t) = solved.native.exterior_travel() {
        if !t.complete {
            warnings.push(format!(
                "The displacement search on exterior spline faces stopped with a relative gap of {:.3e}. The value is an evaluated displacement.",
                t.relative_gap
            ));
        }
        Some(json!({
            "method":"native_exterior",
            "value": t.value,
            "at": t.at,
            "displacement": t.displacement,
            "body":part.name(),
            "face":t.face.map(|tag|part.face_name(tag)),
            "parent":t.parent,
            "region":t.region,
            "uvw":t.uvw,
            "upper_estimate":t.upper_estimate,
            "relative_gap":t.relative_gap,
            "complete":t.complete,
            "subdivisions":t.subdivisions
        }))
    } else {
        sampled_travel.clone()
    };
    let reply = json!({
        "step": step.name,
        "method": "iga", "solved_by": "IGA",
        "body": part.name(),
        "material": material_name,
        "construction":solved.construction,
        "profile_bound_mm":solved.profile_bound_mm,
        "displaced_contacts":solved.contacts.count,
        "contact_bound_mm2":solved.contacts.max_mm2,
        "sketch_contacts":sketch_contacts,
        "guide_supports":guide_supports,
        "volume_solver": if vertices.is_some() { "parents" } else { "columns" },
        "face_map":solved.native.face_bindings().map(|links|super::iga_faces::summary(links,None)),
        "singular_span_vertices": vertices,
        "singular_span_rails": rails,
        "volumes": solved.volumes,
        "knot_spans": solved.spans,
        "degree": degrees[1],
        "degree_range": degrees,
        "gauss_order_range": ranges.map(|(_,orders)|orders),
        "spacing": spacing,
        "automatic_spacing": requested.is_none(),
        "resolve": resolve,
        "tolerance": tolerance,
        "samples": solved.sampled.points.len(),
        "surface_readings": {
            "with_stress":displacement.len() - unread - value_only,
            "displacement_only":value_only,
            "unresolved":unread,
            "refinement_limit":display_limit
        },
        "unknowns": solved.unknowns,
        "max_von_mises": peak(solved.max_von_mises),
        "max_displacement": maximum,
        "sampled_max_displacement": sampled_travel,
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
        displacement,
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
        native: Some(solved.native),
        iga: true,
        design: DesignStamp::of(s.design.as_ref()),
        bodies: vec![part.name().to_string()],
        result,
        display,
        point_face: solved.point_faces,
        faces: (0..tags).map(|tag| GridFace { body: 0, name: part.face_name(tag) }).collect(),
        reactions,
    };
    Ok(Some((reply, StepResult::Grid(Box::new(grid)))))
}
