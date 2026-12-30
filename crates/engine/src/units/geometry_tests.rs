//! The geometry commands and the meshers through the display system: they work in the
//! geometry's millimetres, and take and give everything in the display units.

use serde_json::{Value, json};

use crate::Session;

/// A session with the design the SolidCraft `commands` build open.
fn design(commands: Value) -> (crate::tests::TempDir, Session) {
    let bytes = fieldcraft_geometry::script_design(&json!({"commands": commands}).to_string()).unwrap();
    let (dir, path) = crate::tests::design_file(&bytes);
    let mut s = Session::default();
    s.execute("geometry.open", &json!({"path": path})).unwrap();
    (dir, s)
}

const INCH: &str = "in-lbf-s-psi";
const SI: &str = "m-kg-s-N-Pa";
const MM: &str = "mm-t-s-N-MPa";

/// A 4 × 2 × 1 inch block (101.6 × 50.8 × 25.4 mm), shown in `system`.
fn block(system: &str) -> (crate::tests::TempDir, Session) {
    let (dir, mut s) = design(json!([{"command": "solid.box", "params": {"length": 101.6, "width": 50.8, "height": 25.4, "body_name": "Block"}}]));
    s.execute("model.units", &json!({"system": system})).unwrap();
    (dir, s)
}

/// One inch (25.4 mm) in `system`'s length unit.
fn inch_in(system: &str) -> f64 {
    match system {
        INCH => 1.0,
        SI => 0.0254,
        _ => 25.4,
    }
}

#[test]
fn a_model_shown_in_inches_or_si_meshes_as_in_millimetres() {
    let mesh = |system: &str, command: &str| {
        let (_dir, mut s) = block(system);
        let h = inch_in(system);
        let r = s.execute(command, &json!({"body": "Block", "size": h / 2.0, "tolerance": h / 100.0})).unwrap();
        (s.model.nodes().clone(), s.model.elements().clone(), r)
    };
    for command in ["mesh.tet.generate", "mesh.hex.generate"] {
        let (nodes, elements, in_mm) = mesh(MM, command);
        assert!(!elements.is_empty(), "{command}");
        for system in [INCH, SI] {
            let (n, e, r) = mesh(system, command);
            assert_eq!((&n, &e), (&nodes, &elements), "{command} in {system}");
            // The reply's volume is the same volume, in the display units.
            let unit = if system == INCH { "in³" } else { "m³" };
            assert_eq!(r["units"]["volume"], unit, "{command}: {r}");
            let v = |r: &Value| r["bodies"][0]["volume"].as_f64().unwrap();
            let expected = if system == INCH { 8.0 } else { 8.0 * 0.0254f64.powi(3) };
            assert!((v(&r) - expected).abs() < 1e-9 * expected, "{command} in {system}: {r}");
            assert!((v(&in_mm) - 8.0 * 25.4f64.powi(3)).abs() < 1e-6, "{in_mm}");
        }
    }
}

#[test]
fn datums_seeds_partitions_and_plans_round_trip_in_inches() {
    let (_dir, mut s) = block(INCH);
    // A datum typed in inches is that point, and its edit form gives the inches back.
    let r = s.execute("geometry.datum", &json!({"name": "Mid", "by": {"type": "offset", "plane": "yz", "offset": 2}})).unwrap();
    assert_eq!((r["point"].clone(), r["units"]["length"].clone()), (json!([2.0, 0.0, 0.0]), json!("in")));
    let stored = *s.model.datum("Mid").unwrap();
    let point = match stored {
        fieldcraft_model::Datum::Plane { point, .. } => point,
        _ => panic!("not a plane"),
    };
    assert!((point[0] - 0.0508).abs() < 1e-15, "{point:?}");
    let (command, params) = crate::cmd::datum_edit_params("Mid", &stored);
    let shown = super::shown_params(command, &params, s.units()).unwrap();
    assert_eq!(shown["by"]["point"], json!([2.0, 0.0, 0.0]));
    s.execute(command, &shown).unwrap();
    assert_eq!(s.model.datum("Mid"), Some(&stored));
    // The partition cuts the block in two halves of 2 inches.
    s.execute("geometry.partition", &json!({"name": "Half", "datum": "Mid"})).unwrap();
    let bodies = s.execute("geometry.bodies", &json!({})).unwrap();
    assert_eq!(bodies.as_array().unwrap().len(), 2, "{bodies}");
    for b in bodies.as_array().unwrap() {
        let width = b["bbox"][1][0].as_f64().unwrap() - b["bbox"][0][0].as_f64().unwrap();
        assert!((width - 2.0).abs() < 1e-9, "{b}");
    }
    // A seed's size typed in inches lists as typed.
    let edge = bodies[0]["edges"][0]["name"].as_str().unwrap().to_string();
    let body = bodies[0]["name"].as_str().unwrap().to_string();
    s.execute("mesh.seed.edge", &json!({"edges": [{"body": body, "edge": edge}], "size": 0.25})).unwrap();
    let seeds = s.execute("mesh.seed.list", &json!({})).unwrap();
    assert_eq!(seeds[0]["size"], json!(0.25), "{seeds}");
    // A plan in inches, applied as the object it replied, is the plan.
    let (_dir, mut s) = block(INCH);
    let mut plan = s.execute("mesh.plan", &json!({"body": "Block", "size": 0.5})).unwrap();
    assert_eq!(plan["size"], json!(0.5), "{plan}");
    assert!(plan["notes"].as_array().into_iter().flatten().all(|n| !n.as_str().unwrap_or_default().contains("mm")), "{plan}");
    let saved = s.model.mesh_plan("Plan-Block").unwrap().clone();
    for k in ["name", "decomposition", "units"] {
        plan.as_object_mut().unwrap().remove(k);
    }
    s.execute("mesh.plan.apply", &json!({"plan": plan, "name": "Again", "symmetry": false})).unwrap();
    let again = s.model.mesh_plan("Again").unwrap();
    assert!((again.size - saved.size).abs() <= 1e-15 * saved.size, "{} {}", again.size, saved.size);
    assert_eq!(again.cuts.len(), saved.cuts.len());
}

/// A journal of a model from before SI storage built on a design typed the numbers of its
/// geometry commands in millimetres, whatever its system: replayed, it gives the same model; a
/// datum typed into it now is recorded with its unit, so the journal replays to the model again.
/// Without a design they followed the declared unit, as the stored datums migrate.
#[test]
fn a_journal_from_before_si_storage_reads_its_millimetres_on_a_design() {
    let bytes = fieldcraft_geometry::script_design(
        &json!({"commands": [{"command": "solid.box", "params": {"length": 20, "width": 20, "height": 20, "body_name": "Block"}}]}).to_string(),
    )
    .unwrap();
    let (_dir, path) = crate::tests::design_file(&bytes);
    let point = |p: f64| json!({"command": "geometry.datum.point", "params": {"name": "P", "by": {"type": "coordinates", "point": [p, 0, 0]}}});
    let script = json!({"units": INCH, "model_units": MM, "commands": [{"command": "geometry.open", "params": {"path": path}}, point(10.0)]});
    let mut s = Session::default();
    s.run_script(&script).unwrap();
    assert_eq!(s.model.datum("P"), Some(&fieldcraft_model::Datum::Point { point: [0.01, 0.0, 0.0] }));
    // The form shows the journal's entry in the display units (millimetres here).
    let (c, p) = s.journal.last().cloned().unwrap();
    assert_eq!(s.journal_params_shown(&c, &p)["by"]["point"], json!([10.0, 0.0, 0.0]));
    // Typed now, in the display system, it is not millimetres.
    s.execute("model.units", &json!({"system": INCH})).unwrap();
    s.execute("geometry.datum.point", &json!({"name": "Q", "by": {"type": "coordinates", "point": [1, 0, 0]}})).unwrap();
    assert_eq!(s.model.datum("Q"), Some(&fieldcraft_model::Datum::Point { point: [0.0254, 0.0, 0.0] }));
    let commands: Vec<Value> = s.journal.iter().map(|(c, p)| json!({"command": c, "params": p})).collect();
    let mut replayed = Session::default();
    let h = &s.journal_header;
    replayed.run_script(&json!({"units": h.units, "model_units": h.model_units, "commands": commands})).unwrap();
    assert_eq!(replayed.model.datums(), s.model.datums());

    // Without a design, in the journal's inches.
    let mut free = Session::default();
    free.run_script(&json!({"units": INCH, "model_units": INCH, "commands": [point(10.0)]})).unwrap();
    assert_eq!(free.model.datum("P"), Some(&fieldcraft_model::Datum::Point { point: [0.254, 0.0, 0.0] }));
}

/// Every string a geometry or mesh command gives back (its reply's text, its errors) names
/// lengths in the display units: run in inches, none says millimetres.
#[test]
fn geometry_and_mesh_replies_name_no_fixed_unit() {
    fn strings(v: &Value, out: &mut Vec<String>) {
        match v {
            Value::String(s) => out.push(s.clone()),
            Value::Array(a) => a.iter().for_each(|x| strings(x, out)),
            // A feature's `definition` is the design's own text, as its author wrote it.
            Value::Object(o) => o.iter().filter(|(k, _)| *k != "definition").for_each(|(_, x)| strings(x, out)),
            _ => {}
        }
    }
    let (_dir, mut s) = design(json!([
        {"command": "solid.box", "params": {"length": 60, "width": 40, "height": 6, "body_name": "Plate"}},
        {"command": "solid.cylinder", "params": {"center": [30, 20, 0], "diameter": 10, "height": 6, "operation": "cut", "targets": ["Plate"]}},
    ]));
    s.execute("model.units", &json!({"system": INCH})).unwrap();
    let mut texts = Vec::new();
    let runs = [
        ("geometry.bodies", json!({})),
        ("geometry.features", json!({})),
        ("geometry.check", json!({"size": 0.2})),
        ("geometry.defeature.propose", json!({"body": "Plate", "below": {"hole_diameter": 1}})),
        ("geometry.midsurface.propose", json!({"body": "Plate"})),
        ("geometry.datum", json!({"name": "Mid", "by": {"type": "offset", "plane": "yz", "offset": 0.5}})),
        ("mesh.plan", json!({"body": "Plate"})),
        ("mesh.tet.generate", json!({"body": "Plate", "size": 0.2})),
        ("mesh.quality", json!({})),
        ("mesh.check.duplicates", json!({})),
        ("mesh.node.merge", json!({})),
        ("mesh.size.set", json!({"name": "Fine", "size": 0.1, "sphere": {"center": [1, 1, 0], "radius": 0.2}})),
        ("mesh.size.list", json!({})),
        // Refused: their messages too.
        ("mesh.tet.generate", json!({"body": "Plate", "tolerance": 1e-9})),
        ("mesh.hex.generate", json!({"body": "Plate", "size": 1e-9})),
        ("mesh.hex.project", json!({"body": "Plate", "size": 1e-9})),
        ("mesh.hex.octree", json!({"body": "Plate", "size": 1e-9})),
        // The meshers' own refusals: a weld limit, an octree grid limit, a point.
        ("mesh.surface.check", json!({"body": "Plate", "weld_distance": 10})),
        ("mesh.tet.generate", json!({"body": "Plate", "weld_distance": 10})),
        ("mesh.hex.octree", json!({"body": "Plate", "size": 0.01, "max_depth": 1, "max_elements": 10})),
        ("mesh.planar", json!({"polygon": [[0, 0], [2, 0], [1, 1], [2, 2], [0, 2], [1, 1]], "size": 0.1})),
        // Last: the solid is out of the design from here.
        ("geometry.midsurface", json!({"name": "Thin", "body": "Plate", "max_thickness": 1e-6})),
        ("geometry.midsurface", json!({"name": "Sheet", "body": "Plate"})),
    ];
    for (command, params) in runs {
        match s.execute(command, &params) {
            Ok(r) => strings(&r, &mut texts),
            Err(e) => texts.push(e.to_string()),
        }
    }
    let millimetre = regex_free_word(&texts, "mm");
    assert!(millimetre.is_empty(), "named millimetres in an inch display: {millimetre:#?}");
    // The meshers' refusals name their numbers in inches.
    let said = |what: &str| texts.iter().any(|t| t.contains(what) && t.contains(" in"));
    for what in ["weld distance", "a size of", "coincide at ("] {
        assert!(said(what), "no `{what}` in inches: {texts:#?}");
    }
}

/// A mesher's refusal keeps its numbers as data: shown at the boundary in the display units,
/// whatever the frame it was made in (the volume gate, a point, a size).
#[test]
fn mesher_errors_are_shown_in_the_display_units() {
    use fieldcraft_mesh::message::{length, point, volume};
    let inch = fieldcraft_model::DisplaySystem::new(fieldcraft_model::units::Preset::InLbfS);
    let gate = fieldcraft_mesh::Error::failed(fieldcraft_mesh::message![
        "mesh validity gate: mesh volume ",
        volume(16387.064),
        " differs from the boundary's ",
        volume(32774.128)
    ]);
    let e = crate::EngineError::context("body `Block`", gate).shown(super::geometry(), &inch).to_string();
    assert_eq!(e, "body `Block`: meshing failed: mesh validity gate: mesh volume 1 in³ differs from the boundary's 2 in³");
    let near = fieldcraft_mesh::Error::invalid(fieldcraft_mesh::message!["size ", length(-25.4), " at ", point([25.4, 0.0, 50.8])]);
    assert_eq!(crate::EngineError::Mesh(near).shown(super::geometry(), &inch).to_string(), "invalid input: size -1 in at (1, 0, 2) in");
    // A command in SI shows its SI numbers in the display units too.
    let si = fieldcraft_mesh::Error::invalid(fieldcraft_mesh::message!["at ", point([0.0254, 0.0, 0.0])]);
    assert_eq!(crate::EngineError::Mesh(si).shown(super::si(), &inch).to_string(), "invalid input: at (1, 0, 0) in");
}

/// The texts that hold `word` (or `word²`, `word³`) as a word of its own.
fn regex_free_word(texts: &[String], word: &str) -> Vec<String> {
    texts
        .iter()
        .filter(|t| {
            t.match_indices(word).any(|(i, _)| {
                let before = t[..i].chars().next_back();
                let after = t[i + word.len()..].chars().next();
                !before.is_some_and(char::is_alphanumeric) && !after.is_some_and(|c| c.is_alphanumeric() || c == '-')
            })
        })
        .cloned()
        .collect()
}

/// No string literal of the geometry and mesh commands, the geometry crate or the replies the
/// UI draws for them names millimetres: their numbers go through the display system.
#[test]
fn geometry_and_mesh_sources_name_no_fixed_unit() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let cmd = "engine/src/cmd";
    let mut files: Vec<std::path::PathBuf> = [
        "geometry.rs",
        "datum.rs",
        "defeature.rs",
        "midsurface.rs",
        "stitch.rs",
        "virtual_faces.rs",
        "mesh.rs",
        "hex.rs",
        "octree.rs",
        "extrude.rs",
        "project.rs",
        "cells.rs",
        "plan.rs",
        "seeds.rs",
        "sizes.rs",
        "mirror.rs",
        "nodes.rs",
        "node_move.rs",
        "relax.rs",
        "symmetry.rs",
        "replace.rs",
        "plan/blocks.rs",
        "plan/decompose.rs",
        "plan/pillow.rs",
        "cells/transition.rs",
    ]
    .iter()
    .map(|f| root.join(cmd).join(f))
    .collect();
    files.extend(["ui-egui/src/reply.rs", "ui-egui/src/feature_graph.rs"].map(|f| root.join(f)));
    // The meshers, whose messages keep their numbers as data.
    let mut dirs = vec![root.join("mesh/src")];
    while let Some(d) = dirs.pop() {
        for e in std::fs::read_dir(&d).unwrap() {
            let p = e.unwrap().path();
            if p.is_dir() {
                dirs.push(p);
            } else if p.extension().is_some_and(|x| x == "rs") && !p.file_name().is_some_and(|n| n == "tests.rs") {
                files.push(p);
            }
        }
    }
    // The geometry crate, but for its 3MF unit table and the SolidCraft scripts of its samples.
    for e in std::fs::read_dir(root.join("geometry/src")).unwrap() {
        let p = e.unwrap().path();
        let name = p.file_name().unwrap().to_string_lossy().to_string();
        if p.extension().is_some_and(|x| x == "rs") && !["tagged_mesh.rs", "sample.rs"].contains(&name.as_str()) {
            files.push(p);
        }
    }
    let mut found = Vec::new();
    for f in &files {
        let text = std::fs::read_to_string(f).unwrap();
        // The code before its tests.
        let code = text.split("#[cfg(test)]").next().unwrap_or_default();
        for (n, line) in code.lines().enumerate() {
            if line.trim_start().starts_with("//") {
                continue;
            }
            // A unit written as a `Typed` amount's own ("mm", "mm^3") is the amount's unit, not text.
            let literals: Vec<String> =
                line.split('"').skip(1).step_by(2).filter(|l| !matches!(*l, "mm" | "mm^2" | "mm^3")).map(str::to_string).collect();
            for l in regex_free_word(&literals, "mm") {
                found.push(format!("{}:{}: {l}", f.display(), n + 1));
            }
        }
    }
    assert!(found.is_empty(), "literal millimetres in what geometry and mesh commands say: {found:#?}");
}

#[test]
fn iga_mesh_updates_the_static_method_in_display_units_only() {
    for system in [MM, INCH, SI] {
        let (_dir, mut s) = block(system);
        s.execute("model.step.create", &json!({"name":"Compression","procedure":{"type":"static"}})).unwrap();
        let size = inch_in(system);
        let reply = s.execute("mesh.iga", &json!({"step":"Compression","spacing":size,"resolve":"steps"})).unwrap();
        assert!((reply["spacing"].as_f64().unwrap() - size).abs() < 1e-12);
        let saved = json!(s.model.steps());
        let method = &saved[0]["method"];
        assert_eq!(method["type"], "iga");
        assert_eq!(method["resolve"], "steps");
        assert!((method["spacing"].as_f64().unwrap() - 0.0254).abs() < 1e-12);
        assert!(s.execute("mesh.iga", &json!({"step":"Compression","spacing":size*10.0})).is_err());
        assert_eq!(saved, json!(s.model.steps()));
        let checks = s.execute("model.check", &json!({})).unwrap();
        assert_eq!(checks["ready"], false);
        assert!(checks["diagnostics"].to_string().contains("section"));
    }
}

#[test]
fn iga_mesh_keeps_geometry_face_sets_and_active_conditions_across_solves() {
    let (_dir, mut s) = block(MM);
    let mut run = |cmd, p: Value| s.execute(cmd, &p).unwrap();
    run("model.set.create", json!({"name":"Part","geometry":[{"body":"Block"}]}));
    for (name, face) in [("Clamp", "F1:-x"), ("Tip", "F1:+x")] {
        run("model.set.create", json!({"name":name,"geometry":[{"body":"Block","face":face}]}));
    }
    run("model.material.create", json!({"name":"Alloy","elastic":{"type":"isotropic","young":70000,"poisson":0.3},"density":2.7e-9}));
    run("model.section.create", json!({"name":"Solid","set":"Part","material":"Alloy","kind":{"type":"solid"}}));
    run("model.boundary_condition.create", json!({"name":"Fixed","target":{"set":"Clamp"},"type":"fixed"}));
    run("model.load.create", json!({"name":"Push","type":"pressure","set":"Tip","magnitude":0.1}));
    run("model.load.create", json!({"name":"Weight","type":"gravity","acceleration":[0,0,-9810]}));
    run("model.step.create", json!({"name":"PushStep","procedure":{"type":"static"},"boundary_conditions":["Fixed"],"loads":["Push","Weight"]}));
    let mut spans = 0;
    for spacing in [40., 20.] {
        run("mesh.iga", json!({"step":"PushStep","spacing":spacing}));
        let check = run("model.check", json!({}));
        assert_eq!(check["ready"], true, "{check}");
        let result = run("solve.run", json!({}));
        let summary = &result["steps"][0]["summary"];
        assert_eq!(summary["method"], "iga");
        assert_eq!(summary["material"], "Alloy");
        let path = run("results.path", json!({"step":"PushStep","field":"von_mises","points":[[-1.,10.,10.],[103.,10.,10.]],"samples":53}));
        assert_eq!(path["evaluation"], "native_iga");
        assert!(path["values"][0].is_null() && path["values"][1].is_number() && path["values"][52].is_null());
        let count = summary["knot_spans"].as_u64().unwrap();
        assert!(count > spans);
        spans = count;
        let area = 50.8 * 25.4;
        for (d, expected) in [-0.1 * area, 0., -9810. * 2.7e-9 * area * 101.6].into_iter().enumerate() {
            assert!((summary["applied_total"][d].as_f64().unwrap() - expected).abs() < 1e-7);
            assert!((summary["reaction_total"][d].as_f64().unwrap() + expected).abs() < 1e-7);
        }
    }
    run("mesh.iga", json!({"step":"PushStep","spacing":20,"resolve":"steps"}));
    let check = run("model.check", json!({}));
    assert_eq!(check["ready"], false);
    assert!(check["diagnostics"].to_string().contains("Uniform"));
}

#[test]
fn iga_source_tracks_construction_not_the_same_boundary_or_an_import_timeline() {
    let (dir, mut native) = block(MM);
    let path = dir.path().join("exchange.step");
    let project = dir.path().join("embedded.fc");
    let create = json!({"name":"Static","procedure":{"type":"static"},"method":{"type":"iga"}});
    native.execute("model.step.create", &create).unwrap();
    native.execute("geometry.export.step", &json!({"path":path})).unwrap();
    let mut imported = Session::default();
    imported.execute("geometry.open", &json!({"path":path})).unwrap();
    assert!(imported.design.as_ref().unwrap().history_script().is_ok());
    assert!(imported.iga_source_issue().unwrap().contains("B-rep"));
    let before = imported.journal.len();
    let error = imported.execute("model.step.create", &create).unwrap_err();
    assert!(error.to_string().contains("B-rep"), "{error}");
    assert_eq!(before, imported.journal.len());
    assert!(imported.model.steps().is_empty());
    imported.execute("model.step.create", &json!({"name":"Static","procedure":{"type":"static"}})).unwrap();
    let change = |method: &str| json!({"name":"Static","method":{"type":method}});
    imported.execute("model.step.edit", &change("grid")).unwrap();
    let saved = json!(imported.model.steps());
    for (id, p) in [("model.step.edit", change("iga")), ("mesh.iga", json!({"step":"Static"})), ("solve.static.iga", json!({"step":"Static"}))] {
        let n = imported.journal.len();
        let err = imported.execute(id, &p).unwrap_err();
        assert!(err.to_string().contains("B-rep"), "{err}");
        assert_eq!(n, imported.journal.len());
        assert_eq!(saved, json!(imported.model.steps()));
    }
    imported.execute("model.step.edit", &change("mesh")).unwrap();
    imported.execute("file.save_as", &json!({"path":project,"geometry":"embed"})).unwrap();
    let mut reopened = Session::default();
    reopened.execute("file.open", &json!({"path":project})).unwrap();
    assert!(reopened.iga_source_issue().unwrap().contains("B-rep"));

    // Even an existing IGA step cannot run once the source has been replaced.
    native.design = reopened.design.clone();
    let check = native.execute("model.check", &json!({})).unwrap();
    assert_eq!(check["ready"], false);
    assert!(check["diagnostics"].to_string().contains("B-rep"));
    assert!(native.execute("solve.run", &json!({})).unwrap_err().to_string().contains("B-rep"));
    native.execute("model.step.edit", &change("mesh")).unwrap();
}

#[test]
fn native_hex_keeps_the_previous_mesh_on_refusal_and_requires_construction() {
    let (dir, mut native) = block(MM);
    let params = json!({"size":5.0});
    let reply = native.execute("mesh.hex.native", &params).unwrap();
    assert_eq!(reply["kind"], "hex20");
    assert!(reply["boundary_faces"].as_u64().unwrap() > 0);
    let before = native.execute("mesh.quality", &json!({})).unwrap();
    assert_eq!(before["valid"], reply["elements"]);
    assert!(native.execute("mesh.hex.native", &json!({"size": 0})).is_err());
    assert_eq!(native.execute("mesh.quality", &json!({})).unwrap(), before);
    let path = dir.path().join("exchange.step");
    native.execute("geometry.export.step", &json!({"path":path})).unwrap();
    let mut imported = Session::default();
    imported.execute("geometry.open", &json!({"path":path})).unwrap();
    assert!(imported.execute("mesh.hex.native", &params).unwrap_err().to_string().contains("B-rep"));
}

#[test]
fn native_hex_grade_follows_the_step_and_rejects_bad_depths() {
    for system in [MM, SI, INCH] {
        let (_dir, mut s) = block(system);
        let size = inch_in(system);
        s.execute("model.set.create", &json!({"name":"Clamp","geometry":[{"body":"Block","face":"F1:-x"}]})).unwrap();
        s.execute("model.boundary_condition.create", &json!({"name":"Fixed","target":{"set":"Clamp"},"type":"fixed"})).unwrap();
        s.execute("model.step.create", &json!({"name":"Fix","procedure":{"type":"static"},"boundary_conditions":["Fixed"]})).unwrap();
        let reply = s.execute("mesh.hex.native", &json!({"size":size,"step":"Fix","resolve":"clamps","levels":1})).unwrap();
        // 4 by 2 by 1. The four edges of the clamped end mark that
        // axial end and both ends of each transverse interval.
        assert_eq!(reply["elements"], 5 * 4 * 3);
        let before = s.model.nodes().clone();
        for p in [
            json!({"size":size,"resolve":"steps"}),
            json!({"size":size,"resolve":"edges","levels":4}),
            json!({"size":size,"resolve":"clamps","step":"missing"}),
        ] {
            assert!(s.execute("mesh.hex.native", &p).is_err());
            assert_eq!(s.model.nodes(), &before);
        }
    }
}

// The same model commands feed the desktop, stored Solve and one-off IGA.
// The block has unequal end areas, so duplicating the pull on both faces
// or applying one pressure to both faces cannot satisfy the force check.
fn native_load_step(s: &mut Session, body: &str, x: &str, y: &str) {
    let mut run = |cmd, p: Value| s.execute(cmd, &p).unwrap();
    run("model.set.create", json!({"name":"Part","geometry":[{"body":body}]}));
    for (name, face) in [("X", x), ("Y", y), ("End", "F1:+x"), ("Back", "F1:+y")] {
        run("model.set.create", json!({"name":name,"geometry":[{"body":body,"face":face}]}));
    }
    run("model.set.create", json!({"name":"Both","geometry":[{"body":body,"face":"F1:+x"},{"body":body,"face":"F1:+y"}]}));
    run("model.material.create", json!({"name":"Alloy","elastic":{"type":"isotropic","young":70000,"poisson":0.33},"density":2.7e-9}));
    run("model.section.create", json!({"name":"Solid","set":"Part","material":"Alloy","kind":{"type":"solid"}}));
    for name in ["X", "Y"] {
        run("model.boundary_condition.create", json!({"name":format!("Hold{name}"),"target":{"set":name},"type":"fixed"}));
    }
    run("model.load.create", json!({"name":"PX","type":"pressure","set":"End","magnitude":1.0}));
    run("model.load.create", json!({"name":"PY","type":"pressure","set":"Back","magnitude":0.25}));
    run("model.load.create", json!({"name":"Pull","type":"force","target":{"set":"Both"},"vector":[13,17,29],"distribution":"total"}));
    run("model.load.create", json!({"name":"Weight","type":"gravity","acceleration":[0,0,-9810]}));
    run(
        "model.step.create",
        json!({"name":"Combined","procedure":{"type":"static"},"boundary_conditions":["HoldX","HoldY"],"loads":["PX","PY","Pull","Weight"]}),
    );
    run("mesh.iga", json!({"step":"Combined","spacing":30,"resolve":"native_uniform"}));
}

fn check_native_balance(s: &mut Session, volume: f64, expected: [f64; 3]) {
    let check = s.execute("model.check", &json!({})).unwrap();
    assert_eq!(check["ready"], true, "{check}");
    let result = s.execute("solve.run", &json!({})).unwrap();
    let r = &result["steps"][0]["summary"];
    assert_eq!(r["volume_solver"], "parents");
    assert!((r["volume"].as_f64().unwrap() - volume).abs() < 1e-5, "{r}");
    assert!(r["strain_energy"].as_f64().unwrap() > 0.);
    let by_set = s.execute("results.reactions", &json!({"step":"Combined","sets":["X","Y"]})).unwrap();
    assert_eq!(r["reactions"].as_array().unwrap().len(), 2);
    assert_eq!(by_set["total"]["faces"], 2);
    let mut sum = [0.; 3];
    for set in by_set["sets"].as_array().unwrap() {
        assert_eq!(set["faces"], 1);
        let force: [f64; 3] = serde_json::from_value(set["force"].clone()).unwrap();
        assert!(force.iter().any(|f| f.abs() > 1e-6));
        for (total, f) in sum.iter_mut().zip(force) {
            *total += f;
        }
    }
    for (i, f) in expected.into_iter().enumerate() {
        assert!((r["applied_total"][i].as_f64().unwrap() - f).abs() < 1e-6, "{r}");
        assert!((r["reaction_total"][i].as_f64().unwrap() + f).abs() < 1e-6, "{r}");
        assert!((sum[i] + f).abs() < 1e-6, "{by_set}");
    }
}

#[test]
fn iga_native_spacing_obeys_the_saved_choice() {
    let (_dir, mut s) = block(MM);
    native_load_step(&mut s, "Block", "F1:-x", "F1:-y");
    s.execute("mesh.iga", &json!({"step":"Combined","resolve":"native_uniform","spacing":1})).unwrap();
    let before = json!(s.model.steps());
    let n = s.journal.len();
    let err = s.execute("solve.run", &json!({})).unwrap_err();
    assert!(err.to_string().contains("stiffness blocks"), "{err}");
    assert_eq!(json!(s.model.steps()), before);
    assert_eq!(s.journal.len(), n);
    s.execute("mesh.iga", &json!({"step":"Combined","resolve":"native_uniform"})).unwrap();
    let automatic = json!(s.model.steps());
    let result = s.execute("solve.run", &json!({})).unwrap();
    let summary = &result["steps"][0]["summary"];
    assert_eq!(summary["automatic_spacing"], true);
    let expected = (101.6_f64.powi(2) + 50.8_f64.powi(2) + 25.4_f64.powi(2)).sqrt() / 24.;
    assert!((summary["spacing"].as_f64().unwrap() - expected).abs() < 1e-8, "{summary}");
    assert_eq!(json!(s.model.steps()), automatic);
    let links = s.execute("results.iga.faces", &json!({"step":"Combined"})).unwrap();
    assert!((links["spacing"].as_f64().unwrap() - expected).abs() < 1e-8);
    for f in links["faces"].as_array().unwrap() {
        assert_eq!(f["trace_degree_range"], json!([3, 3]));
    }
}

#[test]
fn iga_native_load_sets_and_activation() {
    let (_dir, mut s) = block(MM);
    native_load_step(&mut s, "Block", "F1:-x", "F1:-y");
    let volume = 101.6 * 50.8 * 25.4;
    let weight = -9810. * 2.7e-9 * volume;
    check_native_balance(&mut s, volume, [13. - 50.8 * 25.4, 17. - 0.25 * 101.6 * 25.4, 29. + weight]);
    s.execute("model.load.create", &json!({"name":"Shear","type":"traction","set":"End","vector":[0,0.5,0]})).unwrap();
    s.execute("model.step.edit", &json!({"name":"Combined","loads":["Shear","PX"]})).unwrap();
    check_native_balance(&mut s, volume, [-50.8 * 25.4, 0.5 * 50.8 * 25.4, 0.]);
    s.execute("model.step.edit", &json!({"name":"Combined","loads":["Weight"]})).unwrap();
    let direct = s.execute("solve.static.iga", &json!({"step":"Combined","spacing":40,"resolve":"native_uniform"})).unwrap();
    assert_eq!(direct["volume_solver"], "parents");
    assert_eq!(direct["automatic_spacing"], false);
    assert!((direct["spacing"].as_f64().unwrap() - 40.).abs() < 1e-8);
    let links = s.execute("results.iga.faces", &json!({"step":"Combined"})).unwrap();
    assert!((links["spacing"].as_f64().unwrap() - 40.).abs() < 1e-8);
    assert!((direct["applied_total"][2].as_f64().unwrap() - weight).abs() < 1e-8);
}

#[test]
fn iga_native_surface_load_edges_persist_and_balance() {
    let (dir, mut s) = block(MM);
    native_load_step(&mut s, "Block", "F1:-x", "F1:-y");
    let coarse = s.execute("solve.run", &json!({})).unwrap();
    let earlier = &coarse["steps"][0]["summary"];
    s.execute("mesh.iga", &json!({"step":"Combined","spacing":30,"resolve":"native_loads"})).unwrap();
    let path = dir.path().join("loaded.fc");
    s.execute("file.save_as", &json!({"path":path,"geometry":"embed"})).unwrap();

    let mut study = Session::default();
    study.execute("file.open", &json!({"path":path})).unwrap();
    let check = study.execute("model.check", &json!({})).unwrap();
    assert_eq!(check["ready"], true, "{check}");
    let result = study.execute("solve.run", &json!({})).unwrap();
    let r = &result["steps"][0]["summary"];
    assert_eq!(r["resolve"], "native_loads");
    assert_eq!(r["volume_solver"], "parents");
    assert!(r["knot_spans"].as_u64().unwrap() > earlier["knot_spans"].as_u64().unwrap());
    assert!(r["strain_energy"].as_f64().unwrap() > earlier["strain_energy"].as_f64().unwrap());
    let weight = -9810. * 2.7e-9 * 101.6 * 50.8 * 25.4;
    for (i, force) in [13. - 50.8 * 25.4, 17. - 0.25 * 101.6 * 25.4, 29. + weight].into_iter().enumerate() {
        assert!((r["applied_total"][i].as_f64().unwrap() - force).abs() < 1e-6);
        assert!((r["reaction_total"][i].as_f64().unwrap() + force).abs() < 1e-6);
    }

    study.execute("model.step.edit", &json!({"name":"Combined","loads":["Weight"]})).unwrap();
    let before = json!(study.model.steps());
    let n = study.journal.len();
    let check = study.execute("model.check", &json!({})).unwrap();
    assert_eq!(check["ready"], false, "{check}");
    let error = study.execute("solve.run", &json!({})).unwrap_err();
    assert!(error.to_string().contains("gravity alone"), "{error}");
    assert_eq!(before, json!(study.model.steps()));
    assert_eq!(n, study.journal.len());
}

#[test]
fn iga_native_load_set_refusals() {
    let (_dir, mut s) = block(MM);
    native_load_step(&mut s, "Block", "F1:-x", "F1:-y");
    s.execute("model.boundary_condition.create", &json!({"name":"Roller","target":{"set":"Y"},"type":"frictionless"})).unwrap();
    s.execute("model.load.create", &json!({"name":"Overlap","type":"pressure","set":"X","magnitude":1})).unwrap();
    s.execute("model.load.create", &json!({"name":"Nodal","type":"force","target":{"set":"End"},"vector":[1,2,3],"distribution":"per_node"}))
        .unwrap();
    s.execute("model.step.edit", &json!({"name":"Combined","loads":["Pull"],"boundary_conditions":["HoldX","Roller"]})).unwrap();
    s.execute("solve.run", &json!({})).unwrap();
    for (bc, load, reason) in [("HoldY", "Overlap", "fully prescribed"), ("HoldY", "Nodal", "every node")] {
        s.execute("model.step.edit", &json!({"name":"Combined","loads":[load],"boundary_conditions":["HoldX",bc]})).unwrap();
        let check = s.execute("model.check", &json!({})).unwrap();
        assert_eq!(check["ready"], false, "{check}");
        let before = json!(s.model.steps());
        let n = s.journal.len();
        let err = s.execute("solve.run", &json!({})).unwrap_err();
        assert!(err.to_string().contains(reason), "{err}");
        assert_eq!(before, json!(s.model.steps()));
        assert_eq!(n, s.journal.len());
    }
}

#[test]
fn iga_native_load_sets_reopen_four_floor_rounds() {
    let (dir, mut s) = design(json!([
        {"command":"timeline.add","params":{"feature":{"type":"box","corner":[0,0,0],"length":"80","width":"50","height":"10","operation":"new_body","id":1,"name":"F1","body_names":["Body1"]}}},
        {"command":"timeline.add","params":{"feature":{"type":"box","corner":[20,15,4],"length":"40","width":"20","height":"6","operation":"cut","id":2,"name":"F2","body_names":["Body1"]}}},
        {"command":"solid.fillet","params":{"body":"Body1","edges":[[20,25,4],[60,25,4],[40,15,4],[40,35,4]],"radius":"2 mm","tangent_chain":true}}
    ]));
    native_load_step(&mut s, "Body1", "F2:-x", "F2:-y");
    let path = dir.path().join("pocket.fc");
    s.execute("file.save_as", &json!({"path":path,"geometry":"embed"})).unwrap();
    let mut reopened = Session::default();
    reopened.execute("file.open", &json!({"path":path})).unwrap();
    // In the bottom two mm the pocket section is (40-2d)(20-2d),
    // where d = R - sqrt(R²-h²) at depth h below the tangency.
    let pi = std::f64::consts::PI;
    let volume = 80. * 50. * 10. - 40. * 20. * 6. + 120. * 4. * (1. - pi / 4.) - 4. * 8. * (5. / 3. - pi / 2.);
    check_native_balance(&mut reopened, volume, [13. - 500., 17. - 200., 29. - 9810. * 2.7e-9 * volume]);
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_cross_drill_with_world_loads() {
    let (_dir, mut s) = design(json!([
        {"command":"timeline.add","params":{"feature":{"type":"box","corner":[0,0,0],"length":"80.0","width":"50.0","height":"10.0","operation":"new_body","id":1,"suppressed":false,"name":"F1","body_names":["Body1"]}}},
        {"command":"timeline.add","params":{"feature":{"type":"cylinder","base":[0,25,5],"axis":[1,0,0],"radius":"2.0","height":"80.0","operation":"cut","id":2,"suppressed":false,"name":"F2","body_names":["Body1"]}}}
    ]));
    native_load_step(&mut s, "Body1", "F2:side", "F1:-y");
    // No special grading is needed to select the world-space analysis.
    s.execute("mesh.iga", &json!({"step":"Combined","spacing":30})).unwrap();
    let end = 50. * 10. - std::f64::consts::PI * 2_f64.powi(2);
    let volume = 80. * end;
    check_native_balance(&mut s, volume, [13. - end, 17. - 0.25 * 800., 29. - 9810. * 2.7e-9 * volume]);
}

#[test]
fn iga_native_face_map_tracks_analysis_and_rejects_stale_or_foreign_slots() {
    let (_dir, mut s) = block(MM);
    native_load_step(&mut s, "Block", "F1:-x", "F1:-y");
    let step = json!({"step":"Combined"});
    assert!(s.execute("results.iga.faces", &step).is_err());
    let solve = s.execute("solve.run", &json!({})).unwrap();
    let initial = s.result("Combined").unwrap().grid().unwrap().native.clone().unwrap();
    // Copies of a live field share an identity. A new solve must get its own,
    // even when a face name survives the change of knot spacing.
    assert_eq!(s.result("Combined").unwrap().grid().unwrap().native.as_ref(), Some(&initial));
    let map = s.execute("results.iga.faces", &step).unwrap();
    assert_eq!(map["faces"], solve["steps"][0]["summary"]["face_map"]);
    let faces = map["faces"].as_array().unwrap();
    assert_eq!(faces.len(), 4);
    let load = faces.iter().find(|f| f["face"] == "F1:+x").unwrap();
    assert!((load["area"].as_f64().unwrap() - 50.8 * 25.4).abs() < 1e-6);
    let selected = |face: &str, region: &Value| json!({"step":"Combined","face":face,"region":region});
    let id = &load["regions"][0];
    let detail = s.execute("results.iga.faces", &selected("F1:+x", id)).unwrap();
    let trace = &detail["trace"];
    let terms = trace["controls"].as_array().unwrap();
    let area: f64 = terms.iter().map(|t| t["area"].as_f64().unwrap()).sum();
    assert!((area - 50.8 * 25.4).abs() < 1e-6);
    assert_eq!(trace["spans"].as_array().unwrap().len(), 2);
    assert_eq!(terms.len(), 20);
    assert!(terms.iter().any(|c| c["row"][0][0].as_u64().unwrap() < 2));
    assert!(terms.iter().any(|c| c["row"][0][0].as_u64().unwrap() >= 2));
    assert!(s.execute("results.iga.faces", &selected("F1:-x", id)).is_err());
    assert!(s.execute("results.iga.faces", &json!({"face":"absent"})).is_err());
    let fixed = faces.iter().find(|f| f["face"] == "F1:-y").unwrap();
    assert_eq!(fixed["free_vectors"], 0);
    let clamp = s.execute("results.iga.faces", &selected("F1:-y", &fixed["regions"][0])).unwrap();
    assert!(clamp["trace"]["controls"][0]["area"].is_null());
    let mut invalid = selected("F1:+x", id);
    invalid["offset"] = json!(999);
    assert!(s.execute("results.iga.faces", &invalid).is_err());
    s.execute("mesh.iga", &json!({"step":"Combined","spacing":18,"resolve":"native_uniform"})).unwrap();
    assert!(s.execute("results.iga.faces", &step).is_err());
    s.execute("solve.run", &json!({})).unwrap();
    assert_ne!(s.result("Combined").unwrap().grid().unwrap().native.as_ref(), Some(&initial));
    let updated = s.execute("results.iga.faces", &json!({"step":"Combined","face":"F1:+x"})).unwrap();
    assert_eq!(updated["faces"][0]["spans"], 6);
    assert_eq!(updated["faces"][0]["controls"], 30);
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_component_planes_in_world_frame() {
    let source: Value = serde_json::from_str(include_str!("../../tests/data/axis-support.json")).unwrap();
    let (_dir, mut s) = design(source["script"]["commands"].clone());
    native_load_step(&mut s, "Body1", "F1:-x", "F1:-y");
    s.execute("model.set.create", &json!({"name":"Bottom","geometry":[{"body":"Body1","face":"F1:-z"}]})).unwrap();
    for bc in [
        json!({"name":"Normal","type":"symmetry","target":{"set":"Y"},"plane":"y"}),
        json!({"name":"Roll","type":"frictionless","target":{"set":"X"}}),
        json!({"name":"Z","type":"displacement","target":{"set":"Bottom"},"values":[null,null,0,null,null,null]}),
        json!({"name":"Drive","type":"displacement","target":{"set":"Back"},"values":[null,0.04,null,null,null,null]}),
    ] {
        s.execute("model.boundary_condition.create", &bc).unwrap();
    }
    let area = 60. * 30. - std::f64::consts::PI * 36.;
    for driven in [false, true] {
        let mut bcs = vec!["Normal", "Roll", "Z"];
        if driven {
            bcs.push("Drive");
        }
        let loads = if driven { vec![] } else { vec!["PY"] };
        s.execute("model.step.edit", &json!({"name":"Combined","loads":loads,"boundary_conditions":bcs})).unwrap();
        let reply = s.execute("solve.run", &json!({})).unwrap();
        let r = &reply["steps"][0]["summary"];
        let strain = if driven { 0.001 } else { -0.25 / 70000. };
        let energy = 0.5 * area * 40. * 70000. * strain * strain;
        assert!((r["strain_energy"].as_f64().unwrap() / energy - 1.).abs() < 1e-7, "{r}");
        let face = s.execute("results.iga.faces", &json!({"step":"Combined","face":"F1:-y"})).unwrap();
        let id = &face["faces"][0]["regions"][0];
        let detail = s.execute("results.iga.faces", &json!({"step":"Combined","face":"F1:-y","region":id})).unwrap();
        for c in detail["trace"]["controls"].as_array().unwrap() {
            assert_eq!(c["component_rows"].as_array().unwrap().len(), 3);
            assert!(c["displacement_coefficient"][1].as_f64().unwrap().abs() < 1e-10);
        }
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_named_stock_and_pocket_finishes() {
    let pi = std::f64::consts::PI;
    let a = 1. - pi / 4.;
    let pocket = 40000. - 6. * (800. - 64. * a);
    // Integrate the area lost from the rounded pocket over the unit
    // floor radius, with inset d and area change perimeter*d - pi*d².
    let floor = (88. + 8. * pi) * a - pi * (5. / 3. - pi / 2.);
    for (source, expected, route) in [
        (include_str!("../../tests/data/arete_haute_R1.json"), 40000. - 80. * a, "compact"),
        (include_str!("../../tests/data/usinage_coins_R4_seuls.json"), pocket, "compact"),
        (include_str!("../../tests/data/usinage_coins_R4_fond_R1.json"), pocket + floor, "compact"),
        // Integrate the flared bore at radius 8 + z on its last millimetre.
        (include_str!("../../tests/data/g_trou_chanfrein_1.json"), 40000. - pi * (640. + 8. + 1. / 3.), "edge_layers"),
    ] {
        let input: Value = serde_json::from_str(source).unwrap();
        let (_dir, mut s) = design(input["script"]["commands"].clone());
        native_load_step(&mut s, "Body1", "F1:-x", "F1:-y");
        s.execute("model.step.edit", &json!({"name":"Combined","loads":["PY"],"boundary_conditions":["HoldX"]})).unwrap();
        let reply = s.execute("solve.run", &json!({})).unwrap();
        let r = &reply["steps"][0]["summary"];
        {
            assert_eq!(r["construction"], route, "{r}");
            eprintln!("{route} volume={} unknowns={} energy={} reaction={}", r["volume"], r["unknowns"], r["strain_energy"], r["reaction_total"]);
        }
        assert!((r["volume"].as_f64().unwrap() - expected).abs() < 1e-4, "{r}");
        assert_eq!(r["volume_solver"], "parents");
        assert!((r["reaction_total"][1].as_f64().unwrap() - 200.).abs() < 1e-5, "{r}");
        assert!(r["strain_energy"].as_f64().unwrap() > 0.);
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_separated_tool_frames() {
    let pi = std::f64::consts::PI;
    for (file, volume, load) in [
        (include_str!("../../tests/data/h_deux_dir_separes.json"), 60. * 40. * 30. - pi * 25. * 70., 1200.),
        (include_str!("../../tests/data/h_equerre_2dir.json"), (60. + 32.) * 40. * 8. - pi * (25. + 36.) * 8., 320.),
    ] {
        let input: Value = serde_json::from_str(file).unwrap();
        let (_dir, mut s) = design(input["script"]["commands"].clone());
        native_load_step(&mut s, "Body1", "F1:-z", "F1:-y");
        // No special grading is needed to select the world-space analysis.
        s.execute("mesh.iga", &json!({"step":"Combined","spacing":30})).unwrap();
        s.execute("model.step.edit", &json!({"name":"Combined","loads":["PX"],"boundary_conditions":["HoldX"]})).unwrap();
        let reply = s.execute("solve.run", &json!({}));
        let reply = reply.unwrap();
        let r = &reply["steps"][0]["summary"];
        assert_eq!(r["volume_solver"], "parents");
        assert!((r["reaction_total"][0].as_f64().unwrap() - load).abs() < 1e-5, "{r}");
        assert!((r["volume"].as_f64().unwrap() - volume).abs() < 1e-4, "{r}");
        assert!(r["strain_energy"].as_f64().unwrap() > 0.);
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_stepped_bore_loads() {
    let source: Value = serde_json::from_str(include_str!("../../tests/data/v_lamage.json")).unwrap();
    let (_dir, mut s) = design(source["script"]["commands"].clone());
    native_load_step(&mut s, "Body1", "F1:-x", "F1:-y");
    for (name, face, magnitude) in [("Bore", "F2:side", 1.), ("Seat", "F3:side", 2.)] {
        s.execute("model.set.create", &json!({"name":name,"geometry":[{"body":"Body1","face":face}]})).unwrap();
        s.execute("model.load.create", &json!({"name":name,"type":"pressure","set":name,"magnitude":magnitude})).unwrap();
    }
    s.execute("model.step.edit", &json!({"name":"Combined","loads":["Bore","Seat"],"boundary_conditions":["HoldY"]})).unwrap();
    s.execute("mesh.iga", &json!({"step":"Combined","spacing":8,"resolve":"native_edges"})).unwrap();
    let reply = s.execute("solve.run", &json!({})).unwrap();
    let r = &reply["steps"][0]["summary"];
    assert_eq!(r["volume_solver"], "parents");
    let energy = r["strain_energy"].as_f64().unwrap();
    // Public engineering regression at fixed size, not a continuum limit.
    assert!((energy - 0.2059).abs() < 0.0005, "{r}");
    eprintln!("Native shoulder energy {energy}, unknowns {}", r["unknowns"]);
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_connected_cap_finishes() {
    // At height s in the unit round the wall offset is
    // 1 - sqrt(1 - (1 - s)^2). Integrate its first and second powers.
    let pi = std::f64::consts::PI;
    let a = 1. - pi / 4.;
    let square = 5. / 3. - pi / 2.;
    for (source, volume) in [
        (include_str!("../../tests/data/bossage_R1.json"), 40000. + 512. * pi + pi * (16. * a + square)),
        (include_str!("../../tests/data/deux_poches_2_profondeurs_R1.json"), 36000. + 20. * a),
        (include_str!("../../tests/data/poche_L_R1.json"), 34264. + 160. * a - 4. * square),
    ] {
        let input: Value = serde_json::from_str(source).unwrap();
        let (_dir, mut s) = design(input["script"]["commands"].clone());
        native_load_step(&mut s, "Body1", "F1:-x", "F1:-y");
        s.execute("model.step.edit", &json!({"name":"Combined","loads":["PY"],"boundary_conditions":["HoldX"]})).unwrap();
        let reply = s.execute("solve.run", &json!({})).unwrap();
        let r = &reply["steps"][0]["summary"];
        assert_eq!(r["volume_solver"], "parents");
        assert!((r["reaction_total"][1].as_f64().unwrap() - 200.).abs() < 1e-5, "{r}");
        assert!((r["volume"].as_f64().unwrap() - volume).abs() < 1e-4, "{r}");
        assert!(r["strain_energy"].as_f64().unwrap() > 0.);
    }
}

// Slice the overlap of two perpendicular cylinders normal to both axes.
// x = r sin(t) removes the endpoint square-root singularity.
fn bore_overlap(r: f64, other: f64) -> f64 {
    let n = 512;
    let h = std::f64::consts::FRAC_PI_2 / n as f64;
    let at = |t: f64| 8. * (r * t.cos()).powi(2) * (other.powi(2) - (r * t.sin()).powi(2)).max(0.).sqrt();
    (0..=n)
        .map(|k| {
            let w = if k == 0 || k == n {
                1.
            } else if k % 2 == 0 {
                2.
            } else {
                4.
            };
            w * at(h * k as f64)
        })
        .sum::<f64>()
        * h
        / 3.
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_crossing_through_walls() {
    let input: Value = serde_json::from_str(include_str!("../../tests/data/h_croises.json")).unwrap();
    for (r, route) in [(6_f64, "synchronized_sweeps"), (5., "exact_crossed_bores")] {
        let mut commands = input["script"]["commands"].clone();
        commands[1]["params"]["feature"]["radius"] = json!(r.to_string());
        let (_dir, mut s) = design(commands);
        native_load_step(&mut s, "Body1", "F1:-z", "F1:-y");
        // No special grading is needed to select the world-space analysis.
        s.execute("mesh.iga", &json!({"step":"Combined","spacing":30})).unwrap();
        s.execute("model.step.edit", &json!({"name":"Combined","loads":["PX"],"boundary_conditions":["HoldX"]})).unwrap();
        let reply = s.execute("solve.run", &json!({})).unwrap();
        let summary = &reply["steps"][0]["summary"];
        let volume = 60. * 40. * 30. - std::f64::consts::PI * (r * r * 40. + 25. * 30.) + bore_overlap(5., r);
        assert_eq!(summary["construction"], route);
        assert_eq!(summary["volume_solver"], "parents");
        let delta = summary["volume"].as_f64().unwrap() - volume;
        eprintln!("{route} volume difference {delta} energy {} unknowns {}", summary["strain_energy"], summary["unknowns"]);
        assert!(delta.abs() < if r == 5. { 1e-4 } else { 0.02 });
        assert!((summary["reaction_total"][0].as_f64().unwrap() - 1200.).abs() < 1e-5);
        assert!(summary["strain_energy"].as_f64().unwrap() > 0.);
        assert_eq!(summary["profile_bound_mm"].is_string(), r != 5.);
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_crossing_wall_support() {
    let input: Value = serde_json::from_str(include_str!("../../tests/data/h_croises.json")).unwrap();
    for depth in [40., 33.] {
        let mut commands = input["script"]["commands"].clone();
        commands[1]["params"]["feature"]["height"] = json!(depth.to_string());
        let (_dir, mut s) = design(commands);
        native_load_step(&mut s, "Body1", "F2:side", "F1:-y");
        s.execute("model.step.edit", &json!({"name":"Combined","loads":["PX"],"boundary_conditions":["HoldX"]})).unwrap();
        let reply = s.execute("solve.run", &json!({})).unwrap();
        let summary = &reply["steps"][0]["summary"];
        assert_eq!(summary["construction"], "synchronized_sweeps");
        let faces = summary["face_map"].as_array().unwrap();
        let wall = faces.iter().find(|f| f["face"] == "F2:side").unwrap();
        // Independently integrate the two missing windows on the larger wall.
        // Substitute R sin(theta) = r sin(t) to remove the endpoint singularity.
        let dt = std::f64::consts::FRAC_PI_2 / 1024.;
        let removed: f64 = (0..1024)
            .map(|k| {
                let t = dt * (k as f64 + 0.5);
                8. * 6. * (5. * t.cos()).powi(2) * dt / (36. - (5. * t.sin()).powi(2)).sqrt()
            })
            .sum();
        let expected = std::f64::consts::TAU * 6. * depth - removed;
        let area = wall["area"].as_f64().unwrap();
        eprintln!("bore wall area {area} expected {expected} energy {}", summary["strain_energy"]);
        assert!((area - expected).abs() < 0.02);
        assert!((summary["reaction_total"][0].as_f64().unwrap() - 1200.).abs() < 1e-5);
        assert!(wall["regions"].as_array().unwrap().len() > 1);
        let params = json!({"step":"Combined","face":"F2:side","region":wall["regions"][0]});
        let trace = s.execute("results.iga.faces", &params).unwrap();
        assert!(!trace["trace"]["controls"].as_array().unwrap().is_empty());
    }
}

#[test]
#[ignore = "heavy: exercise the native solve and both cut bottoms"]
fn iga_native_crossing_blind_floors() {
    let source: Value = serde_json::from_str(include_str!("../../tests/data/h_croises.json")).unwrap();
    let mut commands = source["script"]["commands"].clone();
    commands[1]["params"]["feature"]["height"] = json!("20");
    commands[2]["params"]["feature"]["height"] = json!("15");
    let (_dir, mut s) = design(commands);
    native_load_step(&mut s, "Body1", "F1:-x", "F1:-y");
    for (alias, face) in [("BottomA", "F2:top"), ("BottomB", "F3:top")] {
        s.execute("model.set.create", &json!({"name":alias,"geometry":[{"body":"Body1","face":face}]})).unwrap();
        s.execute("model.load.create", &json!({"name":alias,"type":"pressure","set":alias,"magnitude":1.})).unwrap();
    }
    s.execute("model.step.edit", &json!({"name":"Combined","loads":["BottomA","BottomB"],"boundary_conditions":["HoldX"]})).unwrap();
    let reply = s.execute("solve.run", &json!({})).unwrap();
    let summary = &reply["steps"][0]["summary"];
    let pi = std::f64::consts::PI;
    let v = 72000. - pi * (36. * 20. + 25. * 15.) + bore_overlap(5., 6.) / 4.;
    let angle = (5.0_f64 / 6.).asin();
    let areas = [36. * (pi - angle) - 5. * 11.0_f64.sqrt(), 25. * pi / 2.];
    eprintln!(
        "dual volume {} expected {v}, reaction {} expected {areas:?}, energy {} unknowns {}",
        summary["volume"], summary["reaction_total"], summary["strain_energy"], summary["unknowns"]
    );
    assert!((summary["volume"].as_f64().unwrap() - v).abs() < 0.02);
    assert!(summary["strain_energy"].as_f64().unwrap() > 0.);
    for (i, face) in ["F2:top", "F3:top"].into_iter().enumerate() {
        let entry = summary["face_map"].as_array().unwrap().iter().find(|f| f["face"] == face).unwrap();
        assert!((entry["area"].as_f64().unwrap() - areas[i]).abs() < 0.02);
        assert!((summary["reaction_total"][i + 1].as_f64().unwrap() + areas[i]).abs() < 0.02);
        let trace = s.execute("results.iga.faces", &json!({"step":"Combined","face":face,"region":entry["regions"][0]})).unwrap();
        assert!(!trace["trace"]["controls"].as_array().unwrap().is_empty());
    }
}

#[test]
#[ignore = "heavy: exercise a tilted cylindrical face through the native solve"]
fn iga_native_oblique_drill() {
    let source: Value = serde_json::from_str(include_str!("../../tests/data/h_croises.json")).unwrap();
    let mut commands = source["script"]["commands"].as_array().unwrap()[..2].to_vec();
    let f = &mut commands[1]["params"]["feature"];
    f["axis"] = json!([1., 1., 5.]);
    f["base"] = json!([24., 16., -10.]);
    f["height"] = json!("60");
    let (_dir, mut s) = design(json!(commands));
    native_load_step(&mut s, "Body1", "F2:side", "F1:-y");
    // No special grading is needed to select the world-space analysis.
    s.execute("mesh.iga", &json!({"step":"Combined","spacing":30})).unwrap();
    s.execute("model.step.edit", &json!({"name":"Combined","loads":["PX"],"boundary_conditions":["HoldX"]})).unwrap();
    let reply = s.execute("solve.run", &json!({})).unwrap();
    let r = &reply["steps"][0]["summary"];
    assert_eq!(r["construction"], "oblique_drill");
    let length = 30. * 27.0_f64.sqrt() / 5.;
    let wall = r["face_map"].as_array().unwrap().iter().find(|f| f["face"] == "F2:side").unwrap();
    eprintln!("oblique volume {} area {} energy {} reaction {}", r["volume"], wall["area"], r["strain_energy"], r["reaction_total"]);
    assert!((r["volume"].as_f64().unwrap() - (72000. - std::f64::consts::PI * 36. * length)).abs() < 0.02);
    assert!((wall["area"].as_f64().unwrap() - std::f64::consts::TAU * 6. * length).abs() < 0.02);
    assert!((r["reaction_total"][0].as_f64().unwrap() - 1200.).abs() < 1e-5);
    assert!(r["strain_energy"].as_f64().unwrap() > 0.);
    let trace = s.execute("results.iga.faces", &json!({"step":"Combined","face":"F2:side","region":wall["regions"][0]})).unwrap();
    assert!(!trace["trace"]["controls"].as_array().unwrap().is_empty());
}

#[test]
#[ignore = "heavy: exercise the native solve on two tilted intersecting cylinders"]
fn iga_native_oblique_pair() {
    let source: Value = serde_json::from_str(include_str!("../../tests/data/h_croises.json")).unwrap();
    let mut commands = source["script"]["commands"].clone();
    for (i, p, d) in [(1, [27, -10, 9], [1, 10, 2]), (2, [33, 20, -15], [-1, 0, 10])] {
        let f = &mut commands[i]["params"]["feature"];
        f["axis"] = json!(d);
        f["base"] = json!(p);
        f["height"] = json!("65");
    }
    let (_dir, mut s) = design(commands);
    native_load_step(&mut s, "Body1", "F2:side", "F1:-y");
    s.execute("model.step.edit", &json!({"name":"Combined","loads":["PX"],"boundary_conditions":["HoldX"]})).unwrap();
    let result = s.execute("solve.run", &json!({})).unwrap();
    let r = &result["steps"][0]["summary"];
    // The overlap is stretched by the reciprocal sine of the included angle.
    let sin = (1. - 19_f64.powi(2) / (105. * 101.)).sqrt();
    let volume = 72000. - std::f64::consts::PI * (36. * 4. * 105_f64.sqrt() + 25. * 3. * 101_f64.sqrt()) + bore_overlap(5., 6.) / sin;
    eprintln!("oblique pair volume {} expected {volume}, energy {} reaction {}", r["volume"], r["strain_energy"], r["reaction_total"]);
    assert_eq!(r["construction"], "oblique_pair");
    assert!((r["volume"].as_f64().unwrap() - volume).abs() < 0.02);
    assert!((r["reaction_total"][0].as_f64().unwrap() - 1200.).abs() < 1e-5);
    assert!(r["strain_energy"].as_f64().unwrap() > 0.);
    let wall = r["face_map"].as_array().unwrap().iter().find(|f| f["face"] == "F2:side").unwrap();
    let trace = s.execute("results.iga.faces", &json!({"step":"Combined","face":"F2:side","region":wall["regions"][0]})).unwrap();
    assert!(!trace["trace"]["controls"].as_array().unwrap().is_empty());
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_runouts_and_meeting_bands() {
    // Movement of the transverse stations must not change the trimmed
    // faces or the signed material removed at a common vertex.
    let a = 1. - std::f64::consts::PI / 4.;
    for (source, volume, area, max_order) in [
        (include_str!("../../tests/data/y_trois_chanfreins_un_coin.json"), 40000. - 2. * (80. + 50. + 10.) + 6., 500. - 2., 8),
        (include_str!("../../tests/data/y_marche_aretes_verticales_R3.json"), 36000. - 2. * 90. * a, 400., 12),
        (include_str!("../../tests/data/g_nervure_pied_R1.json"), 60. * 40. * 8. + 8. * 40. * 32. + 20. * 6. * 16. + 40. * a, 320., 12),
    ] {
        let input: Value = serde_json::from_str(source).unwrap();
        let (_dir, mut s) = design(input["script"]["commands"].clone());
        native_load_step(&mut s, "Body1", "F1:-z", "F1:-y");
        s.execute("model.step.edit", &json!({"name":"Combined","loads":["PX"],"boundary_conditions":["HoldX"]})).unwrap();
        let reply = s.execute("solve.run", &json!({})).unwrap();
        let r = &reply["steps"][0]["summary"];
        eprintln!("Finished volume={} expected={volume} energy={} reaction={}", r["volume"], r["strain_energy"], r["reaction_total"]);
        assert_eq!(r["construction"], "edge_layers");
        assert_eq!(r["volume_solver"], "parents");
        assert_eq!(r["degree_range"], json!([3, r["degree"]]));
        assert_eq!(r["gauss_order_range"], json!([8, max_order]));
        assert!((r["reaction_total"][0].as_f64().unwrap() - area).abs() < 1e-5, "{r}");
        assert!((r["volume"].as_f64().unwrap() - volume).abs() < 1e-4, "{r}");
        assert!(r["strain_energy"].as_f64().unwrap() > 0.);
        // Reversing the path must reverse its readings, including visits
        // to an interface and the gaps on both sides of the design.
        let ends = [[-1., 5., 4.], [81., 5., 4.]];
        for field in ["displacement_x", "von_mises"] {
            let mut query =
                |line: [[f64; 3]; 2]| s.execute("results.path", &json!({"step":"Combined","points":line,"samples":83,"field":field})).unwrap();
            let f = query(ends);
            let b = query([ends[1], ends[0]]);
            assert_eq!(f["evaluation"], "native_iga");
            let values = f["values"].as_array().unwrap();
            assert!(values.iter().any(Value::is_number));
            assert!(values.first().unwrap().is_null() && values.last().unwrap().is_null());
            for key in ["xyz", "values"] {
                assert!(f[key].as_array().unwrap().iter().eq(b[key].as_array().unwrap().iter().rev()));
            }
        }
        for face in ["F1:-z", "F1:+x"] {
            let map = s.execute("results.iga.faces", &json!({"step":"Combined","face":face})).unwrap();
            assert!(map["faces"][0]["spans"].as_u64().unwrap() > 0);
        }
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_pressures_on_the_selected_analytic_blend_use_the_projected_area() {
    // The conical and toroidal strips have different areas and tractions.
    // Their vertical resultants agree since both project onto the annulus.
    let annulus = std::f64::consts::PI * (9.0_f64.powi(2) - 8.0_f64.powi(2));
    let rim = "F3:blend(F1:+z|F2:side)";
    // An octant projects on a quarter disk in each direction.
    let sphere = "F3:blend(F2:-y|F2:-z)#[F3:blend(F2:+x|F2:-y),F3:blend(F2:+x|F2:-z)]";
    let quarter = std::f64::consts::PI * 1.5_f64.powi(2) / 4.;
    for (source, name, reaction) in [
        (include_str!("../../tests/data/g_trou_chanfrein_1.json"), rim, [0., 0., annulus]),
        (include_str!("../../tests/data/g_trou_bord_R1.json"), rim, [0., 0., annulus]),
        (include_str!("../../tests/data/cut_fillet_mixed_2.json"), sphere, [-quarter, quarter, quarter]),
    ] {
        let input: Value = serde_json::from_str(source).unwrap();
        let (_dir, mut s) = design(input["script"]["commands"].clone());
        native_load_step(&mut s, "Body1", "F1:-z", "F1:-y");
        s.execute("model.set.create", &json!({"name":"Collar","geometry":[{"body":"Body1","face":name}]})).unwrap();
        s.execute("model.load.create", &json!({"name":"Contact","type":"pressure","set":"Collar","magnitude":1.0})).unwrap();
        s.execute("model.step.edit", &json!({"name":"Combined","loads":["Contact"],"boundary_conditions":["HoldX"]})).unwrap();
        // Exercise the default grading of the stored Solve command.
        s.execute("mesh.iga", &json!({"step":"Combined","spacing":30})).unwrap();
        assert_eq!(s.execute("model.check", &json!({})).unwrap()["ready"], true);
        let reply = s.execute("solve.run", &json!({})).unwrap();
        let r = &reply["steps"][0]["summary"];
        assert_eq!(r["construction"], "edge_layers");
        assert_eq!(r["volume_solver"], "parents");
        assert_eq!(r["degree_range"], json!([3, r["degree"]]));
        assert_eq!(r["gauss_order_range"], json!([8, 8]));
        assert!(r["strain_energy"].as_f64().unwrap() > 0.);
        if name == sphere {
            assert_eq!(r["degree_range"], json!([3, 5]));
        }
        for (i, expected) in reaction.into_iter().enumerate() {
            assert!((r["reaction_total"][i].as_f64().unwrap() - expected).abs() < 1e-5, "{r}");
            assert!((r["applied_total"][i].as_f64().unwrap() + expected).abs() < 1e-5, "{r}");
        }
        let map = s.execute("results.iga.faces", &json!({"step":"Combined","face":name})).unwrap();
        assert!(map["faces"][0]["spans"].as_u64().unwrap() > 0);
        // Accumulate both tangents from the actual parent address of
        // each region. Do not copy the volume range to every face.
        let mut tangents = Vec::new();
        for id in map["faces"][0]["regions"].as_array().unwrap() {
            let page = s.execute("results.iga.faces", &json!({"step":"Combined","face":name,"region":id})).unwrap();
            let trace = &page["trace"];
            assert!(page["windows"].is_null());
            let matches: Vec<_> = map["windows"].as_array().unwrap().iter().filter(|w| w["region"] == *id).collect();
            assert_eq!(matches.len(), 1);
            for k in ["parent", "parent_id", "axis", "upper", "domain", "degrees"] {
                assert_eq!(matches[0][k], trace[k]);
            }
            let normal = trace["axis"].as_u64().unwrap() as usize;
            for (j, p) in trace["degrees"].as_array().unwrap().iter().enumerate() {
                if j != normal {
                    tangents.push(p.as_u64().unwrap());
                }
            }
        }
        let expected = json!([tangents.iter().min().unwrap(), tangents.iter().max().unwrap()]);
        assert_eq!(map["faces"][0]["trace_degree_range"], expected);
        if name == sphere {
            assert_eq!(expected[1], 5);
        }
    }
}

fn load_two_surfaces(s: &mut Session, tags: [&str; 2]) -> Value {
    for (i, face) in tags.iter().enumerate() {
        let name = format!("Patch{i}");
        s.execute("model.set.create", &json!({"name":name,"geometry":[{"body":"Body1","face":face}]})).unwrap();
        s.execute("model.load.create", &json!({"name":format!("Pressure{i}"),"type":"pressure","set":name,"magnitude":i+1})).unwrap();
    }
    s.execute("model.step.edit", &json!({"name":"Combined","loads":["Pressure0","Pressure1"],"boundary_conditions":["HoldX"]})).unwrap();
    s.execute("mesh.iga", &json!({"step":"Combined","spacing":30})).unwrap();
    let ans = s.execute("solve.run", &json!({})).unwrap();
    ans["steps"][0]["summary"].clone()
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_independent_margins_keep_their_named_pressure_and_size() {
    let source = include_str!("../../tests/data/independent_margins.json");
    let input: Value = serde_json::from_str(source).unwrap();
    let (_dir, mut s) = design(input["script"]["commands"].clone());
    native_load_step(&mut s, "Body1", "F1:-x", "F1:-y");
    let tags = ["F4:blend(F1:-y|F2:side)", "F5:blend(F1:+z|F3:side#[F1:+z])"];
    let result = load_two_surfaces(&mut s, tags);
    assert_eq!(result["construction"], "edge_layers");
    assert_eq!(result["volume_solver"], "parents");
    // A round and a subsequent bevel on orthogonal entries have
    // different projected annuli. Either label swap changes the vector.
    let annulus = |r: f64, d: f64| std::f64::consts::PI * d * (2. * r + d);
    let expected = [0., -annulus(5.25, 1.125), 2. * annulus(3.75, 0.75)];
    for (i, v) in expected.into_iter().enumerate() {
        assert!((result["reaction_total"][i].as_f64().unwrap() - v).abs() < 1e-5, "{result}");
        assert!((result["applied_total"][i].as_f64().unwrap() + v).abs() < 1e-5, "{result}");
    }
    let mut seen = std::collections::BTreeSet::new();
    for tag in tags {
        let map = s.execute("results.iga.faces", &json!({"step":"Combined","face":tag})).unwrap();
        let regions = map["faces"][0]["regions"].as_array().unwrap();
        assert!(!regions.is_empty());
        for region in regions {
            assert!(seen.insert(region.as_u64().unwrap()));
        }
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_curved_face_seams_cross_parent_boundaries() {
    // The exported face seam is a meridian at angle 0.6131 rad on a
    // quarter torus. Its pullback crosses the end wall and floor charts.
    let input: Value = serde_json::from_str(include_str!("../../tests/data/y_rainure_oblongue_fond_R1.json")).unwrap();
    let (_dir, mut s) = design(input["script"]["commands"].clone());
    native_load_step(&mut s, "Body1", "F1:-z", "F1:-y");
    let tags = ["F5:blend(F2:-z|F4:side#[F2:+y])", "F5:blend(F2:-z|F4:side#[F2:-y])"];
    let r = load_two_surfaces(&mut s, tags);
    assert_eq!(r["construction"], "compact");
    assert_eq!(r["volumes"], 24);
    let pi = std::f64::consts::PI;
    let theta = 0.6131_f64;
    let (a, b) = theta.sin_cos();
    let radial = 4. + pi / 4.;
    // Normal integrals over [theta,pi/2] and [-pi/2,theta], with
    // independent pressures. The two fragments must not be interchanged.
    let expected = [-radial * (3. + a), radial * b, 4.5 * (1.5 * pi + theta)];
    let mut seen = std::collections::BTreeSet::new();
    for (i, n) in tags.iter().enumerate() {
        let reply = s.execute("results.iga.faces", &json!({"step":"Combined","face":n})).unwrap();
        let f = &reply["faces"][0];
        let angle = if i == 0 { pi / 2. - theta } else { pi / 2. + theta };
        assert!((f["area"].as_f64().unwrap() - (2. * pi + 1.) * angle).abs() < 1e-5, "{f}");
        for region in f["regions"].as_array().unwrap() {
            assert!(seen.insert(region.as_u64().unwrap()));
        }
    }
    for (i, x) in expected.into_iter().enumerate() {
        assert!((r["reaction_total"][i].as_f64().unwrap() - x).abs() < 1e-5, "{r}");
    }
}

#[test]
fn iga_verification_surface_uses_the_design_identity_and_exact_chord() {
    use std::sync::Arc;
    let (_dir, session) = block(MM);
    let unchanged = session.clone();
    let mut edited = session.clone();
    let tolerance = 0.0001_f64;
    let initial = session.iga_part(tolerance).unwrap();
    assert!(Arc::ptr_eq(&initial, &unchanged.iga_part(tolerance).unwrap()));

    // A one-ULP difference must never return the coarser tessellation.
    let different = edited.iga_part(tolerance.next_down()).unwrap();
    assert!(!Arc::ptr_eq(&initial, &different));
    assert!(Arc::ptr_eq(&different, &unchanged.iga_part(tolerance.next_down()).unwrap()));

    // Replay and undo can yield the same name on a different immutable design.
    edited.design = edited.design.as_deref().map(|d| Arc::new(d.clone()));
    let rebuilt = edited.iga_part(tolerance.next_down()).unwrap();
    assert!(!Arc::ptr_eq(&different, &rebuilt));
    assert!(!Arc::ptr_eq(&rebuilt, &unchanged.iga_part(tolerance.next_down()).unwrap()));
    edited.design = None;
    assert!(edited.iga_part(tolerance.next_down()).is_err());
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_hydrostatic_runout() {
    // All free faces are pressurised, including both blends. The affine
    // reference fixes the energy, each reaction and the deviatoric stress.
    let input: Value = serde_json::from_str(include_str!("../../tests/data/g_nervure_pied_R1.json")).unwrap();
    let (_dir, mut s) = design(input["script"]["commands"].clone());
    let mut run = |cmd, p: Value| s.execute(cmd, &p).unwrap();
    run("model.set.create", json!({"name":"Part","geometry":[{"body":"Body1"}]}));
    run("model.material.create", json!({"name":"Metal","elastic":{"type":"isotropic","young":70000,"poisson":0.33}}));
    run("model.section.create", json!({"name":"Solid","set":"Part","material":"Metal","kind":{"type":"solid"}}));
    for (name, axis) in [("X", "x"), ("Y", "y"), ("Z", "z")] {
        run("model.set.create", json!({"name":name,"geometry":[{"body":"Body1","face":format!("F1:-{axis}")}]}));
        run("model.boundary_condition.create", json!({"name":format!("Normal{name}"),"target":{"set":name},"type":"symmetry","plane":axis}));
    }
    let skin = ["F1:+x", "F1:+y", "F1:+z", "F2:+x", "F2:+z", "F3:+x", "F3:+y", "F3:-y", "F3:+z", "F4:blend(F1:+z|F3:-y)", "F4:blend(F1:+z|F3:+y)"]
        .map(|face| json!({"body":"Body1","face":face}));
    run("model.set.create", json!({"name":"Skin","geometry":skin}));
    run("model.load.create", json!({"name":"Outside","type":"pressure","set":"Skin","magnitude":1.0}));
    run(
        "model.step.create",
        json!({"name":"All","procedure":{"type":"static"},"boundary_conditions":["NormalX","NormalY","NormalZ"],"loads":["Outside"]}),
    );
    // Select ordinary IGA. No explicit resolution or manual parent override.
    run("mesh.iga", json!({"step":"All","spacing":30}));
    let checks = run("model.check", json!({}));
    assert_eq!(checks["ready"], true, "{checks}");
    let result = run("solve.run", json!({}));
    let r = &result["steps"][0]["summary"];
    assert_eq!(r["volume_solver"], "parents");
    assert_eq!(r["face_map"].as_array().unwrap().len(), 14);
    assert_eq!(r["gauss_order_range"], json!([8, 12]));
    let volume = 60. * 40. * 8. + 8. * 40. * 32. + 20. * 6. * 16. + 40. * (1. - std::f64::consts::PI / 4.);
    let energy = 1.5 * volume * (1. - 2. * 0.33) / 70000.;
    assert!((r["strain_energy"].as_f64().unwrap() / energy - 1.).abs() < 1e-8, "{r}");
    for (i, value) in [40. * 40., 60. * 8. + 8. * 32., 60. * 40.].into_iter().enumerate() {
        assert!((r["reaction_total"][i].as_f64().unwrap() - value).abs() < 1e-5, "{r}");
    }
    assert!(r["max_von_mises"]["value"].as_f64().unwrap() < 1e-6, "{r}");
    let counts = &r["surface_readings"];
    assert_eq!(counts["unresolved"], 0);
    assert_eq!(counts["with_stress"].as_u64().unwrap() + counts["displacement_only"].as_u64().unwrap(), r["samples"].as_u64().unwrap());
    // On either singular endpoint the pressure gives an affine displacement,
    // but no inverse gradient. The first point inside the plate has both.
    for y in [16., 24.] {
        let path = |field: &str| json!({"step":"All","points":[[28.,y,8.],[28.,y,7.5]],"samples":3,"field":field});
        let u = run("results.path", path("displacement_x"));
        let stress = run("results.path", path("stress_xx"));
        for v in u["values"].as_array().unwrap() {
            assert!((v.as_f64().unwrap() + 28. * (1. - 2. * 0.33) / 70000.).abs() < 1e-10, "{u}");
        }
        assert!(stress["values"][0].is_null(), "{stress}");
        for v in &stress["values"].as_array().unwrap()[1..] {
            assert!((v.as_f64().unwrap() + 1.).abs() < 1e-6, "{stress}");
        }
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_merged_coplanar_tool_faces() {
    // Two rectangular cuts have a common floor and share only part of one
    // wall. Both host faces keep the first tool's identity. The opposite
    // return of the second tool must still be independently selectable.
    let input: Value = serde_json::from_str(include_str!("../../tests/data/poche_L_R1.json")).unwrap();
    let (_dir, mut s) = design(input["script"]["commands"].clone());
    native_load_step(&mut s, "Body1", "F1:-z", "F2:-x");
    let faces = [("Wall", "F2:-x", 2., (40. - 10.) * 5.), ("Return", "F3:+x", 3., (40. - 24.) * 5.), ("Floor", "F2:-z", 1.25, 48. * 12. + 14. * 16.)];
    for (name, face, pressure, _) in faces {
        s.execute("model.set.create", &json!({"name":name,"geometry":[{"body":"Body1","face":face}]})).unwrap();
        s.execute("model.load.create", &json!({"name":format!("Press{name}"),"type":"pressure","set":name,"magnitude":pressure})).unwrap();
    }
    let inputs = json!({"name":"Combined","loads":["PressWall","PressReturn","PressFloor"],"boundary_conditions":["HoldX"]});
    s.execute("model.step.edit", &inputs).unwrap();
    s.execute("mesh.iga", &json!({"step":"Combined","spacing":30})).unwrap();
    let result = s.execute("solve.run", &json!({})).unwrap();
    let r = &result["steps"][0]["summary"];
    let map = r["face_map"].as_array().unwrap();
    assert_eq!(map.len(), 4);
    for (_, face, _, area) in faces {
        let binding = map.iter().find(|f| f["face"] == face).unwrap();
        assert!((binding["area"].as_f64().unwrap() - area).abs() < 1e-6, "{binding}");
    }
    for (i, f) in [-60., 0., -1000.].into_iter().enumerate() {
        assert!((r["applied_total"][i].as_f64().unwrap() - f).abs() < 1e-6, "{r}");
        assert!((r["reaction_total"][i].as_f64().unwrap() + f).abs() < 1e-6, "{r}");
    }
    // A prescribed displacement must reach the same complete wall.
    s.execute("model.step.edit", &json!({"name":"Combined","loads":["PX"],"boundary_conditions":["HoldY"]})).unwrap();
    let result = s.execute("solve.run", &json!({})).unwrap();
    let r = &result["steps"][0]["summary"];
    let wall = r["face_map"].as_array().unwrap().iter().find(|f| f["face"] == "F2:-x").unwrap();
    assert!((wall["area"].as_f64().unwrap() - 150.).abs() < 1e-6, "{wall}");
    assert!((r["reaction_total"][0].as_f64().unwrap() - 500.).abs() < 1e-5, "{r}");
}

#[test]
fn iga_native_exterior_peak_follows_a_rigid_motion_and_change_of_scale() {
    // At a free end the maximum is between display vertices. A movement of
    // the same part changes the automatic tessellation, but not the field.
    let mut reference = None::<f64>;
    for (design_text, scale, support, wall) in [
        (include_str!("../../tests/data/bevel_upright.json"), 1., "F1:-z", "F3:blend(F2:-x|F2:-y)"),
        (include_str!("../../tests/data/bevel_reframed.json"), 2., "F1:+x", "F3:blend(F2:+z|F2:-y)"),
    ] {
        let input: Value = serde_json::from_str(design_text).unwrap();
        let (_dir, mut s) = design(input["script"]["commands"].clone());
        native_load_step(&mut s, "Body1", support, wall);
        s.execute("model.load.create", &json!({"name":"Push","type":"pressure","set":"Y","magnitude":1.})).unwrap();
        s.execute("model.step.edit", &json!({"name":"Combined","loads":["Push"],"boundary_conditions":["HoldX"]})).unwrap();
        s.execute("mesh.iga", &json!({"step":"Combined","spacing":30.*scale})).unwrap();
        let result = s.execute("solve.run", &json!({})).unwrap();
        let r = &result["steps"][0]["summary"];
        let m = &r["max_displacement"];
        assert_eq!(m["method"], "native_exterior", "{r}");
        assert_eq!(m["complete"], true, "{m}");
        assert!(m["parent"].is_number() && m["region"].is_number());
        assert_eq!(m["body"], "Body1");
        assert!(m["face"].is_string(), "{m}");
        let travel = m["value"].as_f64().unwrap();
        let magnitude = |u: &Value| u.as_array().unwrap().iter().map(|x| x.as_f64().unwrap().powi(2)).sum::<f64>().sqrt();
        assert!((magnitude(&m["displacement"]) - travel).abs() < travel * 1e-10, "{m}");
        let high = m["upper_estimate"].as_f64().unwrap();
        assert!(high >= travel && high - travel <= high * f64::EPSILON.sqrt());
        assert!(r["sampled_max_displacement"]["value"].as_f64().unwrap() <= high * (1. + 1e-6));
        let scaled = travel / scale;
        // A direct probe inside the original bevel already reaches this
        // lower bound in mm. It also checks conversion of nested SI data.
        assert!((5.148e-5..6.0e-5).contains(&scaled), "{m}");
        let old = *reference.get_or_insert(scaled);
        assert!((old - scaled).abs() < 1e-7 * old, "{old} {m}");
        let probe = s.execute("solve.static.iga", &json!({"step":"Combined","spacing":30.*scale,"at":[m["at"]]})).unwrap();
        let at = magnitude(&probe["points"][0]["displacement"]);
        assert!((travel - at).abs() < 1e-6 * travel, "{probe}");
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_round_wall_pullback_keeps_probes_out_of_the_void() {
    // Surface tessellation, on-surface requests and a near miss inside
    // the void go through a single one-off command with ordinary settings.
    let input: Value = serde_json::from_str(include_str!("../../tests/data/x_percage_horizontal_bord_R1.json")).unwrap();
    let (_dir, mut s) = design(input["script"]["commands"].clone());
    native_load_step(&mut s, "Body1", "F1:-z", "F1:-y");
    s.execute("model.step.edit", &json!({"name":"Combined","loads":["PX"],"boundary_conditions":["HoldX"]})).unwrap();
    let mut at = vec![];
    for k in 0..32 {
        let a = std::f64::consts::TAU * (k as f64 + 0.1) / 32.;
        for r in [6., 5.999] {
            at.push([30. + r * a.cos(), 26., 15. + r * a.sin()]);
        }
    }
    let r = s.execute("solve.static.iga", &json!({"step":"Combined","spacing":30.,"at":at})).unwrap();
    assert_eq!(r["surface_readings"]["with_stress"], r["samples"]);
    assert_eq!(r["surface_readings"]["unresolved"], 0);
    assert_eq!(r["surface_readings"]["displacement_only"], 0);
    let readings = r["points"].as_array().unwrap();
    assert_eq!(readings.len(), at.len());
    let (pairs, leftover) = readings.as_chunks::<2>();
    assert!(leftover.is_empty());
    for pair in pairs {
        assert!(pair[0]["displacement"].is_array() && pair[0]["stress"].is_array(), "{pair:?}");
        assert!(pair[1]["displacement"].is_null() && pair[1]["stress"].is_null(), "{pair:?}");
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_native_tangent_wall_covers_display_without_extending_the_solid() {
    // All four transitions are loaded. The tessellated design contains
    // chord samples on the void side near the lower tangent of the arc.
    let input: Value = serde_json::from_str(include_str!("../../tests/data/poche_et_trou_R1.json")).unwrap();
    let (_dir, mut s) = design(input["script"]["commands"].clone());
    native_load_step(&mut s, "Body1", "F1:-z", "F1:-y");
    let mut loads = vec![];
    for (i, side) in ["+x", "+y", "-x", "-y"].into_iter().enumerate() {
        let face = format!("F4:blend(F2:{side}|F2:-z)");
        let set = format!("Transition{i}");
        let load = format!("Pressure{i}");
        s.execute("model.set.create", &json!({"name":set,"geometry":[{"body":"Body1","face":face}]})).unwrap();
        s.execute("model.load.create", &json!({"name":load,"type":"pressure","set":set,"magnitude":1. + i as f64 / 32.})).unwrap();
        loads.push(load);
    }
    s.execute("model.step.edit", &json!({"name":"Combined","loads":loads,"boundary_conditions":["HoldX"]})).unwrap();
    // Independently project a reported chord sample onto the unit cylinder.
    let chord = [59.05338683577013_f64, 20., 4.002858324251071];
    let (a, b) = (chord[0] - 59., chord[2] - 5.);
    let r = a.hypot(b);
    assert!(r < 1.);
    let on = [59. + a / r, chord[1], 5. + b / r];
    let answer = s.execute("solve.static.iga", &json!({"step":"Combined","spacing":30.,"at":[on,chord]})).unwrap();
    let counts = &answer["surface_readings"];
    assert_eq!(counts["unresolved"], 0);
    assert_eq!(counts["with_stress"], answer["samples"]);
    let points = &answer["points"];
    assert!(points[0]["displacement"].is_array() && points[0]["stress"].is_array());
    assert_eq!(points.as_array().unwrap().len(), 2);
    assert!(points[1]["displacement"].is_null() && points[1]["stress"].is_null());
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_finished_reentrant_edges() {
    for (input, sharp) in [
        (include_str!("../../tests/data/y_marche_aretes_verticales_R3.json"), true),
        (include_str!("../../tests/data/g_nervure_pied_R1.json"), true),
        (include_str!("../../tests/data/y_trois_chanfreins_un_coin.json"), false),
    ] {
        let design_input: Value = serde_json::from_str(input).unwrap();
        let (_dir, mut s) = design(design_input["script"]["commands"].clone());
        native_load_step(&mut s, "Body1", "F1:-z", "F1:-y");
        s.execute("model.step.edit", &json!({"name":"Combined","loads":["PX"],"boundary_conditions":["HoldX"]})).unwrap();
        let mut run = |resolve: &str| {
            s.execute("mesh.iga", &json!({"step":"Combined","spacing":12,"resolve":resolve})).unwrap();
            let reply = s.execute("solve.run", &json!({})).unwrap();
            let r = &reply["steps"][0]["summary"];
            let n = r["unknowns"].as_u64().unwrap();
            let energy = r["strain_energy"].as_f64().unwrap();
            let warned = r["warnings"].to_string().contains("added no knots");
            eprintln!("{resolve}: {n} unknowns, energy {energy}, warning {warned}");
            (n, energy, warned)
        };
        let (n, energy, warned) = run("native_clamps");
        assert!(!warned);
        let (m, refined, redundant) = run("native_edges");
        assert_eq!(redundant, !sharp);
        if sharp {
            assert!(m > n && refined > energy);
        } else {
            assert_eq!(m, n);
            assert!((refined - energy).abs() < 1e-8 * energy);
        }
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_material_layers_with_a_remote_support() {
    let input: Value = serde_json::from_str(include_str!("../../tests/data/h_croises.json")).unwrap();
    let mut commands = input["script"]["commands"].clone();
    let mut cut = commands[2].clone();
    let feature = &mut cut["params"]["feature"];
    feature["id"] = json!(4);
    feature["name"] = json!("F4");
    feature["base"] = json!([9, 20, 0]);
    feature["radius"] = json!("3.0");
    commands.as_array_mut().unwrap().push(cut);
    let (_dir, mut s) = design(commands);
    native_load_step(&mut s, "Body1", "F4:side", "F1:-y");
    s.execute("mesh.iga", &json!({"step":"Combined","spacing":30})).unwrap();
    s.execute("model.step.edit", &json!({"name":"Combined","loads":["PX"],"boundary_conditions":["HoldX"]})).unwrap();
    let reply = s.execute("solve.run", &json!({})).unwrap();
    let r = &reply["steps"][0]["summary"];
    let volume = 60. * 40. * 30. - std::f64::consts::PI * (36. * 40. + (25. + 9.) * 30.) + bore_overlap(5., 6.);
    assert_eq!(r["volume_solver"], "parents");
    assert!(r["profile_bound_mm"].is_string());
    eprintln!("Material layers: volume {} expected {volume}, energy {}, reaction {}", r["volume"], r["strain_energy"], r["reaction_total"]);
    assert!((r["volume"].as_f64().unwrap() - volume).abs() < 0.02);
    assert!((r["reaction_total"][0].as_f64().unwrap() - 1200.).abs() < 1e-5);
    assert!(r["strain_energy"].as_f64().unwrap() > 0.);
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_pressure_on_a_bevel_after_an_incident_finish() {
    // At depth z a rounded end shortens the diagonal by sqrt(2)*q(z).
    // For an open entry the second chamfer extends the first one instead.
    // Check both active names under distinct pressures. The second rail
    // spans 34 on the boss, 32+2q over the floor and 30-2q on entry.
    // Integrate over z for the Y reaction and over q for the Z reaction.
    let a = 1. - std::f64::consts::PI / 4.;
    let b = 5. / 3. - std::f64::consts::PI / 2.;
    let first = "F3:blend(F2:-x|F2:-y)";
    for (source, subsequent, projected, [y, z], volume) in [
        (
            include_str!("../../tests/data/beveled_boss.json"),
            "F4:blend(F2:+z|F2:-y)",
            -(4. * 10. - 2. * a),
            [-34., 34.],
            88. * 62. * 18. + (38. * 27. - 8.) * 10. - 2. * 61. * a + 2. * b,
        ),
        (
            include_str!("../../tests/data/beveled_pocket.json"),
            "F4:blend(F2:-y|F2:-z)",
            4. * 6. - a,
            [32. + 2. * a, 33.],
            40000. - (40. * 20. - 32.) * 6. + 32. * a + b,
        ),
        (
            include_str!("../../tests/data/beveled_rim.json"),
            "F4:blend(F1:+z|F2:-y)",
            5. * 6. + 0.125,
            [14.75, 14.75],
            40000. - (40. * 26. - 50.) * 6. - 30. * 0.125 + 0.125 / 3.,
        ),
    ] {
        let input: Value = serde_json::from_str(source).unwrap();
        let (_dir, mut s) = design(input["script"]["commands"].clone());
        native_load_step(&mut s, "Body1", "F1:-z", "F1:-y");
        s.execute("model.set.create", &json!({"name":"Diagonal","geometry":[{"body":"Body1","face":first}]})).unwrap();
        s.execute("model.load.create", &json!({"name":"Push","type":"pressure","set":"Diagonal","magnitude":1.0})).unwrap();
        s.execute("model.set.create", &json!({"name":"Band","geometry":[{"body":"Body1","face":subsequent}]})).unwrap();
        s.execute("model.load.create", &json!({"name":"Second","type":"pressure","set":"Band","magnitude":0.25})).unwrap();
        s.execute("model.step.edit", &json!({"name":"Combined","loads":["Push","Second"],"boundary_conditions":["HoldX"]})).unwrap();
        s.execute("mesh.iga", &json!({"step":"Combined","spacing":30})).unwrap();
        let reply = s.execute("solve.run", &json!({})).unwrap();
        let r = &reply["steps"][0]["summary"];
        eprintln!(
            "after {subsequent} volume={} unknowns={} energy={} reaction={}",
            r["volume"], r["unknowns"], r["strain_energy"], r["reaction_total"]
        );
        assert_eq!(r["construction"], "edge_layers");
        assert_eq!(r["volume_solver"], "parents");
        assert!((r["volume"].as_f64().unwrap() - volume).abs() < 1e-4, "{r}");
        assert!(r["strain_energy"].as_f64().unwrap() > 0.);
        for (i, expected) in [projected, projected + 0.25 * y, 0.25 * z].into_iter().enumerate() {
            assert!((r["reaction_total"][i].as_f64().unwrap() - expected).abs() < 1e-5, "{r}");
            assert!((r["applied_total"][i].as_f64().unwrap() + expected).abs() < 1e-5, "{r}");
        }
        let mut sets = Vec::new();
        for name in [first, subsequent] {
            let map = s.execute("results.iga.faces", &json!({"step":"Combined","face":name})).unwrap();
            let face = &map["faces"][0];
            assert!(face["spans"].as_u64().unwrap() > 0);
            let regions = face["regions"].as_array().unwrap().clone();
            assert!(!regions.is_empty());
            sets.push(regions);
        }
        assert!(sets[0].iter().all(|region| !sets[1].contains(region)));
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_pressure_on_the_new_face_of_a_finished_bevel() {
    // At setback q the clipped diagonal has length sqrt(2)*(4+(sqrt(2)-k)*q)
    // for k neighbouring mitres. Integrate that length in the vertical and
    // normal projections. Only the new diagonal band should take pressure.
    let s = 2_f64.sqrt();
    for (source, face, sign, mitres) in [
        (include_str!("../../tests/data/on_bevel_join_diagonal.json"), "F4:blend(F2:+z|F3:blend(F2:-x|F2:-y))", -1., 0.),
        (include_str!("../../tests/data/on_bevel_cut_turn.json"), "F4:blend(F2:-z|F3:blend(F2:-x|F2:-y))", 1., 1.),
        (include_str!("../../tests/data/on_bevel_join_ring.json"), "F4:blend(F2:+z|F3:blend(F2:-x|F2:-y))", -1., 2.),
        (include_str!("../../tests/data/on_bevel_cut_diagonal.json"), "F4:blend(F2:-z|F3:blend(F2:-x|F2:-y))", 1., 0.),
        (include_str!("../../tests/data/on_bevel_join_turn.json"), "F4:blend(F2:+z|F3:blend(F2:-x|F2:-y))", -1., 1.),
        (include_str!("../../tests/data/on_bevel_cut_ring.json"), "F4:blend(F2:-z|F3:blend(F2:-x|F2:-y))", 1., 2.),
    ] {
        let input: Value = serde_json::from_str(source).unwrap();
        let (_dir, mut state) = design(input["script"]["commands"].clone());
        native_load_step(&mut state, "Body1", "F1:-z", "F1:-y");
        state.execute("model.set.create", &json!({"name":"NewBand","geometry":[{"body":"Body1","face":face}]})).unwrap();
        state.execute("model.load.create", &json!({"name":"Pressure","type":"pressure","set":"NewBand","magnitude":1.0})).unwrap();
        state.execute("model.step.edit", &json!({"name":"Combined","loads":["Pressure"],"boundary_conditions":["HoldX"]})).unwrap();
        state.execute("mesh.iga", &json!({"step":"Combined","spacing":30})).unwrap();
        let reply = state.execute("solve.run", &json!({})).unwrap();
        let r = &reply["steps"][0]["summary"];
        eprintln!(
            "load on {face} with {mitres} mitres, volume {}, unknowns {}, energy {}, reaction {}",
            r["volume"], r["unknowns"], r["strain_energy"], r["reaction_total"]
        );
        assert_eq!(r["construction"], "edge_layers");
        assert_eq!(r["profile_bound_mm"], "1/1000000");
        assert_eq!(r["volume_solver"], "parents");
        assert!(r["strain_energy"].as_f64().unwrap() > 0.);
        let xy = sign * (4. + (s - mitres) * (1. - std::f64::consts::FRAC_PI_4));
        for (i, expected) in [xy, xy, 4. * s + (s - mitres) / s].into_iter().enumerate() {
            assert!((r["reaction_total"][i].as_f64().unwrap() - expected).abs() < 1e-5, "{r}");
            assert!((r["applied_total"][i].as_f64().unwrap() + expected).abs() < 1e-5, "{r}");
        }
        let map = state.execute("results.iga.faces", &json!({"step":"Combined","face":face})).unwrap();
        assert!(map["faces"][0]["spans"].as_u64().unwrap() > 0);
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn iga_named_stock_survives_two_chamfers() {
    // Use the ordinary design commands so the editor records the requested name.
    let (_dir, mut s) = design(json!([
        {"command":"solid.box","params":{"length":"80","width":"50","height":"10","corner":[0,0,0],"operation":"new","name":"F1","body_name":"Carrier"}},
        {"command":"solid.box","params":{"length":"40","width":"20","height":"6","corner":[20,15,4],"operation":"cut","name":"F2"}},
        {"command":"solid.chamfer","params":{"distance":"4 mm","edges":[[20,15,7],[60,15,7],[20,35,7],[60,35,7]]}},
        {"command":"solid.chamfer","params":{"edges":[[40,15,4]],"distance":"1 mm"}}
    ]));
    native_load_step(&mut s, "Carrier", "F1:-z", "F1:-y");
    s.execute("model.step.edit", &json!({"name":"Combined","loads":["PX"],"boundary_conditions":["HoldX"]})).unwrap();
    s.execute("mesh.iga", &json!({"step":"Combined","spacing":30})).unwrap();
    let reply = s.execute("solve.run", &json!({})).unwrap();
    let result = &reply["steps"][0]["summary"];
    // The second profile restores a strip and one triangle at each end.
    let volume = 80. * 50. * 10. - (40. * 20. - 4. * 8.) * 6. + 32. / 2. + 1. / 3.;
    assert_eq!(result["construction"], "edge_layers");
    assert_eq!(result["volume_solver"], "parents");
    assert!((result["volume"].as_f64().unwrap() - volume).abs() < 1e-4);
    assert!((result["reaction_total"][0].as_f64().unwrap() - 500.).abs() < 1e-5);
    assert!(result["strain_energy"].as_f64().unwrap() > 0.);
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn exported_arc_rounding_keeps_the_named_caps() {
    for input in [include_str!("../../tests/data/rotated_arc.json"), include_str!("../../tests/data/rotated_extremum.json")] {
        exercise_rounded_extrusion(input);
    }
}

fn exercise_rounded_extrusion(input: &str) {
    let source: Value = serde_json::from_str(input).unwrap();
    let commands = source["script"]["commands"].clone();
    let (_dir, mut hex) = design(commands.clone());
    let reply = hex.execute("mesh.hex.native", &json!({"size":8.0})).unwrap();
    let bound = reply["profile_bound_mm"].as_str().unwrap();
    assert!(reply["elements"].as_u64().unwrap() > 0);
    assert_eq!(hex.execute("mesh.quality", &json!({})).unwrap()["valid"], reply["elements"]);
    let (_dir, mut s) = design(commands);
    for (name, face) in [("Fix", "F2:start"), ("End", "F2:top")] {
        s.execute("model.set.create", &json!({"name":name,"geometry":[{"body":"Body1","face":face}]})).unwrap();
    }
    s.execute("model.set.create", &json!({"name":"Part","geometry":[{"body":"Body1"}]})).unwrap();
    s.execute("model.material.create", &json!({"name":"Al","elastic":{"type":"isotropic","young":70000,"poisson":0.33}})).unwrap();
    s.execute("model.section.create", &json!({"name":"Solid","set":"Part","material":"Al","kind":{"type":"solid"}})).unwrap();
    s.execute(
        "model.boundary_condition.create",
        &json!({"name":"Hold","type":"displacement","target":{"set":"Fix"},"values":[0,0,0,null,null,null]}),
    )
    .unwrap();
    s.execute("model.load.create", &json!({"name":"P","type":"pressure","set":"End","magnitude":1.0})).unwrap();
    s.execute("model.step.create", &json!({"name":"Axial","procedure":{"type":"static"},"boundary_conditions":["Hold"],"loads":["P"]})).unwrap();
    let area = 74. * 46. - (4. - std::f64::consts::PI) * 4_f64.powi(2);
    for mode in ["uniform", "native_uniform"] {
        s.execute("mesh.iga", &json!({"step":"Axial","spacing":14,"resolve":mode})).unwrap();
        let reply = s.execute("solve.run", &json!({})).unwrap();
        let r = &reply["steps"][0]["summary"];
        assert_eq!(r["profile_bound_mm"], bound, "{mode}");
        assert!(r["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap().contains("profile_bound_mm")));
        assert!((r["reaction_total"][2].as_f64().unwrap() / area - 1.).abs() < 1e-6);
        assert!((r["volume"].as_f64().unwrap() / (area * 9.) - 1.).abs() < 1e-6);
        assert!(r["strain_energy"].as_f64().unwrap() > 0.);
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn only_the_visible_line_arc_contacts_reach_the_native_pressure_summary() {
    let source: Value = serde_json::from_str(include_str!("../../tests/data/overhanging_boss.json")).unwrap();
    let (_dir, mut s) = design(source["script"]["commands"].clone());
    for (name, face) in [("Fix", "F1:-z"), ("End", "F2:top")] {
        s.execute("model.set.create", &json!({"name":name,"geometry":[{"body":"Body1","face":face}]})).unwrap();
    }
    s.execute("model.set.create", &json!({"name":"Part","geometry":[{"body":"Body1"}]})).unwrap();
    s.execute("model.material.create", &json!({"name":"Steel","elastic":{"type":"isotropic","young":210000,"poisson":0.30}})).unwrap();
    s.execute("model.section.create", &json!({"name":"Solid","set":"Part","material":"Steel","kind":{"type":"solid"}})).unwrap();
    s.execute(
        "model.boundary_condition.create",
        &json!({"name":"Hold","type":"displacement","target":{"set":"Fix"},"values":[0,0,0,null,null,null]}),
    )
    .unwrap();
    s.execute("model.load.create", &json!({"name":"P","type":"pressure","set":"End","magnitude":1.0})).unwrap();
    s.execute("model.step.create", &json!({"name":"Axial","procedure":{"type":"static"},"boundary_conditions":["Hold"],"loads":["P"]})).unwrap();
    s.execute("mesh.iga", &json!({"step":"Axial","spacing":47.25,"resolve":"native_uniform"})).unwrap();
    let reply = s.execute("solve.run", &json!({})).unwrap();
    let r = &reply["steps"][0]["summary"];
    assert_eq!(r["volume_solver"], "parents");
    assert_eq!(r["displaced_contacts"], 2);
    assert_ne!(r["contact_bound_mm2"].as_str().unwrap(), "0");
    assert!(r["profile_bound_mm"].is_null());
    assert!(r["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap().contains("contact_bound_mm2")));
    let area = std::f64::consts::PI * (37.5_f64.powi(2) - 25_f64.powi(2));
    assert!((r["reaction_total"][2].as_f64().unwrap() / area - 1.).abs() < 1e-6);
    assert!(r["strain_energy"].as_f64().unwrap() > 0.);
}

mod height_steps;
