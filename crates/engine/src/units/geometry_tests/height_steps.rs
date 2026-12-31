//! Exercise named surfaces and field probes in the default native study.
use super::{Value, design, json};
use std::path::Path;

fn cap_session(history: &str, fixed: &[&str], loaded: &[&str], spacing: f64, poisson: f64) -> (crate::tests::TempDir, crate::Session) {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../SolidCraftTrivariate").join(history);
    let source: Value = serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap();
    let (_dir, mut s) = design(source["script"]["commands"].clone());
    for (name, faces) in [("Fix", fixed), ("End", loaded)] {
        let selection: Vec<_> = faces.iter().map(|face| json!({"body":"Body1","face":face})).collect();
        s.execute("model.set.create", &json!({"name":name,"geometry":selection})).unwrap();
    }
    s.execute("model.set.create", &json!({"name":"Part","geometry":[{"body":"Body1"}]})).unwrap();
    s.execute("model.material.create", &json!({"name":"Steel","elastic":{"type":"isotropic","young":210000,"poisson":poisson}})).unwrap();
    s.execute("model.section.create", &json!({"name":"Solid","set":"Part","material":"Steel","kind":{"type":"solid"}})).unwrap();
    s.execute(
        "model.boundary_condition.create",
        &json!({"name":"Hold","type":"displacement","target":{"set":"Fix"},"values":[0,0,0,null,null,null]}),
    )
    .unwrap();
    s.execute("model.load.create", &json!({"name":"P","type":"pressure","set":"End","magnitude":1.0})).unwrap();
    s.execute("model.step.create", &json!({"name":"Axial","procedure":{"type":"static"},"boundary_conditions":["Hold"],"loads":["P"]})).unwrap();
    s.execute("mesh.iga", &json!({"step":"Axial","spacing":spacing,"resolve":"native_uniform"})).unwrap();
    (_dir, s)
}

fn cap_study(history: &str, fixed: &[&str], loaded: &[&str], spacing: f64) -> Result<Value, String> {
    let (_dir, mut s) = cap_session(history, fixed, loaded, spacing, 0.30);
    let result = s.execute("solve.run", &json!({})).map_err(|e| e.to_string())?;
    Ok(result["steps"][0]["summary"].clone())
}

fn check_caps(r: &Value, faces: &[&str], area: f64) {
    assert_eq!(r["construction"], "column_transition");
    assert_eq!(r["volume_solver"], "parents");
    check_faces(r, faces, area);
    assert!(r["profile_bound_mm"].is_null());
}

fn check_faces(r: &Value, faces: &[&str], area: f64) {
    let used = r["face_map"].as_array().unwrap();
    assert_eq!(used.len(), faces.len());
    for name in faces {
        assert!(used.iter().any(|entry| entry["face"] == *name && !entry["regions"].as_array().unwrap().is_empty()));
    }
    for (field, sign) in [("applied_total", -1.), ("reaction_total", 1.)] {
        let xyz = &r[field];
        for i in 0..3 {
            let target = if i == 2 { sign * area } else { 0. };
            assert!((xyz[i].as_f64().unwrap() - target).abs() < area * 1e-6);
        }
    }
    assert!(r["strain_energy"].as_f64().unwrap() > 0.);
    assert!(r["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap().contains("Experimental height transition")));
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn height_steps_keep_vertex_warnings_and_annular_pressures() {
    let result = cap_study("benchmarks/fem-reference-parts/refused/lever_tangent_top.json", &["F1:-z"], &["F2:top", "F3:top"], 27.);
    let r = result.unwrap();
    let area = 2. * std::f64::consts::PI * (18_f64.powi(2) - 9_f64.powi(2));
    check_caps(&r, &["F1:-z", "F2:top", "F3:top"], area);
    assert_eq!(r["displaced_contacts"], 0);
    assert!(r["contact_bound_mm2"].is_null());
    assert_eq!(r["singular_span_vertices"].as_array().unwrap().len(), 2);
    assert_eq!(r["gauss_order_range"][1], 12);
    assert!(r["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap().contains("Stress is undefined")));
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn height_steps_retain_the_displacements_and_all_named_faces() {
    let result = cap_study("tests/regressions/plane_partition/rod_tangent.json", &["F2:start", "F6:start"], &["F2:top", "F6:top"], 70.5);
    let r = result.unwrap();
    let area = std::f64::consts::PI * (75_f64.powi(2) - 44_f64.powi(2) + 55_f64.powi(2) - 36_f64.powi(2));
    check_caps(&r, &["F2:start", "F6:start", "F2:top", "F6:top"], area);
    assert_eq!(r["displaced_contacts"], 4);
    assert_ne!(r["contact_bound_mm2"].as_str().unwrap(), "0");
    assert!(r["singular_span_vertices"].as_array().unwrap().is_empty());
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn closing_sketch_angles_keep_displacement_on_the_rail_and_stress_beside_it() {
    for name in ["rail_0", "twins_17", "biarc_17"] {
        let path = format!("tests/regressions/plane_partition/guided/{name}.json");
        let (_dir, mut s) = cap_session(&path, &["F2:start"], &["F2:top"], 13.5, 0.);
        let result = s.execute("solve.run", &json!({})).unwrap();
        let reply = &result["steps"][0]["summary"];
        assert_eq!(reply["construction"], "tangent_rail");
        assert_eq!(reply["volume_solver"], "parents");
        assert_eq!(reply["displaced_contacts"], 0);
        assert!(reply["gauss_order_range"][1].as_u64().unwrap() >= 16);
        assert!(reply["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap().contains("tangent rail")));
        assert!(!reply["singular_span_rails"].as_array().unwrap().is_empty());
        assert_eq!(reply["profile_bound_mm"].is_null(), name.ends_with("_0"));
        let mut line = |field, pts| {
            let data = s.execute("results.path", &json!({"step":"Axial","field":field,"points":pts,"samples":5})).unwrap();
            assert_eq!(data["evaluation"], "native_iga");
            data["values"].as_array().unwrap().clone()
        };
        let axis = [[0., 0., 0.], [0., 0., 12.]];
        let stress = line("stress_zz", axis);
        assert_eq!(stress.len(), 5);
        assert!(stress.iter().all(Value::is_null), "{name} {stress:?}");
        for (i, u) in line("displacement_z", axis).iter().enumerate() {
            assert!((u.as_f64().unwrap() + 3. * i as f64 / 210000.).abs() < 1e-10, "{name} {i} {u}");
        }
        if name == "rail_0" {
            let radial = line("stress_zz", [[0., 0., 6.], [1., 0., 6.]]);
            assert!(radial[0].is_null());
            for v in &radial[1..] {
                assert!((v.as_f64().unwrap() + 1.).abs() < 1e-5, "{radial:?}");
            }
        }
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn interior_tangent_keeps_named_faces_and_distinguishes_radius_from_tip_motion() {
    for name in ["crest_0", "crest_17"] {
        let path = format!("tests/regressions/plane_partition/guided/{name}.json");
        let r = cap_study(&path, &["F2:start"], &["F3:top"], 20.25).unwrap();
        assert_eq!(r["construction"], "column_transition");
        assert_eq!(r["volume_solver"], "parents");
        let area = std::f64::consts::PI * (8_f64.powi(2) - 3_f64.powi(2));
        check_faces(&r, &["F2:start", "F3:top"], area);
        let contacts = r["sketch_contacts"].as_array().unwrap();
        assert_eq!(contacts.len(), 9);
        let guides: Vec<_> = contacts.iter().filter(|g| g["guide"].is_string()).collect();
        assert_eq!(guides.len(), 1);
        let guide = guides[0];
        assert_eq!(guide["line"], "feature-2/sketch-1/e4");
        assert_eq!(guide["guide"], "feature-2/sketch-1/padGuide");
        assert_eq!(r["singular_span_vertices"].as_array().unwrap().len(), 2);
        assert!(r["contact_bound_mm2"].is_null());
        assert_eq!(r["displaced_contacts"], 0);
        let adjusted = name == "crest_17";
        assert_eq!(guide["line_operation"], "feature-2");
        assert_eq!(guide["disk_operation"], "feature-3");
        let observations = r["guide_supports"].as_array().unwrap();
        assert_eq!(observations.len(), 1);
        let supports = &observations[0];
        assert_eq!(supports["state"], "measured");
        assert_eq!(supports["line_faces"], json!(["F2:side:e4"]));
        assert_eq!(supports["cylinder_faces"], json!(["F3:side"]));
        // Independent STEP read of the rebuilt plane and cylinder in mm.
        let expected = if adjusted { 2.1801489147321718e-7 } else { 0. };
        for gap in supports["clearance_mm"].as_array().unwrap() {
            assert!((gap.as_f64().unwrap() - expected).abs() < 1e-11);
        }
        let limit = supports["limit_mm"].as_f64().unwrap();
        assert!(supports["line_error_mm"].as_f64().unwrap() < limit);
        assert!(supports["cylinder_error_mm"].as_f64().unwrap() < limit);
        assert_eq!(guide["exact"], !adjusted);
        assert_eq!(guide["radius_bound_mm"].is_string(), adjusted);
        assert_eq!(r["profile_bound_mm"].is_string(), adjusted);
        assert_eq!(r["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap().contains("radius_bound_mm")), adjusted);
    }
}

#[test]
#[ignore = "heavy: cargo xtask test --heavy (monthly heavy run)"]
fn material_guide_follows_coplanar_aliases_and_split_cylinders_without_changing_face_sets() {
    let path = "tests/regressions/plane_partition/guided/link3flat.json";
    let fixed = ["F1:bottom", "F4:bottom", "F7:bottom"];
    let top = ["F1:top", "F4:top", "F7:top"];
    let r = cap_study(path, &fixed, &top, 47.25).unwrap();
    let area = 3. * std::f64::consts::PI * (27_f64.powi(2) - 12.42_f64.powi(2));
    check_faces(&r, &[fixed, top].concat(), area);
    let observations = r["guide_supports"].as_array().unwrap();
    assert_eq!(observations.len(), 8);
    let mut aliases = 0;
    let mut fragments = 0;
    for row in observations {
        assert_eq!(row["state"], "measured");
        if row["line_origin"].as_str().unwrap().starts_with("F6:") {
            aliases += 1;
            let name = row["line_origin"].as_str().unwrap().replacen("F6:", "F3:", 1);
            assert_eq!(row["line_faces"], json!([name]));
        }
        if row["cylinder_origin"] == "F4:side" {
            fragments += 1;
            let history = row["cylinder_faces"].as_array().unwrap();
            assert_eq!(history.len(), 2);
            assert!(history.iter().all(|face| face.as_str().unwrap().starts_with("F4:side#")));
        }
        assert!(row["clearance_mm"].as_array().unwrap().iter().all(|z| z.as_f64().unwrap().abs() < 1e-10));
    }
    assert_eq!((aliases, fragments), (4, 4));
}
