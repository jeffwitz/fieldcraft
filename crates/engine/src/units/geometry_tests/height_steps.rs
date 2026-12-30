//! Exercise the identical named designs on both sides of the opt-in switch.
use super::{Value, design, json};
use std::path::Path;

fn cap_study(history: &str, fixed: &[&str], loaded: &[&str], spacing: f64) -> Result<Value, String> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../SolidCraftTrivariate").join(history);
    let source: Value = serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap();
    let (_dir, mut s) = design(source["script"]["commands"].clone());
    for (name, faces) in [("Fix", fixed), ("End", loaded)] {
        let selection: Vec<_> = faces.iter().map(|face| json!({"body":"Body1","face":face})).collect();
        s.execute("model.set.create", &json!({"name":name,"geometry":selection})).unwrap();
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
    s.execute("mesh.iga", &json!({"step":"Axial","spacing":spacing,"resolve":"native_uniform"})).unwrap();
    let result = s.execute("solve.run", &json!({})).map_err(|e| e.to_string())?;
    Ok(result["steps"][0]["summary"].clone())
}

fn check_caps(r: &Value, faces: &[&str], area: f64) {
    assert_eq!(r["construction"], "column_transition");
    assert_eq!(r["volume_solver"], "parents");
    assert!(r["profile_bound_mm"].is_null());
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
    if !cfg!(feature = "review-height-steps") {
        let why = result.expect_err("unrequested experimental path");
        assert!(why.contains("curved_skeleton_span_budget_exceeded") && !why.contains("Height review"), "{why}");
        return;
    }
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
    if !cfg!(feature = "review-height-steps") {
        let why = result.expect_err("unrequested experimental path");
        assert!(why.contains("acute material corner exceeds the regular section angle limit") && !why.contains("Height review"), "{why}");
        return;
    }
    let r = result.unwrap();
    let area = std::f64::consts::PI * (75_f64.powi(2) - 44_f64.powi(2) + 55_f64.powi(2) - 36_f64.powi(2));
    check_caps(&r, &["F2:start", "F6:start", "F2:top", "F6:top"], area);
    assert_eq!(r["displaced_contacts"], 4);
    assert_ne!(r["contact_bound_mm2"].as_str().unwrap(), "0");
    assert!(r["singular_span_vertices"].as_array().unwrap().is_empty());
}
