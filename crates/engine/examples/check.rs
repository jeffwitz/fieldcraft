use fieldcraft_engine::Session;
use serde_json::{Value, json};

fn open(history: &str) -> Result<(Session, f64), Box<dyn std::error::Error>> {
    let script: Value = serde_json::from_str(&std::fs::read_to_string(history)?)?;
    let dir = std::env::temp_dir().join(format!("fc-check-{}", std::process::id()));
    std::fs::create_dir(&dir)?;
    let path = dir.join("input.sc");
    std::fs::write(&path, fieldcraft_geometry::script_design(&script["script"].to_string())?)?;
    let mut s = Session::default();
    s.execute("geometry.open", &json!({"path": path}))?;
    std::fs::remove_file(&path)?;
    std::fs::remove_dir(dir)?;
    let d = s.design.as_deref().unwrap().bodies[0].size()?;
    Ok((s, d))
}
fn model(s: &mut Session, clamp: &[&str], load: &[&str], e: f64, nu: f64) -> Result<(), Box<dyn std::error::Error>> {
    let b = "Body1";
    let set = |f: &[&str]| f.iter().map(|x| json!({"body": b, "face": x})).collect::<Vec<_>>();
    s.run_script(&json!([
        {"command": "model.set.create", "params": {"name": "Part", "geometry": [{"body": b}]}},
        {"command": "model.set.create", "params": {"name": "Clamped", "geometry": set(clamp)}},
        {"command": "model.set.create", "params": {"name": "Loaded", "geometry": set(load)}},
        {"command": "model.material.create", "params": {"name": "M", "elastic": {"type": "isotropic", "young": e, "poisson": nu}}},
        {"command": "model.section.create", "params": {"name": "Solid", "set": "Part", "material": "M", "kind": {"type": "solid"}}},
        {"command": "model.boundary_condition.create", "params": {"name": "Clamp", "type": "fixed", "target": {"set": "Clamped"}}},
        {"command": "model.load.create", "params": {"name": "P", "type": "pressure", "set": "Loaded", "magnitude": 1.0}},
        {"command": "model.step.create", "params": {"name": "S", "procedure": {"type": "static"}, "boundary_conditions": ["Clamp"], "loads": ["P"]}}
    ]))?;
    Ok(())
}
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let a: Vec<_> = std::env::args().skip(1).collect();
    let (mut s, _) = open(a.get(1).ok_or("expected all HISTORY or pick HISTORY FACES LOAD")?)?;
    match a[0].as_str() {
        "all" => {
            for size in [6., 3.] {
                let r = s.execute("mesh.hex.native", &json!({"size":size}))?;
                assert!(r["elements"].as_u64().unwrap() > 0 && r["boundary_faces"].as_u64().unwrap() > 0);
                println!("{size} {r}");
            }
        }
        "pick" if a.len() == 4 => {
            let clamp: Vec<_> = a[2].split(',').collect();
            model(&mut s, &clamp, &[&a[3]], 70000., 0.33)?;
            for mode in ["uniform", "clamps"] {
                let r = s.execute("solve.static.iga", &json!({"step":"S","spacing":6.,"resolve":mode}))?;
                assert!(r["strain_energy"].as_f64().unwrap() > 0.);
                for name in &clamp {
                    assert!(r["reactions"].as_array().unwrap().iter().any(|f| f["face"] == *name));
                }
                println!("{mode} {} {}", r["unknowns"], r["strain_energy"]);
            }
        }
        _ => return Err("expected all HISTORY or pick HISTORY FACES LOAD".into()),
    }
    Ok(())
}
