//! One model of one design, solved by the meshed solver, the grid and the spline volumes:
//! only the solve's line differs. `fem_and_iga <history.json> <out-dir> <mesh size> <spacing>
//! <loaded feature,…>`; the clamp is the bottom of feature 1, the load 1 MPa on the upward
//! horizontal faces the listed features own.
use std::time::Instant;

use fieldcraft_engine::Session;
use serde_json::{Value, json};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let script: Value = serde_json::from_str(&std::fs::read_to_string(&a[0])?)?;
    let (size, spacing): (f64, f64) = (a[2].parse()?, a[3].parse()?);
    let loaded: Vec<String> = a[4].split(',').map(|n| format!("F{n}:")).collect();
    let resolve = a.get(5).map_or("uniform", String::as_str);
    let design = format!("{}/part.sc", a[1]);
    std::fs::write(&design, fieldcraft_geometry::script_design(&script["script"].to_string())?)?;
    let mut s = Session::default();
    s.execute("geometry.open", &json!({"path": design}))?;
    let shape = s.design.as_deref().unwrap().bodies[0].clone();
    let body = shape.name.clone();
    let (mut clamp, mut load) = (vec![], vec![]);
    for face in shape.faces() {
        let mesh = shape.tessellate(0.05)?;
        let tag = shape.faces().iter().position(|f| f.name == face.name).unwrap() as u32;
        let z: Vec<f64> = mesh
            .triangles
            .iter()
            .zip(&mesh.tri_face)
            .filter(|(_, t)| **t == tag)
            .flat_map(|(t, _)| t.map(|i| f64::from(mesh.positions[i as usize][2])))
            .collect();
        let flat = z.iter().all(|v| (v - z[0]).abs() < 1e-6);
        eprintln!("{} {}", face.name, if flat { format!("z = {}", z[0]) } else { String::new() });
        let at = json!({"body": body, "face": face.name});
        if flat && z[0].abs() < 1e-6 {
            clamp.push(at);
        } else if flat && loaded.iter().any(|f| face.name.starts_with(f.as_str())) {
            load.push(at);
        }
    }
    s.run_script(&json!([
        {"command": "model.set.create", "params": {"name": "all", "geometry": [{"body": body}]}},
        {"command": "model.set.create", "params": {"name": "bottom", "geometry": clamp}},
        {"command": "model.set.create", "params": {"name": "loaded", "geometry": load}},
        {"command": "model.material.create", "params": {"name": "Steel", "elastic": {"type": "isotropic", "young": 210000, "poisson": 0.3}}},
        {"command": "model.section.create", "params": {"name": "Solid", "set": "all", "material": "Steel", "kind": {"type": "solid"}}},
        {"command": "model.boundary_condition.create", "params": {"name": "Clamp", "type": "fixed", "target": {"set": "bottom"}}},
        {"command": "model.load.create", "params": {"name": "Press", "type": "pressure", "set": "loaded", "magnitude": 1.0}},
        {"command": "model.step.create", "params": {"name": "Load", "procedure": {"type": "static"}, "boundary_conditions": ["Clamp"], "loads": ["Press"]}}
    ]))?;
    let at = json!([[14.0, 10.0, 5.0], [14.0, 10.0, 4.0], [15.0, 10.0, 7.0], [16.0, 10.0, 4.0], [12.75, 10.0, 2.5]]);
    let runs = [
        ("iga_uniform", vec![("solve.static.iga", json!({"step": "Load", "spacing": spacing, "at": at}))]),
        ("iga", vec![("solve.static.iga", json!({"step": "Load", "spacing": spacing, "resolve": resolve, "at": at}))]),
        ("grid", vec![("solve.static.grid", json!({"step": "Load", "at": at}))]),
        ("fem", vec![("mesh.tet.generate", json!({"size": size, "order": "quadratic"})), ("solve.static", json!({"step": "Load"}))]),
    ];
    let scale = 2000.0;
    for (name, commands) in runs {
        for (id, params) in commands {
            let t = Instant::now();
            match s.execute(id, &params) {
                Ok(r) if id.starts_with("solve") => {
                    println!("{name} {id} {:.1} s", t.elapsed().as_secs_f64());
                    for k in [
                        "volumes",
                        "unknowns",
                        "dofs",
                        "samples",
                        "max_displacement",
                        "max_von_mises",
                        "applied_total",
                        "reaction_total",
                        "volume",
                        "strain_energy",
                        "warnings",
                        "points",
                    ] {
                        if let Some(v) = r.get(k) {
                            println!("  {k} {v}");
                        }
                    }
                }
                Ok(_) => println!("{name} {id} {:.1} s", t.elapsed().as_secs_f64()),
                Err(e) => println!("{name} {id} REFUSED {e}"),
            }
        }
        for (id, params) in [
            ("results.contour", json!({"step": "Load", "field": "von_mises", "range": {"min": 0, "max": 1.0}})),
            ("results.deformed", json!({"step": "Load", "scale": scale})),
            ("results.reactions", json!({"step": "Load"})),
            ("solve.probe", json!({"step": "Load", "at": at})),
            ("results.export.csv", json!({"step": "Load", "what": "reactions", "path": format!("{}/{name}.csv", a[1])})),
            (
                "view.image.save",
                json!({"path": format!("{}/{name}.png", a[1]), "size": [1200, 800], "camera": {"yaw": -60, "pitch": 48, "distance": 45, "target": [10, 10, 7]}}),
            ),
        ] {
            match s.execute(id, &params) {
                Ok(r) => println!("  {id} ok {}", r.to_string().chars().take(if id == "solve.probe" { 6000 } else { 200 }).collect::<String>()),
                Err(e) => println!("  {id} REFUSED {e}"),
            }
        }
    }
    // The same model in another material, by a force, then what is not solved yet.
    s.execute("model.material.create", &json!({"name": "Alu", "elastic": {"type": "isotropic", "young": 70000, "poisson": 0.33}}))?;
    println!(
        "section {:?}",
        s.execute("model.section.edit", &json!({"name": "Solid", "set": "all", "material": "Alu", "kind": {"type": "solid"}}))
            .map(|_| "Alu")
            .map_err(|e| e.to_string())
    );
    s.run_script(&json!([
        {"command": "model.load.create", "params": {"name": "Push", "type": "force", "target": {"set": "loaded"}, "vector": [30, 0, -100]}},
        {"command": "model.step.create", "params": {"name": "Alu", "procedure": {"type": "static"}, "boundary_conditions": ["Clamp"], "loads": ["Push"]}},
        {"command": "model.set.create", "params": {"name": "side", "geometry": [{"body": body, "face": "F1:-x"}]}},
        {"command": "model.boundary_condition.create", "params": {"name": "Side", "type": "fixed", "target": {"set": "side"}}},
        {"command": "model.step.create", "params": {"name": "Wall", "procedure": {"type": "static"}, "boundary_conditions": ["Side"], "loads": ["Press"]}}
    ]))?;
    for (id, params) in [
        ("solve.static.iga", json!({"step": "Alu", "spacing": spacing, "resolve": resolve})),
        ("solve.static", json!({"step": "Alu"})),
        ("solve.static.iga", json!({"step": "Wall"})),
    ] {
        match s.execute(id, &params) {
            Ok(r) => println!("{id} {params}: {} {} {} {}", r["strain_energy"], r["max_displacement"], r["applied_total"], r["reaction_total"]),
            Err(e) => println!("{id} {params}: REFUSED {e}"),
        }
    }
    // The same points of both, the mesh made fine round the loaded faces.
    let fine: f64 = a.get(6).map_or(Ok(size), |v| v.parse())?;
    let near_faces: Vec<Value> =
        shape.faces().iter().filter(|f| ["F2:", "F3:"].iter().any(|p| f.name.starts_with(p))).map(|f| json!(f.name)).collect();
    for face in &near_faces {
        println!(
            "seed {:?}",
            s.execute("mesh.seed.face", &json!({"faces": [{"body": body, "face": face}], "size": fine})).map_err(|e| e.to_string()).map(|_| ())
        );
    }
    s.execute("mesh.tet.generate", &json!({"size": 4.0, "order": "quadratic"}))?;
    for step in ["Load", "Alu"] {
        match s.execute("solve.static", &json!({"step": step})) {
            Ok(r) => println!("{step} FEM {}", r["dofs"]),
            Err(e) => {
                println!("{step} FEM {e}");
                continue;
            }
        }
        let near = json!([
            [13.5, 10, 5],
            [10, 13.5, 5],
            [6.5, 10, 5],
            [10, 6.5, 5],
            [12.75, 10, 5],
            [7.25, 10, 5],
            [10, 12.75, 5],
            [12.75, 10, 2.5],
            [13.5, 10, 3],
            [15, 10, 8],
            [17, 10, 5]
        ]);
        let fem = s.execute("solve.probe", &json!({"step": step, "at": near}))?;
        let nodes = fem["nodes"].as_array().unwrap().clone();
        let at: Vec<Value> = nodes.iter().map(|n| n["xyz"].clone()).collect();
        for (id, more) in [("solve.static.iga", json!({"spacing": spacing, "resolve": "steps"}))] {
            let mut p = more;
            p["step"] = json!(step);
            p["at"] = json!(at);
            match s.execute(id, &p) {
                Ok(r) => {
                    println!("{step} {id} unknowns {} U {}", r["unknowns"], r["strain_energy"]);
                    for (n, q) in nodes.iter().zip(r["points"].as_array().unwrap()) {
                        println!("P {} | {} | {} | {} {}", n["xyz"], n["displacement"], q["displacement"], n["von_mises"], q["von_mises"]);
                    }
                }
                Err(e) => println!("{step} {id} REFUSED {e}"),
            }
        }
    }
    Ok(())
}
