use fieldcraft_model::{Model, Procedure, Step};
use serde_json::{from_value, json, to_value};

#[test]
fn old_steps_keep_their_encoding_and_alternative_methods_round_trip() {
    let old = Step::new("Load", Procedure::Static {});
    let original = to_value(&old).unwrap();
    assert!(original.get("method").is_none());
    assert_eq!(from_value::<Step>(original.clone()).unwrap(), old);
    for method in [json!({"type":"grid","cell_size":0.002,"degree":2}), json!({"type":"iga","spacing":0.004,"resolve":"steps"})] {
        let mut data = original.clone();
        data["method"] = method;
        let step: Step = from_value(data.clone()).unwrap();
        assert_eq!(to_value(&step).unwrap(), data);
        assert!(Model::default().add_step(step, None).is_ok());
    }
    for method in [json!({"type":"unknown"}), json!({"type":"iga","spacing":-1}), json!({"type":"grid","resolve":"steps"})] {
        let mut data = original.clone();
        data["method"] = method;
        if let Ok(step) = from_value::<Step>(data) {
            assert!(Model::default().add_step(step, None).is_err());
        }
    }
}
