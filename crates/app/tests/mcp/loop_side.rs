//! The machined side of a 2D Adaptive's picked loops and its stock contour
//! over MCP: `set_operation_geometry` takes a side for each pick,
//! `get_operation_geometry` says it, `edit_operation` sets the contour.
//! Provenance: our own tool surface.
//!
//! Gate map: covers app::mcp (pick, edit_params, kind_fields).

use super::Client;
use serde_json::{Value, json};

fn job(tag: &str) -> (Client, Value, std::path::PathBuf) {
    let dir = super::tmp_dir(tag);
    let stl = dir.join("box.stl");
    super::write_box_stl(&stl);
    let mut c = Client::new();
    c.ok("import_model", json!({ "path": stl.display().to_string(), "name": "box" }));
    c.ok("set_stock", json!({ "box": { "dx": 60.0, "dy": 60.0, "dz": 15.0 } }));
    c.ok("add_tool", json!({ "catalog": "EM-0600-4FL" }));
    c.ok("add_operation", json!({ "kind": "2D Adaptive", "tool": "EM-0600-4FL", "name": "A1" }));
    let faces = c.ok("list_features", json!({ "model": "box", "kinds": ["faces"] }));
    let top = faces["faces"]
        .as_array()
        .and_then(|fs| fs.iter().find(|f| f["normal"][2].as_f64().is_some_and(|z| z > 0.99)))
        .unwrap_or_else(|| panic!("no top face: {faces}"))["id"]
        .clone();
    (c, top, dir)
}

#[test]
fn a_pick_takes_a_side_and_the_view_says_it() {
    let (mut c, top, dir) = job("loop-side");
    let pick = |side: Value| json!({ "operation": "A1", "picks": [{ "model": "box", "id": top, "side": side }] });
    let seen = c.ok("set_operation_geometry", pick(json!("outside")));
    assert_eq!(seen["source"]["picks"][0]["side"], json!("outside"), "{seen}");
    assert_eq!(seen["stock_contour"], json!([]), "{seen}");
    let seen = c.ok("get_operation_geometry", json!({ "operation": "A1" }));
    assert_eq!(seen["source"]["picks"][0]["side"], json!("outside"), "{seen}");
    c.ok("edit_operation", json!({ "name": "A1", "params": { "stock_contour": ["stock_outline"] } }));
    let seen = c.ok("get_operation_geometry", json!({ "operation": "A1" }));
    assert_eq!(seen["stock_contour"], json!(["stock_outline"]), "{seen}");
    // `[]` takes the choice back, and an unknown contour is refused.
    c.ok("edit_operation", json!({ "name": "A1", "params": { "stock_contour": [] } }));
    let (err, why) = c.call("edit_operation", json!({ "name": "A1", "params": { "stock_contour": ["area"] } }));
    assert!(err && why.to_string().contains("stock_outline"), "{why}");
    // An unstated side, a null and "inside" are the default.
    for side in [json!("inside"), Value::Null] {
        let seen = c.ok("set_operation_geometry", pick(side));
        assert_eq!(seen["source"]["picks"][0]["side"], json!("inside"), "{seen}");
    }
    let params = c.ok("get_job", json!({}))["operations"][0]["params"].clone();
    assert!(params.is_object() && !params.to_string().contains("loop_sides"), "Inside leaves no row: {params}");
    // The words of a 2D Contour chain are refused by name.
    for (key, value) in [("side", json!("left")), ("reverse", json!(true))] {
        let mut a = pick(Value::Null);
        a["picks"][0][key] = value;
        let (err, why) = c.call("set_operation_geometry", a);
        assert!(err && why.to_string().contains("2D Adaptive loop"), "{key}: {why}");
    }
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn another_kind_refuses_a_side_on_a_face() {
    let (mut c, top, dir) = job("loop-side-kind");
    c.ok("add_operation", json!({ "kind": "2D Pocket", "tool": "EM-0600-4FL", "name": "P1" }));
    let picks = json!([{ "model": "box", "id": top, "side": "outside" }]);
    let (err, why) = c.call("set_operation_geometry", json!({ "operation": "P1", "picks": picks }));
    assert!(err, "{why}");
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn discovery_lists_the_optional_fields() {
    let mut c = Client::new();
    let kinds = c.ok("list_operation_types", json!({})).to_string();
    for key in ["loop_sides", "stock_contour", "stock_outline"] {
        assert!(kinds.contains(key), "{key} is not listed");
    }
}

/// The roughing test (#8 of its feedback): `add_operation` on a whole
/// model with `loop_sides` was made, then refused at generate because a
/// row names no pick. Both adaptive kinds now take the rows' loops as
/// their picks, as `set_operation_geometry` with a side would.
#[test]
fn loop_sides_on_a_whole_model_mean_the_same_to_both_adaptive_kinds() {
    let (mut c, top, dir) = job("loop-side-whole");
    let id = top.as_str().unwrap_or_default().to_owned();
    let raw = u64::from_str_radix(id.trim_start_matches("face:0x"), 16).unwrap_or_else(|_| panic!("face id: {id}"));
    let row = json!([{ "pick": { "entity": "box", "feature": { "face": { "id": raw } } }, "side": "outside" }]);
    for (kind, name) in [("adaptive2_d", "W2"), ("steered_adaptive2d", "S2")] {
        let params = json!({ "stepdown": 5.0, "entry": "plunge", "loop_sides": row.clone() });
        c.ok("add_operation", json!({ "kind": kind, "tool": "EM-0600-4FL", "name": name, "source": "box", "params": params }));
        let seen = c.ok("get_operation_geometry", json!({ "operation": name }));
        assert_eq!(seen["source"]["picks"][0]["side"], json!("outside"), "{kind}: {seen}");
        assert_eq!(seen["source"]["picks"].as_array().map(Vec::len), Some(1), "{kind}: {seen}");
        let (err, made) = c.call("generate", json!({ "name": name }));
        assert!(!err, "{kind}: {made}");
    }
    let _ = std::fs::remove_dir_all(dir);
}
