//! The stock contour of a 2D Adaptive over MCP: `edit_operation` sets
//! `params.stock_contour` from picks `{model, id, side}`, `get_operation_geometry`
//! says each contour and why one cannot work, and a wrong id is refused by
//! name at the edit.
//! Provenance: our own tool surface.
//!
//! Gate map: covers app::mcp (stock_contour_tool, edit, pick).

use super::Client;
use serde_json::{Value, json};

const DXF: &str = "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n\
    0\nLWPOLYLINE\n8\nstock\n90\n4\n70\n1\n10\n-23\n20\n-23\n10\n23\n20\n-23\n10\n23\n20\n23\n10\n-23\n20\n23\n\
    0\nLWPOLYLINE\n8\nline\n90\n2\n70\n0\n10\n-30\n20\n24\n10\n30\n20\n24\n0\nENDSEC\n0\nEOF\n";

fn job(tag: &str) -> (Client, Value, Value, std::path::PathBuf) {
    let dir = super::tmp_dir(tag);
    let (stl, dxf) = (dir.join("box.stl"), dir.join("lines.dxf"));
    super::write_box_stl(&stl);
    std::fs::write(&dxf, DXF).expect("write dxf");
    let mut c = Client::new();
    c.ok("import_model", json!({ "path": stl.display().to_string(), "name": "box" }));
    c.ok("import_dxf", json!({ "path": dxf.display().to_string(), "name": "lines" }));
    c.ok("set_stock", json!({ "box": { "dx": 80.0, "dy": 80.0, "dz": 15.0 } }));
    c.ok("add_tool", json!({ "catalog": "EM-1000-4FL" }));
    c.ok("add_operation", json!({ "kind": "2D Adaptive", "tool": "EM-1000-4FL", "name": "A1" }));
    let faces = c.ok("list_features", json!({ "model": "box", "kinds": ["faces"] }));
    let top = faces["faces"].as_array().and_then(|fs| fs.iter().find(|f| f["normal"][2].as_f64().is_some_and(|z| z > 0.99))).expect("top")["id"].clone();
    let chains = c.ok("list_features", json!({ "model": "lines" }));
    let id = |closed: bool| chains["chains"].as_array().and_then(|cs| cs.iter().find(|x| x["closed"] == json!(closed))).expect("chain")["id"].clone();
    let (closed, open) = (id(true), id(false));
    c.ok("set_operation_geometry", json!({ "operation": "A1", "picks": [{ "model": "box", "id": top, "side": "outside" }] }));
    (c, closed, open, dir)
}

#[test]
fn contours_are_set_listed_flipped_and_cleared_by_the_same_words() {
    let (mut c, closed, open, dir) = job("stock-contour");
    // The default says nothing about a contour.
    let seen = c.ok("get_operation_geometry", json!({ "operation": "A1" }));
    assert_eq!(seen["stock_contour"], json!([]), "{seen}");

    let edit = |c: &mut Client, list: Value| c.call("edit_operation", json!({ "name": "A1", "params": { "stock_contour": list } }));
    let (err, why) = edit(&mut c, json!([{ "model": "lines", "id": closed }, { "model": "lines", "id": open, "side": "right" }]));
    assert!(!err, "{why}");
    let seen = c.ok("get_operation_geometry", json!({ "operation": "A1" }));
    let rows = seen["stock_contour"].as_array().expect("rows");
    assert_eq!(rows.len(), 2, "{seen}");
    assert_eq!(rows[0]["picks"][0]["model"], json!("lines"), "{seen}");
    assert_eq!((rows[0]["side"].clone(), rows[0]["open_chain"].clone()), (json!("left"), json!(false)), "{seen}");
    assert_eq!((rows[1]["side"].clone(), rows[1]["open_chain"].clone()), (json!("right"), json!(true)), "{seen}");

    // A flip is the same words with the other side; the file keeps the picks.
    let (err, why) = edit(&mut c, json!([{ "model": "lines", "id": open, "side": "left" }]));
    assert!(!err, "{why}");
    let seen = c.ok("get_operation_geometry", json!({ "operation": "A1" }));
    assert_eq!(seen["stock_contour"][0]["side"], json!("left"), "{seen}");
    let params = c.ok("get_job", json!({}))["operations"][0]["params"].to_string();
    assert!(params.contains("picked"), "{params}");

    // The word of the setup stock stays, and `[]` takes the choice back.
    let (err, why) = edit(&mut c, json!(["stock_outline"]));
    assert!(!err, "{why}");
    assert_eq!(c.ok("get_operation_geometry", json!({ "operation": "A1" }))["stock_contour"], json!(["stock_outline"]));
    let (err, why) = edit(&mut c, json!([]));
    assert!(!err, "{why}");
    assert_eq!(c.ok("get_operation_geometry", json!({ "operation": "A1" }))["stock_contour"], json!([]));
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn a_wrong_id_and_a_wrong_key_are_refused_by_name() {
    let (mut c, closed, _, dir) = job("stock-contour-refused");
    let edit = |c: &mut Client, list: Value| c.call("edit_operation", json!({ "name": "A1", "params": { "stock_contour": list } }));
    let (err, why) = edit(&mut c, json!([{ "model": "lines", "id": "sketch_chain:00000000000000000000000000000007" }]));
    assert!(err && why.to_string().contains("no longer in DXF profile"), "{why}");
    let (err, why) = edit(&mut c, json!([{ "model": "nowhere", "id": closed }]));
    assert!(err, "{why}");
    let (err, why) = edit(&mut c, json!([{ "model": "lines", "id": closed, "sid": "left" }]));
    assert!(err && why.to_string().contains("sid"), "{why}");
    let (err, why) = edit(&mut c, json!([{ "model": "lines", "id": closed, "side": "up" }]));
    assert!(err && why.to_string().contains("left"), "{why}");
    let seen = c.ok("get_operation_geometry", json!({ "operation": "A1" }));
    assert_eq!(seen["stock_contour"], json!([]), "a refused edit changes nothing: {seen}");
    let _ = std::fs::remove_dir_all(dir);
}
