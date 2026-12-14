//! The arc leads of 2D Adaptive from outside the planner: the warning for
//! the leads that did not fit reaches `verify` over MCP with its counts and
//! the places, and holds nothing; the settings go into the project file
//! whole, and a file that sets none of them has none of their keys.
//! Provenance: our own MCP contract and file format.
//! Gate map: covers app::mcp::job, app::project (approach).

use camcraft_app::commands::{AddTool, CreateOperation, History, SetStock};
use camcraft_app::links::Approach;
use camcraft_app::mcp::Server;
use camcraft_app::operation::{OpParams, OpType, SrcRef, seed_params};
use camcraft_app::schema::Location;
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;
use camcraft_app::world::new_world;
use camcraft_app::{model, project};
use flecs_ecs::prelude::World;
use serde_json::{Value, json};

const TOOL: &str = "EM-1000-4FL";

fn call(s: &mut Server, name: &str, args: Value) -> Value {
    let msg = json!({ "jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": { "name": name, "arguments": args } });
    let Some(reply) = s.handle(&msg) else { panic!("{name}: no answer") };
    assert_ne!(reply["result"]["isError"], json!(true), "{name}: {reply}");
    reply["result"]["structuredContent"].clone()
}

/// The findings of `verify` of one 2D Adaptive on the stock's own pocket,
/// with lead arcs of `radius` in and out, and the whole job as text.
fn findings(radius: f64) -> (Vec<Value>, String) {
    let mut s = Server::new();
    call(&mut s, "set_stock", json!({ "box": { "dx": 60.0, "dy": 50.0, "dz": 10.0 } }));
    call(&mut s, "add_tool", json!({ "catalog": TOOL }));
    let approach = json!({ "arc_xy": true, "arc_radius": radius, "arc_out": true, "arc_out_radius": radius });
    call(&mut s, "add_operation", json!({ "kind": "2D Adaptive", "tool": TOOL, "name": "A1", "params": {
        "top_z": { "reference": "fixed", "offset": 10.0 }, "bottom_z": { "reference": "fixed", "offset": 6.0 },
        "links": { "approach": approach }
    } }));
    let made = call(&mut s, "generate", json!({}));
    let v = call(&mut s, "verify", json!({}));
    let of = v["findings"].as_array().cloned().unwrap_or_default();
    (of, format!("{made}{v}{}", call(&mut s, "get_job", json!({}))))
}

#[test]
fn the_straight_lead_warning_reaches_mcp_with_count_and_places() {
    // No arc of 15 mm stands beside the walls of this pocket everywhere.
    let (found, text) = findings(15.0);
    let Some(w) = found.iter().find(|f| f["kind"] == json!("lead_straight")) else { panic!("{found:?}") };
    assert_eq!((&w["blocks_post"], &w["op"]), (&json!(false), &json!("A1")), "{w}");
    let said = w["message"].as_str().unwrap_or_default();
    assert!(said.contains("leads a level had no room for the horizontal arc and are straight"), "{said}");
    assert!(text.contains("no room for the horizontal arc at ") && text.contains("out ("), "the places are in the notes");
}

fn with_leads(a: Option<Approach>) -> World {
    let world = new_world();
    let mut h = History::default();
    let Ok(stock) = SetStock::new(&world, StockShape::Box { dx: 60.0, dy: 50.0, dz: 10.0 }, Location::default()) else { panic!("stock") };
    h.execute(&world, stock);
    let Some((_, tool)) = catalog().into_iter().find(|(n, _)| *n == TOOL) else { panic!("catalog") };
    let Ok(add) = AddTool::new(&world, TOOL, tool) else { panic!("tool") };
    h.execute(&world, add);
    let mut params = seed_params(OpType::Adaptive2D.ordinal());
    let OpParams::Adaptive2D { links, .. } = &mut params else { panic!("2D Adaptive") };
    if let Some(a) = a {
        links.approach = a;
    }
    let Ok(op) = CreateOperation::new(&world, "A1", TOOL, SrcRef::Stock, params) else { panic!("op") };
    h.execute(&world, op);
    world
}

fn approach_of(world: &World) -> Approach {
    let Some(e) = model::find_by_name(world, "A1") else { panic!("op") };
    let Some(op) = model::operation_of(world, &e) else { panic!("operation") };
    let OpParams::Adaptive2D { links, .. } = op.params else { panic!("2D Adaptive") };
    links.approach
}

#[test]
fn the_lead_settings_round_trip_whole() {
    // 0 is a setting of its own for the vertical radius: no vertical arc.
    for (rise, out_rise) in [(Some(1.5), Some(0.75)), (Some(0.0), None), (None, Some(0.0))] {
        let a = Approach { arc_xy: true, arc_radius: 2.5, arc_sweep: 60.0, arc_rise: rise, arc_out: true, arc_out_radius: 1.25, arc_out_sweep: 45.0, arc_out_rise: out_rise, ..Approach::DEFAULT };
        let Ok(text) = project::save_text(&with_leads(Some(a))) else { panic!("save") };
        let back = new_world();
        assert!(project::open(&back, &text).is_ok(), "open");
        assert_eq!(approach_of(&back), a);
        assert_eq!(project::save_text(&back).ok(), Some(text), "byte-identical");
    }
}

#[test]
fn a_file_without_leads_has_no_key_of_theirs() {
    let Ok(text) = project::save_text(&with_leads(None)) else { panic!("save") };
    for key in ["arc_xy", "arc_rise", "arc_out", "arc_out_radius", "arc_out_sweep", "arc_out_rise"] {
        assert!(!text.contains(&format!("\"{key}\"")), "{key}");
    }
    let back = new_world();
    assert!(project::open(&back, &text).is_ok(), "open");
    assert_eq!(approach_of(&back), Approach::DEFAULT);
    assert_eq!(project::save_text(&back).ok(), Some(text), "byte-identical");
}
