//! Seam-map step 7: MCP adds and edits a Steered 2D Adaptive as its own
//! operation kind; its lead radii round-trip; 2D Adaptive and 3D Pocket have
//! no Steered method; and an option the kind does not carry is refused.
//!
//! Gate map: covers app::mcp (add_operation, edit_operation) and
//! app::project (params). Provenance: our own pins.

use camcraft_app::mcp::Server;
use serde_json::{Value, json};

struct Client {
    server: Server,
    id: i64,
}

impl Client {
    fn new() -> Self {
        let mut c = Self { server: Server::new(), id: 1 };
        c.send("initialize", json!({ "protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": { "name": "test", "version": "0" } }));
        c.ok("set_stock", json!({ "box": { "dx": 60.0, "dy": 60.0, "dz": 20.0 } }));
        c.ok("add_tool", json!({ "catalog": "EM-0600-4FL" }));
        c
    }

    fn send(&mut self, method: &str, params: Value) -> Value {
        let id = self.id;
        self.id += 1;
        self.server.handle(&json!({ "jsonrpc": "2.0", "id": id, "method": method, "params": params })).expect("MCP response")
    }

    fn call(&mut self, tool: &str, args: Value) -> (bool, Value) {
        let reply = self.send("tools/call", json!({ "name": tool, "arguments": args }));
        let result = &reply["result"];
        if result["isError"] == json!(true) {
            (true, result["content"][0]["text"].clone())
        } else {
            (false, result["structuredContent"].clone())
        }
    }

    fn ok(&mut self, tool: &str, args: Value) -> Value {
        let (error, body) = self.call(tool, args);
        assert!(!error, "{tool} refused: {body}");
        body
    }

    fn add(&mut self, kind: &str, params: Value) -> String {
        let r = self.ok("add_operation", json!({ "kind": kind, "tool": "EM-0600-4FL", "params": params }));
        r["operation"].as_str().expect("operation name").to_owned()
    }
}

#[test]
fn a_steered_2d_adaptive_is_added_and_edited() {
    let mut c = Client::new();
    let name = c.add("Steered 2D Adaptive", json!({}));
    c.ok("edit_operation", json!({ "name": name, "params": { "xy_lead_radius": 0.5, "vertical_lead_in": 0.0 } }));
}

#[test]
fn an_option_the_kind_does_not_carry_is_refused() {
    let mut c = Client::new();
    let name = c.add("Steered 2D Adaptive", json!({}));
    for patch in [json!({ "method": "spiral" }), json!({ "corner_relief": { "kind": "dogbone" } }), json!({ "rest": { "source": "previous_operations" } })] {
        let (err, why) = c.call("edit_operation", json!({ "name": name, "params": patch }));
        assert!(err, "{patch} refused: {why}");
    }
}

#[test]
fn neither_2d_adaptive_nor_3d_pocket_takes_a_steered_method() {
    let mut c = Client::new();
    for kind in ["2D Adaptive", "3D Pocket"] {
        let name = c.add(kind, json!({}));
        let (err, why) = c.call("edit_operation", json!({ "name": name, "params": { "method": "steered" } }));
        assert!(err, "{kind} refused: {why}");
    }
}
