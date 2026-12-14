//! Seam-map step 7: MCP refuses a 2D Adaptive on the Steered method that asks
//! for an option the Steered plan does not read, at edit time, with the text
//! generate uses; a plain Steered is accepted; 3D Pocket refuses Steered.
//!
//! Gate map: covers app::mcp (add_operation, edit_operation) and
//! app::operation (steered_refusal). Provenance: our own pins.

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
fn a_plain_steered_edit_is_accepted() {
    let mut c = Client::new();
    let name = c.add("2D Adaptive", json!({}));
    c.ok("edit_operation", json!({ "name": name, "params": { "method": "steered" } }));
}

#[test]
fn steered_with_rest_or_corner_relief_is_refused_at_edit_time() {
    let mut c = Client::new();
    let name = c.add("2D Adaptive", json!({}));
    let (err, why) = c.call("edit_operation", json!({ "name": name, "params": { "method": "steered", "corner_relief": { "kind": "dogbone" } } }));
    assert!(err, "refused: {why}");
    let why = why.as_str().expect("text");
    assert!(why.contains("the Steered method does not read corner relief") && why.contains("Spiral"), "{why}");
    let (err, why) = c.call("edit_operation", json!({ "name": name, "params": { "method": "steered", "rest": { "source": "previous_operations" } } }));
    assert!(err, "refused: {why}");
    let why = why.as_str().expect("text");
    assert!(why.contains("the Steered method does not read rest machining"), "{why}");
}

#[test]
fn a_3d_pocket_patched_to_steered_is_refused_at_edit_time() {
    let mut c = Client::new();
    let name = c.add("3D Pocket", json!({}));
    let (err, why) = c.call("edit_operation", json!({ "name": name, "params": { "method": "steered" } }));
    assert!(err, "refused: {why}");
    assert!(why.as_str().is_some_and(|w| w.contains("2D Adaptive only")), "{why}");
}
