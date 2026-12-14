//! The stock contour of a 2D Adaptive over MCP: `edit_operation` takes it as
//! `params.stock_contour`, a list of `"stock_outline"` and picks
//! `{"model", "id", "side"}` (the ids `list_features` prints; `side` is
//! "left" or "right", looking along an open chain, and matters only there).
//! `get_operation_geometry` says each contour and why one cannot work.
//! Provenance: our own tool surface; no vendor material consulted.

use super::pick::{feature_id, pick_on, req_pick_target};
use super::tools::req_str;
use crate::operation::{self, AdaptiveLoops, OpParams, StockContour, StockSide};
use crate::project;
use crate::script::Env;

use flecs_ecs::prelude::World;
use serde_json::{Value, json};

/// The patch with each `{model, id, side}` (or `{picks: [{model, id}], side}`)
/// contour in the project's shape.
pub(super) fn friendly(env: &Env, patch: &Value) -> Result<Value, String> {
    let mut out = patch.clone();
    let Some(Value::Array(list)) = out.get_mut("stock_contour") else { return Ok(out) };
    for entry in list.iter_mut() {
        let Value::Object(m) = entry else { continue };
        if !["model", "id", "picks"].iter().any(|k| m.contains_key(*k)) {
            continue;
        }
        if let Some(k) = m.keys().find(|k| !["model", "id", "picks", "side"].contains(&k.as_str())) {
            return Err(format!("a stock contour has \"model\" and \"id\" (or \"picks\") and \"side\" only, not \"{k}\""));
        }
        let rows: Vec<Value> = match m.get("picks") {
            Some(Value::Array(rows)) if !m.contains_key("id") => rows.clone(),
            Some(_) => return Err("a stock contour is \"picks\" or one \"model\" and \"id\", not both".into()),
            None => vec![json!({ "model": req_str(m, "model")?, "id": req_str(m, "id")? })],
        };
        let picks = rows.iter().map(|r| pick_on(env, r, req_pick_target)).collect::<Result<Vec<_>, _>>()?;
        let side = match m.get("side") {
            None | Some(Value::Null) => StockSide::Left,
            Some(Value::String(s)) if s == "left" => StockSide::Left,
            Some(Value::String(s)) if s == "right" => StockSide::Right,
            Some(other) => return Err(format!("a stock side is \"left\" or \"right\", got {other}")),
        };
        *entry = project::stock_contour_json(&StockContour::Picked { picks, side });
    }
    Ok(out)
}

/// The contours as `get_operation_geometry` lists them, each with its status.
pub(super) fn view(w: &World, setup: Option<&str>, params: &OpParams, loops: &AdaptiveLoops) -> Value {
    let rows = operation::stock_contour_rows(w, setup, params);
    let mut seen = rows.iter();
    loops
        .stock_contour
        .iter()
        .map(|c| match c {
            StockContour::StockOutline => json!(c.key()),
            StockContour::Picked { picks, side } => {
                let row = seen.next();
                json!({
                    "picks": picks.iter().map(|g| json!({ "model": g.entity, "id": feature_id(&g.feature), "name": crate::pick::geo_label(w, g) })).collect::<Vec<_>>(),
                    "side": side.word(),
                    "open_chain": row.is_some_and(|r| r.open),
                    "refusal": row.and_then(|r| r.refusal.clone()),
                })
            }
        })
        .collect()
}
