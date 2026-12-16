//! The machined side of a 2D Adaptive's picks on the MCP geometry tools: the
//! word of a pick, and the side of each pick in the view.
//! Provenance: our own MCP surface; no vendor material.

use serde_json::{Value, json};

use crate::operation::{ChainSide, GeoSel, LoopSide, OpParams};

/// The machined side of a 2D Adaptive pick: the stock side of an open chain
/// and a direction are 2D Contour words.
pub(super) fn loop_side_of((side, reverse): (Option<ChainSide>, bool)) -> Result<LoopSide, String> {
    match side {
        _ if reverse => Err("\"reverse\" applies to 2D Contour only: a 2D Adaptive loop has a side, not a direction".into()),
        None | Some(ChainSide::Inside) => Ok(LoopSide::Inside),
        Some(ChainSide::Outside) => Ok(LoopSide::Outside),
        Some(s) => Err(format!("a 2D Adaptive loop is machined \"inside\" or \"outside\", not \"{}\"", s.word())),
    }
}

/// The machined side of each pick, on the rows of a 2D Adaptive.
pub(super) fn sided_view(params: &OpParams, items: &[GeoSel], mut rows: Vec<Value>) -> Vec<Value> {
    if let OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. } = params {
        for (row, pick) in rows.iter_mut().zip(items) {
            row["side"] = json!(loops.side_of(pick).word());
        }
    }
    rows
}
