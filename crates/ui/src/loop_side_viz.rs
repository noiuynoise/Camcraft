//! The side of each picked loop of a 2D Adaptive in the viewport: arrows on
//! the loop into the side that is cleared, drawn as the arrows of an open
//! boundary are (`boundary_viz`). The app reads them off the area law and
//! keeps them by their input (`operation::loop_side_arrows`), so a still
//! frame only projects them; loops that the law refuses have no arrow.
//!
//! Provenance: our own display design; no vendor material consulted.

use camcraft_app::model;
use camcraft_app::operation::{self, OpParams, SrcRef};

use crate::boundary_viz::{Mark, MarkKind, draft_z, push_arrow};
use crate::egui_app::colorvision::palette_of;
use crate::state::State;

/// The arrow's part of its loop's length, and its limits in mm.
const ARROW_PART: f64 = 0.03;
const ARROW_MM: (f64, f64) = (1.5, 12.0);

/// The arrows of the open operation's picks (empty on every other kind).
#[must_use]
pub fn loop_side_marks(state: &State, aspect: f64) -> Vec<Mark> {
    let mut out = Vec::new();
    if state.op_ui.name.is_empty() || state.op_ui.src_kind != 2 || !matches!(state.op_ui.params, OpParams::Adaptive2D { .. }) {
        return out;
    }
    let setup = model::find_by_name(&state.world, &state.op_ui.name)
        .and_then(|e| model::operation_of(&state.world, &e))
        .and_then(|op| op.setup);
    let src = SrcRef::Selection(state.op_ui.geo.clone());
    let arrows = operation::loop_side_arrows(&state.world, setup.as_deref(), &src, &state.op_ui.params);
    if arrows.is_empty() {
        return out;
    }
    let Some(z) = draft_z(state) else { return out };
    let mvp = state.cam.mvp(aspect);
    let rgb = palette_of(&state.world).bound_include;
    for a in &arrows {
        let l = (a.loop_len * ARROW_PART).clamp(ARROW_MM.0, ARROW_MM.1);
        push_arrow(&mut out, &mvp, a.at, a.into, z, l, rgb);
    }
    debug_assert!(out.iter().all(|m| m.kind == MarkKind::Side));
    out
}
