//! The side of each picked loop of a 2D Adaptive in the viewport: arrows on
//! the loop into the side that is cleared, drawn as the arrows of an open
//! boundary are (`boundary_viz`). The app reads them off the area law and
//! keeps them by their input (`operation::loop_side_arrows`), so a still
//! frame only projects them; loops that the law refuses have no arrow.
//! Each arrow stands at the height of its own loop's picks, so a loop picked
//! low on the part is marked where it is, not on the top plane.
//!
//! Provenance: our own display design; no vendor material consulted.

use camcraft_app::model;
use camcraft_app::operation::{self, OpParams, SrcRef};

use crate::boundary_viz::{Mark, MarkKind, draft_z, push_arrow, push_mark};
use crate::egui_app::colorvision::palette_of;
use crate::state::State;

/// The arrow's part of its loop's length, and its limits in mm.
const ARROW_PART: f64 = 0.03;
const ARROW_MM: (f64, f64) = (1.5, 12.0);
/// The stroke width of a stock contour's outline.
const CONTOUR_WIDTH: f32 = 3.0;

/// The arrows of the open operation's picks and the outlines of its picked
/// stock contours (empty on every other kind).
#[must_use]
pub fn loop_side_marks(state: &State, aspect: f64) -> Vec<Mark> {
    let mut out = Vec::new();
    if state.op_ui.name.is_empty() || state.op_ui.src_kind != 2 || !matches!(state.op_ui.params, OpParams::Adaptive2D { .. } | OpParams::SteeredAdaptive2D { .. }) {
        return out;
    }
    let setup = model::find_by_name(&state.world, &state.op_ui.name)
        .and_then(|e| model::operation_of(&state.world, &e))
        .and_then(|op| op.setup);
    let src = SrcRef::Selection(state.op_ui.geo.clone());
    let arrows = operation::loop_side_arrows(&state.world, setup.as_deref(), &src, &state.op_ui.params);
    let contours = operation::stock_contour_rows(&state.world, setup.as_deref(), &state.op_ui.params);
    if arrows.is_empty() && contours.is_empty() {
        return out;
    }
    let plane = draft_z(state);
    let mvp = state.cam.mvp(aspect);
    let palette = palette_of(&state.session_prefs);
    // Each arrow stands at its own loop's height (the picked edges), not
    // on the operation's top plane; the region plane is the fallback.
    for a in &arrows {
        let Some(z) = a.z.or(plane) else { continue };
        let l = (a.loop_len * ARROW_PART).clamp(ARROW_MM.0, ARROW_MM.1);
        push_arrow(&mut out, &mvp, a.at, a.into, z, l, palette.bound_include);
    }
    let Some(z) = plane else { return out };
    // The stock contours in the open-boundary colour, told apart from the
    // machined loops' arrows by colour and by being closed outlines.
    let like = Mark { a: [0.0; 2], b: [0.0; 2], rgb: palette.bound_open, width: CONTOUR_WIDTH, kind: MarkKind::Side };
    for ring in contours.iter().flat_map(|r| &r.outlines) {
        for (k, a) in ring.iter().enumerate() {
            let b = ring[(k + 1) % ring.len()];
            push_mark(&mut out, &mvp, [a.x, a.y, z], [b.x, b.y, z], like);
        }
    }
    debug_assert!(out.iter().all(|m| m.kind == MarkKind::Side));
    out
}
