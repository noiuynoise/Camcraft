//! The machined side of a 2D Adaptive's picked loops on the Geometry tab:
//! an Inside / Outside toggle on each pick (the stock contour that the
//! Outside loops are cleared out to is `stock_contour_section`). A side belongs to the pick, so each
//! click is a command of its own, as adding and removing a pick is.
//!
//! Provenance: our own page over `camcraft_app::operation::AdaptiveLoops`
//! (`docs/decisions/adaptive-loop-side.md`); no vendor material consulted.

use egui::Ui;

use camcraft_app::model;
use camcraft_app::operation::{self, AdaptiveLoops, FeatureSel, GeoSel, LoopSide, OpParams};

use crate::state::{CommandKind, State};

use super::layout::small_button;

fn loops_of(state: &State) -> Option<&AdaptiveLoops> {
    match &state.op_ui.params {
        OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. } => Some(loops),
        _ => None,
    }
}

const fn side_name(side: LoopSide) -> &'static str {
    match side {
        LoopSide::Inside => "Inside",
        LoopSide::Outside => "Outside",
    }
}

/// The toggle of one picked loop: it shows the machined side, and a click
/// takes the other one. Nothing on a kind or a pick that has no side.
pub(super) fn flip_button(ui: &mut Ui, state: &mut State, target: &str, sel: &GeoSel) {
    if matches!(sel.feature, FeatureSel::Vertex(_)) {
        return;
    }
    let Some(side) = loops_of(state).map(|l| l.side_of(sel)) else { return };
    let tip = match side {
        LoopSide::Inside => "Inside of this loop is machined. Click to machine the stock outside it.",
        LoopSide::Outside => "Outside of this loop is machined, out to the stock contour. Click to machine its inside.",
    };
    if small_button(ui, side_name(side)).on_hover_text(tip).clicked() {
        flip(state, target, sel);
    }
}

/// Queue the other side for the whole loop that `sel` is of: the open runs
/// that close one loop together take one side.
fn flip(state: &mut State, target: &str, sel: &GeoSel) {
    let Some(mut loops) = loops_of(state).cloned() else { return };
    let to = loops.side_of(sel).flipped();
    let setup = model::find_by_name(&state.world, target)
        .and_then(|e| model::operation_of(&state.world, &e))
        .and_then(|op| op.setup);
    for mate in operation::loop_mates(&state.world, setup.as_deref(), &state.op_ui.geo, sel) {
        loops.set_side(&mate, to);
    }
    state.pending.push_back(CommandKind::SetLoopSides {
        name: target.to_owned(),
        items: state.op_ui.geo.clone(),
        sides: loops.sides,
    });
}
