//! The machined side of a 2D Adaptive's picked loops on the Geometry tab:
//! an Inside / Outside toggle on each pick, and the stock contour that the
//! Outside loops are cleared out to. A side belongs to the pick, so each
//! click is a command of its own, as adding and removing a pick is.
//!
//! Provenance: our own page over `camcraft_app::operation::AdaptiveLoops`
//! (`docs/decisions/adaptive-loop-side.md`); no vendor material consulted.

use egui::Ui;

use camcraft_app::model;
use camcraft_app::operation::{self, AdaptiveLoops, FeatureSel, GeoSel, LoopSide, OpParams, StockContour};

use crate::state::{CommandKind, State};

use super::layout::{consequence_wide, prop_row, small_button};

/// The stock contour choices, in the combo's order.
pub(crate) const STOCK_CONTOUR_NAMES: [&str; 2] = ["Not chosen", "Setup stock outline"];

/// What the page says while the setup stock is only assumed.
pub(crate) const STOCK_ASSUMED: &str =
    "No stock contour is chosen: the setup stock is assumed. Choose 'Setup stock outline' to confirm it.";

fn loops_of(state: &State) -> Option<&AdaptiveLoops> {
    match &state.op_ui.params {
        OpParams::Adaptive2D { loops, .. } => Some(loops),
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

/// The "Stock contour" row, while some loop is Outside.
pub(super) fn stock_contour_row(ui: &mut Ui, state: &mut State, target: &str) {
    let Some(loops) = loops_of(state).filter(|l| l.any_outside()) else { return };
    let (was, assumed) = (usize::from(!loops.stock_contour.is_empty()), loops.setup_stock_assumed());
    let mut idx = was;
    prop_row(ui, "Stock contour", |ui| {
        super::fields::combo(ui, "adaptive_stock_contour", &mut idx, &STOCK_CONTOUR_NAMES);
    });
    if assumed {
        consequence_wide(ui, STOCK_ASSUMED);
    }
    if idx == was {
        return;
    }
    // The committed parameters, so a page draft is not applied with it.
    let live = model::find_by_name(&state.world, target).and_then(|e| model::operation_of(&state.world, &e));
    if let Some(mut params) = live.map(|op| op.params)
        && let OpParams::Adaptive2D { loops, .. } = &mut params
    {
        loops.stock_contour = if idx == 0 { Vec::new() } else { vec![StockContour::StockOutline] };
        state.pending.push_back(CommandKind::EditOperationParams { name: target.to_owned(), params });
    }
}
