//! The "Stock contour" section of a 2D Adaptive's Geometry tab: the choice
//! of the stock that is left (the setup stock's outline, or contours that
//! the user picks), the pick button, the list of picked contours with a
//! remove button and, for an open chain, the stock side. Each edit is one
//! command, so each is one undo step.
//!
//! Provenance: our own page over `camcraft_app::operation::AdaptiveLoops`
//! (`docs/decisions/adaptive-stock-contour.md`); no vendor material.

use egui::Ui;

use camcraft_app::model;
use camcraft_app::operation::{self, OpParams, StockContour, StockContourRow, StockSide};

use crate::state::State;
use crate::stock_contour_pick::{PICK_CONTOUR, STOP_PICKING};

use super::layout::{consequence_wide, hint, prop_row, small_button};
use super::pick_button::pick_button;

/// The stock contour choices, in the combo's order.
pub(crate) const STOCK_CONTOUR_NAMES: [&str; 3] = ["Not chosen", "Setup stock outline", "Selected contours"];

/// What the page says while the setup stock is only assumed.
pub(crate) const STOCK_ASSUMED: &str =
    "No stock contour is chosen: the setup stock is assumed. Choose 'Setup stock outline' to confirm it.";

/// What the page says while the stock is the user's selection.
pub(crate) const STOCK_DECLARED: &str =
    "The stock is declared by you: the plan and the stock checks read these contours, not the setup stock. Make sure they match the metal on the machine.";

/// The side button of an open chain: the side that is stock.
const fn side_label(side: StockSide) -> &'static str {
    match side {
        StockSide::Left => "Stock on the left",
        StockSide::Right => "Stock on the right",
    }
}

/// Is the section shown for this draft? Only where it changes the plan: a
/// loop is Outside, or the stock was chosen. 3D Adaptive always reads its
/// stock contour, so its section is always shown.
fn shown(state: &State) -> bool {
    matches!(&state.op_ui.params, OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. } if loops.any_outside() || !loops.stock_contour.is_empty())
        || matches!(&state.op_ui.params, OpParams::Adaptive3D { .. })
        || state.op_ui.stock_pick
}

/// The "Stock contour" rows, while some loop is Outside or a contour is chosen.
pub(super) fn section(ui: &mut Ui, state: &mut State, target: &str) {
    crate::stock_contour_pick::keep_armed_only_here(state);
    let (OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. } | OpParams::Adaptive3D { loops, .. }) = &state.op_ui.params else { return };
    if !shown(state) {
        return;
    }
    let loops = loops.clone();
    let picked = loops.stock_declared();
    let armed = state.op_ui.stock_pick;
    let was = if picked || armed {
        2
    } else {
        usize::from(!loops.stock_contour.is_empty())
    };
    let mut idx = was;
    prop_row(ui, "Stock contour", |ui| {
        super::fields::combo(ui, "adaptive_stock_contour", &mut idx, &STOCK_CONTOUR_NAMES);
    });
    if loops.setup_stock_assumed() && !armed {
        consequence_wide(ui, STOCK_ASSUMED);
    }
    if idx != was {
        choose(state, target, idx);
    }
    if idx != 2 {
        return;
    }
    let label = if state.op_ui.stock_pick { STOP_PICKING } else { PICK_CONTOUR };
    let help = "click a loop's edge or a face in the viewport to add the outline of the stock that is left; Shift takes the whole loop, Ctrl adds a run to the last contour or takes one out - one undo step each";
    if pick_button(ui, state.op_ui.stock_pick, label).on_hover_text(help).clicked() {
        crate::stock_contour_pick::toggle(state);
    }
    if state.op_ui.stock_pick && !picked {
        hint(ui, "click the edge of the stock that is left, or a face");
    }
    if picked {
        list(ui, state, target);
        consequence_wide(ui, STOCK_DECLARED);
    }
}

/// The combo's answer: the two words are commands, "Selected contours" arms the pick.
fn choose(state: &mut State, target: &str, idx: usize) {
    if idx == 2 {
        crate::stock_contour_pick::arm(state);
        return;
    }
    crate::stock_contour_pick::disarm(state);
    crate::stock_contour_pick::edit(state, target, |l| {
        l.stock_contour = if idx == 0 { Vec::new() } else { vec![StockContour::StockOutline] };
    });
}

/// One line for each picked contour: its name, the stock side of an open
/// chain, a remove button, and the refusal under it where it cannot work.
fn list(ui: &mut Ui, state: &mut State, target: &str) {
    let setup = model::find_by_name(&state.world, target)
        .and_then(|e| model::operation_of(&state.world, &e))
        .and_then(|op| op.setup);
    let rows = operation::stock_contour_rows(&state.world, setup.as_deref(), &state.op_ui.params);
    let sides: Vec<StockSide> = match &state.op_ui.params {
        OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. } | OpParams::Adaptive3D { loops, .. } => loops.picked().map(|(_, s)| s).collect(),
        _ => Vec::new(),
    };
    for (i, (row, side)) in rows.iter().zip(sides).enumerate() {
        draw_row(ui, state, target, i, row, side);
    }
}

fn draw_row(ui: &mut Ui, state: &mut State, target: &str, i: usize, row: &StockContourRow, side: StockSide) {
    // The name has a line to itself (cut with "..." where it is long) and the
    // buttons stand under it: a wrapped row would push the panel wider than its
    // column and leave a blank band under the list.
    ui.add(egui::Label::new(&row.label).truncate());
    ui.horizontal(|ui| {
        if row.open {
            let tip = "this open chain is closed along its end tangents to the stock outline; click to take the stock from its other side";
            if small_button(ui, side_label(side)).on_hover_text(tip).clicked() {
                crate::stock_contour_pick::edit(state, target, |l| crate::stock_contour_pick::flip_side(l, i));
            }
        }
        if small_button(ui, "Remove").on_hover_text("take this contour out of the stock").clicked() {
            crate::stock_contour_pick::edit(state, target, |l| crate::stock_contour_pick::remove_contour(l, i));
        }
    });
    if let Some(why) = &row.refusal {
        consequence_wide(ui, why);
    }
}
