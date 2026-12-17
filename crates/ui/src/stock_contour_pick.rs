//! The Geometry tab's stock contour pick: armed on a 2D Adaptive, a click on
//! a face or an edge in the viewport adds the outline of the stock that is
//! left (rest machining). A plain click takes the one run or face as a
//! contour of its own, Shift takes the whole loop through an edge, Ctrl adds
//! a run to the last contour or takes one out. Each landed edit is one
//! undoable `EditOperationParams` built on the STORED operation, so the page
//! draft is never committed by a pick; a page with unapplied edits refuses
//! the pick by name.
//!
//! Provenance: our own viewport pick, as `hole_pick`; no vendor material.

use camcraft_app::model;
use camcraft_app::operation::{self, AdaptiveLoops, FeatureSel, GeoSel, OpParams, StockContour, StockSide};

use crate::egui_app::op_tabs::SEC_GEO;
use crate::interact::Mods;
use crate::state::{CommandKind, State, UiTarget};

pub const PICK_CONTOUR: &str = "Pick stock contour";
pub const STOP_PICKING: &str = "Stop picking stock contour";

/// Does this draft keep a stock contour that a pick can edit?
#[must_use]
pub fn takes(params: &OpParams) -> bool {
    matches!(params, OpParams::Adaptive2D { .. } | OpParams::SteeredAdaptive2D { .. } | OpParams::Adaptive3D { .. })
}

/// Arm the pick; every other viewport collector stands down.
pub fn arm(state: &mut State) {
    crate::pick_collectors::activate(state, crate::pick_collectors::Collector::StockContour);
    state.op_ui.stock_pick = true;
    *state.status = "Picking the stock contour: click a loop's edge or a face in the viewport (Shift: the whole loop; Ctrl: add a run or take one out)".into();
}

pub fn disarm(state: &mut State) {
    state.op_ui.stock_pick = false;
}

pub fn toggle(state: &mut State) {
    if state.op_ui.stock_pick {
        disarm(state);
        *state.status = "Stopped picking the stock contour".into();
    } else {
        arm(state);
    }
}

/// Whether viewport clicks route to the stock contour pick now.
#[must_use]
pub fn collecting(state: &State) -> bool {
    state.op_ui.stock_pick
        && takes(&state.op_ui.params)
        && !state.op_ui.name.is_empty()
        && state.panels_open.properties
        && state.properties_shown
        && state.section_shown(SEC_GEO)
        && state.pane_target() == UiTarget::Operation(state.op_ui.name.clone())
}

fn stored(state: &State, name: &str) -> Option<(camcraft_app::schema::Operation, AdaptiveLoops)> {
    let op = model::find_by_name(&state.world, name).and_then(|e| model::operation_of(&state.world, &e))?;
    let (OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. } | OpParams::Adaptive3D { loops, .. }) = &op.params else { return None };
    let loops = loops.clone();
    Some((op, loops))
}

/// Queue one undoable edit of the stored operation's loops. `false` where
/// the operation is gone or is not a 2D Adaptive.
pub(crate) fn edit(state: &mut State, name: &str, f: impl FnOnce(&mut AdaptiveLoops)) -> bool {
    let Some((op, mut loops)) = stored(state, name) else { return false };
    f(&mut loops);
    let mut params = op.params;
    if let OpParams::Adaptive2D { loops: slot, .. } | OpParams::SteeredAdaptive2D { loops: slot, .. } | OpParams::Adaptive3D { loops: slot, .. } = &mut params {
        *slot = loops;
    }
    state.pending.push_back(CommandKind::EditOperationParams { name: name.to_owned(), params });
    true
}

/// The picked contours drop the setup-stock choice: a list that holds both
/// would read as their union, which no row of the page says.
fn without_outline(loops: &mut AdaptiveLoops) {
    loops.stock_contour.retain(|c| matches!(c, StockContour::Picked { .. }));
}

/// One viewport click while the pick collects.
pub(crate) fn take(state: &mut State, pick: GeoSel, mods: Mods) {
    let name = state.op_ui.name.clone();
    let Some((op, loops)) = stored(state, &name) else {
        state.refuse_drop(format!("no 2D Adaptive named '{name}'"));
        return;
    };
    if op.params != state.op_ui.params {
        state.refuse_drop("2D Adaptive: the page has edits that are not applied - Apply them (or close the page to drop them) before you pick the stock contour".into());
        return;
    }
    if matches!(pick.feature, FeatureSel::Vertex(_)) {
        state.refuse_drop("a point bounds nothing - a stock contour takes faces and edges".into());
        return;
    }
    let what = camcraft_app::pick::geo_label(&state.world, &pick);
    let held = loops.picked().position(|(picks, _)| picks.contains(&pick));
    let (act, said) = match (held, mods.command) {
        (Some(i), true) => (Act::RemoveRun(i), "taken out of its contour"),
        (None, true) => (Act::AddRun, "added to the last contour"),
        (Some(i), false) => (Act::RemoveContour(i), "removed with its contour"),
        (None, false) => (Act::AddContour(if mods.shift { loop_of(state, op.setup.as_deref(), &pick) } else { vec![pick.clone()] }), "added"),
    };
    let ok = edit(state, &name, |l| {
        without_outline(l);
        match act {
            Act::RemoveRun(i) => remove_run(l, i, &pick),
            Act::AddRun => match l.stock_contour.last_mut() {
                Some(StockContour::Picked { picks, .. }) => picks.push(pick.clone()),
                _ => l.stock_contour.push(StockContour::Picked { picks: vec![pick.clone()], side: StockSide::Left }),
            },
            Act::RemoveContour(i) => remove_contour(l, i),
            Act::AddContour(picks) => l.stock_contour.push(StockContour::Picked { picks, side: StockSide::Left }),
        }
    });
    if ok {
        *state.status = format!("Stock contour: {what} {said}");
    }
}

enum Act {
    AddContour(Vec<GeoSel>),
    AddRun,
    RemoveRun(usize),
    RemoveContour(usize),
}

/// The whole loop through an edge pick, or the pick alone where there is none.
fn loop_of(state: &State, setup: Option<&str>, pick: &GeoSel) -> Vec<GeoSel> {
    match pick.feature {
        FeatureSel::Chain(_) => operation::extend_to_loop_in(&state.world, setup, std::slice::from_ref(pick)).unwrap_or_else(|_| vec![pick.clone()]),
        _ => vec![pick.clone()],
    }
}

/// The index among all contours of the `n`th picked one.
fn nth_picked(l: &AdaptiveLoops, n: usize) -> Option<usize> {
    l.stock_contour.iter().enumerate().filter(|(_, c)| matches!(c, StockContour::Picked { .. })).nth(n).map(|(i, _)| i)
}

pub(crate) fn remove_contour(l: &mut AdaptiveLoops, n: usize) {
    if let Some(i) = nth_picked(l, n) {
        l.stock_contour.remove(i);
    }
}

fn remove_run(l: &mut AdaptiveLoops, n: usize, pick: &GeoSel) {
    let Some(i) = nth_picked(l, n) else { return };
    let empty = match &mut l.stock_contour[i] {
        StockContour::Picked { picks, .. } => {
            picks.retain(|g| g != pick);
            picks.is_empty()
        }
        StockContour::StockOutline => false,
    };
    if empty {
        l.stock_contour.remove(i);
    }
}

/// Flip the stock side of the `n`th picked contour.
pub(crate) fn flip_side(l: &mut AdaptiveLoops, n: usize) {
    if let Some(i) = nth_picked(l, n)
        && let StockContour::Picked { side, .. } = &mut l.stock_contour[i]
    {
        *side = side.flipped();
    }
}

/// Close the stock editor when the page stops showing it.
pub(crate) fn keep_armed_only_here(state: &mut State) {
    if state.op_ui.stock_pick && (!state.section_shown(SEC_GEO) || !takes(&state.op_ui.params)) {
        disarm(state);
    }
}
