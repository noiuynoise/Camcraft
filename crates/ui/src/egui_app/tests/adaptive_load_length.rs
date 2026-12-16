//! 2D Adaptive's Passes tab enters the optimal load as a length (the
//! radial width ae, in the document's unit) instead of a percent of the
//! tool diameter, and stores it as that width (`AdaptiveTune::load_width`).
//! Provenance: our own keyboard tests over the shipping numeric field.

use super::super::dialog_tests::{face, opened, page};
use super::super::load_field::{OPTIMAL_LOAD_LABEL, OPTIMAL_LOAD_LENGTH_LABEL};
use super::*;
use camcraft_app::operation::{KindInfo, OpType};
use egui::accesskit::Role;

fn width(st: &State) -> Option<f64> {
    match st.op_ui.params {
        OpParams::Adaptive2D { tune, .. } => tune.load_width,
        _ => panic!("2D Adaptive parameters"),
    }
}

fn row<'a>(h: &'a Harness<'static, State>) -> egui_kittest::Node<'a> {
    let bounds = h.get_by_role_and_label(Role::Label, OPTIMAL_LOAD_LENGTH_LABEL).rect();
    h.query_all_by_role(Role::SpinButton)
        .find(|n| (n.rect().center().y - bounds.center().y).abs() < 3.0)
        .expect("load field on the labelled row")
}

/// A 2D Adaptive page on its Passes tab, in `unit`.
fn passes(unit: Unit) -> Harness<'static, State> {
    let ty = KindInfo::ALL.iter().position(|k| k.ty == OpType::Adaptive2D).expect("2D Adaptive kind");
    let mut state = opened(crate::operations::retype(&face(), ty));
    state.pending.push_back(CommandKind::SetUnits(unit));
    state.drain_actions();
    state.op_tab = super::super::op_tabs::SEC_PASSES;
    let mut h = page(state);
    h.run();
    h
}

#[test]
fn the_adaptive_load_is_a_length_not_a_percent() {
    let h = passes(Unit::Millimeters);
    assert_eq!(h.query_all_by_label(OPTIMAL_LOAD_LENGTH_LABEL).count(), 1, "the length row");
    assert_eq!(h.query_all_by_label(OPTIMAL_LOAD_LABEL).count(), 0, "no percent row");
}

#[test]
fn a_typed_length_is_stored_as_the_width() {
    for (unit, text, mm) in [(Unit::Millimeters, "1", 1.0), (Unit::Inches, "0.04", 1.016)] {
        let mut h = passes(unit);
        assert_eq!(width(h.state()), None, "a new operation keeps the ratio until edited");
        row(&h).click();
        h.run();
        row(&h).type_text(text);
        h.run_steps(2);
        h.key_press(Key::Enter);
        h.run_steps(2);
        let got = width(h.state());
        assert!(got.is_some_and(|w| (w - mm).abs() < 1e-9), "{text:?} in {unit:?} stores {mm} mm, got {got:?}");
    }
}
