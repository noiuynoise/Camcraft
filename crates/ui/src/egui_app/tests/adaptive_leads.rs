//! 2D Adaptive's Lead in / Lead out tab carries the two arc leads, off by
//! default; 2D Offset, which shares the pane, has neither. Provenance: our
//! own page law; asserted structurally (labels; no pixels).

use super::*;
use camcraft_app::operation::{KindInfo, OpType};

use super::super::adaptive_leads_page::{LEAD_IN, LEAD_OUT};

fn leads_of(ty: OpType, on: bool) -> Harness<'static, ShellUi> {
    let kind = KindInfo::ALL.iter().position(|k| k.ty == ty).unwrap_or(usize::MAX);
    let mut harness = shell_harness();
    let cur = harness.state().state.op_ui.params.clone();
    harness.state_mut().state.op_ui.params = crate::operations::retype(&cur, kind);
    if let OpParams::Adaptive2D { links, .. } = &mut harness.state_mut().state.op_ui.params {
        assert!(!links.approach.arc_xy && !links.approach.arc_out, "a new operation asks no arc lead");
        (links.approach.arc_xy, links.approach.arc_out) = (on, on);
    }
    harness.state_mut().state.op_tab = super::super::op_tabs::SEC_LEADS;
    harness.run();
    harness
}

#[test]
fn the_adaptive_leads_tab_offers_both_arc_leads() {
    let off = leads_of(OpType::Adaptive2D, false);
    for title in [LEAD_IN, LEAD_OUT] {
        assert_eq!(off.query_all_by_label(title).count(), 1, "{title}");
    }
    assert_eq!(off.query_all_by_label("Vertical radius").count(), 0, "an off lead hides its numbers");
    let on = leads_of(OpType::Adaptive2D, true);
    for row in ["Arc radius", "Arc sweep", "Vertical radius"] {
        assert_eq!(on.query_all_by_label(row).count(), 2, "{row}: its own for the way in and the way out");
    }
}

#[test]
fn the_offset_twin_has_no_arc_leads() {
    let harness = leads_of(OpType::Offset2D, true);
    for title in [LEAD_IN, LEAD_OUT] {
        assert_eq!(harness.query_all_by_label(title).count(), 0, "{title}");
    }
}
