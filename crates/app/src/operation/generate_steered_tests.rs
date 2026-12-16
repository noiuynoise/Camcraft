//! The Steered 2D Adaptive's generate-side helpers: the refusal of what its
//! geometry asks that the plan does not read (the open-edge band and the "Do
//! not touch" refusals cannot be built from an app fixture), the stop notes
//! and the lead law.
//!
//! Provenance: our own wording; no outside source.

use super::{OpParams, steered_geometry_refusal};

#[test]
fn nothing_asked_is_not_refused() {
    assert!(steered_geometry_refusal(false, false, false).is_none());
}

#[test]
fn each_unread_geometry_is_refused_by_name() {
    let cases = [
        ((true, false, false), "Do not touch"),
        ((false, true, false), "open-edge band"),
        ((false, false, true), "around the part"),
    ];
    for ((avoid, open, around), what) in cases {
        let t = steered_geometry_refusal(avoid, open, around).expect("refused");
        assert!(t.contains("Steered 2D Adaptive") && t.contains(what) && t.contains("2D Adaptive"), "{t}");
    }
}

#[test]
fn the_first_in_order_names_the_refusal() {
    assert!(steered_geometry_refusal(true, true, true).is_some_and(|t| t.contains("Do not touch")));
    assert!(steered_geometry_refusal(false, true, true).is_some_and(|t| t.contains("open-edge band")));
}

#[test]
fn steered_stops_reads_the_lead_straight_note() {
    use crate::cl::Toolpath;
    let mut p = Toolpath::new(Vec::new());
    p.notes.push("steered stop: lead-straight 3".to_owned());
    p.notes.push("steered stop: lead-straight -1".to_owned());
    let got = super::steered_stops(&p);
    assert_eq!(got.len(), 1);
    assert!(matches!(got[0], crate::verify::Warning::SteeredLeadStraight { count: 3, .. }), "{got:?}");
}

/// User DD2: only the Steered 2D Adaptive carries the lead law, at the
/// planner's load limit; 2D Adaptive never does.
#[test]
fn only_the_steered_op_sets_the_lead_law() {
    let kind = crate::operation::KindInfo::ALL.iter().position(|k| k.ty == crate::operation::OpType::SteeredAdaptive2D).expect("registered");
    let mut p = crate::operation::seed_params(kind);
    let OpParams::SteeredAdaptive2D { optimal_load, .. } = &mut p else { panic!("not steered") };
    *optimal_load = 0.2;
    let law = super::steered_lead_law(&p, 10.0).map(|l| l.load);
    assert!(law.is_some_and(|l| (l - 0.2 * (1.0 + crate::pathkernel::load::PLAN_TOL)).abs() < 1e-12), "{law:?}");
    let mut a = super::rest_op_tests::adaptive(None);
    if let OpParams::Adaptive2D { optimal_load, .. } = &mut a {
        *optimal_load = 0.2;
    }
    assert!(super::steered_lead_law(&a, 10.0).is_none());
}

/// A load set as a width reads over the tool diameter in the lead law.
#[test]
fn the_steered_lead_law_reads_a_load_width_over_the_tool() {
    let kind = crate::operation::KindInfo::ALL.iter().position(|k| k.ty == crate::operation::OpType::SteeredAdaptive2D).expect("registered");
    let mut p = crate::operation::seed_params(kind);
    let OpParams::SteeredAdaptive2D { optimal_load, tune, .. } = &mut p else { panic!("not steered") };
    *optimal_load = 0.2;
    tune.load_width = Some(1.0);
    let law = super::steered_lead_law(&p, 8.0).map(|l| l.load);
    assert!(law.is_some_and(|l| (l - 0.125 * (1.0 + crate::pathkernel::load::PLAN_TOL)).abs() < 1e-12), "{law:?}");
}
