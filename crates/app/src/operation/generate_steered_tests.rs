//! The Steered refusal text of generate, case by case (the open-edge band and
//! the "Do not touch" refusals cannot be built from an app fixture; the rest
//! are also pinned end to end in tests/steered_app_arm.rs).
//!
//! Provenance: our own wording; no outside source.

use super::{OpParams, SteeredAsks, steered_refusal};

const NONE: SteeredAsks = SteeredAsks { rest: false, avoid: false, corner_relief: false, blend_turns: false, open_band: false, around_band: false, troch_set: false };

fn why(a: SteeredAsks) -> String {
    steered_refusal(&a).expect("refused")
}

#[test]
fn nothing_asked_is_not_refused() {
    assert!(steered_refusal(&NONE).is_none());
}

#[test]
fn each_unread_option_is_refused_by_name_with_its_option() {
    let cases = [
        (SteeredAsks { rest: true, ..NONE }, "rest machining", "Spiral"),
        (SteeredAsks { avoid: true, ..NONE }, "Do not touch", "Spiral"),
        (SteeredAsks { corner_relief: true, ..NONE }, "corner relief", "Spiral"),
        (SteeredAsks { blend_turns: true, ..NONE }, "arc turns", "Spiral"),
        (SteeredAsks { open_band: true, ..NONE }, "open-edge band", "Spiral"),
        (SteeredAsks { around_band: true, ..NONE }, "around the part", "Spiral"),
        (SteeredAsks { troch_set: true, ..NONE }, "Trochoidal settings", "Trochoidal"),
    ];
    for (asks, what, option) in cases {
        let t = why(asks);
        assert!(t.contains("Steered") && t.contains(what) && t.contains(option), "{t}");
    }
}

#[test]
fn the_first_option_in_order_names_the_refusal() {
    let all = SteeredAsks { rest: true, avoid: true, corner_relief: true, blend_turns: true, open_band: true, around_band: true, troch_set: true };
    assert!(why(all).contains("rest machining"));
    let rest = SteeredAsks { avoid: true, corner_relief: true, blend_turns: true, open_band: true, around_band: true, troch_set: true, ..NONE };
    assert!(why(rest).contains("Do not touch"));
}

#[test]
fn a_vertical_lead_radius_is_refused_by_name_outside_steered() {
    use super::vlead_refusal;
    use crate::links::AdaptiveTune;
    use crate::machining2d::AdaptiveMethod::{Spiral, Steered, Trochoidal};
    let set = AdaptiveTune { vlead_out: Some(1.0), ..AdaptiveTune::NONE };
    assert!(vlead_refusal(Spiral, &set).is_some_and(|w| w.contains("the Spiral method does not read the vertical lead radius")));
    assert!(vlead_refusal(Trochoidal, &set).is_some_and(|w| w.contains("Trochoidal")));
    assert_eq!(vlead_refusal(Steered, &set), None);
    assert_eq!(vlead_refusal(Spiral, &AdaptiveTune::NONE), None);
    let xy = AdaptiveTune { xy_lead: Some(1.0), ..AdaptiveTune::NONE };
    assert!(vlead_refusal(Spiral, &xy).is_some_and(|w| w.contains("the Spiral method does not read the XY lead radius")));
    assert!(vlead_refusal(Trochoidal, &xy).is_some_and(|w| w.contains("Trochoidal")));
    assert_eq!(vlead_refusal(Steered, &xy), None);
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
/// planner's load limit.
#[test]
fn only_the_steered_op_sets_the_lead_law() {
    let mut p = super::rest_op_tests::adaptive(None);
    let OpParams::Adaptive2D { method, optimal_load, .. } = &mut p else { panic!("not adaptive") };
    *optimal_load = 0.2;
    *method = crate::machining2d::AdaptiveMethod::Steered;
    let law = super::steered_lead_law(&p, 10.0).map(|l| l.load);
    assert!(law.is_some_and(|l| (l - 0.2 * (1.0 + crate::pathkernel::load::PLAN_TOL)).abs() < 1e-12), "{law:?}");
    let OpParams::Adaptive2D { method, .. } = &mut p else { panic!("not adaptive") };
    *method = crate::machining2d::AdaptiveMethod::Spiral;
    assert!(super::steered_lead_law(&p, 10.0).is_none());
}

/// A load set as a width reads over the tool diameter in the lead law.
#[test]
fn the_steered_lead_law_reads_a_load_width_over_the_tool() {
    let mut p = super::rest_op_tests::adaptive(None);
    let OpParams::Adaptive2D { method, optimal_load, tune, .. } = &mut p else { panic!("not adaptive") };
    *optimal_load = 0.2;
    *method = crate::machining2d::AdaptiveMethod::Steered;
    tune.load_width = Some(1.0);
    let law = super::steered_lead_law(&p, 8.0).map(|l| l.load);
    assert!(law.is_some_and(|l| (l - 0.125 * (1.0 + crate::pathkernel::load::PLAN_TOL)).abs() < 1e-12), "{law:?}");
}
