//! The Steered refusal text of generate, case by case (the open-edge band and
//! the "Do not touch" refusals cannot be built from an app fixture; the rest
//! are also pinned end to end in tests/steered_app_arm.rs).
//!
//! Provenance: our own wording; no outside source.

use super::{SteeredAsks, steered_refusal};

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
