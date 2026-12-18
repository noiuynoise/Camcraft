//! The mouse navigation table: each preset's button and key bindings, the
//! most specific binding first, and the fallback for an unknown id.
//! Provenance: our own tests over the table ported from SolidCraft.

use egui::Modifiers;

use crate::nav_preset::{CAMCRAFT, NAV_PRESETS, NavButton, nav_preset};
use crate::state::DragMode;

const NONE: Modifiers = Modifiers::NONE;
const SHIFT: Modifiers = Modifiers::SHIFT;
const CTRL: Modifiers = Modifiers::CTRL;

fn shift_ctrl() -> Modifiers {
    Modifiers { shift: true, ctrl: true, ..Modifiers::NONE }
}

#[test]
fn camcraft_is_the_default_and_keeps_its_hands() {
    assert_eq!(NAV_PRESETS.first().map(|p| p.id), Some(CAMCRAFT.id));
    assert_eq!(CAMCRAFT.id, camcraft_app::view::DEFAULT_NAVIGATION);
    let p = nav_preset(camcraft_app::view::DEFAULT_NAVIGATION);
    for mods in [NONE, SHIFT, CTRL, shift_ctrl()] {
        assert_eq!(p.mode(NavButton::Middle, mods), Some(DragMode::Orbit), "{mods:?}");
        assert_eq!(p.mode(NavButton::Right, mods), Some(DragMode::Pan), "{mods:?}");
    }
    assert!(p.left_drag_orbits);
    assert!((p.wheel_sign() - 1.0).abs() < f32::EPSILON);
}

#[test]
fn an_unknown_id_is_the_default() {
    assert_eq!(nav_preset("no-such-preset").id, CAMCRAFT.id);
    assert_eq!(nav_preset("").id, CAMCRAFT.id);
}

#[test]
fn fusion_pans_on_middle_and_the_most_specific_binding_wins() {
    let p = nav_preset("fusion");
    assert_eq!(p.mode(NavButton::Middle, NONE), Some(DragMode::Pan));
    assert_eq!(p.mode(NavButton::Middle, SHIFT), Some(DragMode::Orbit));
    assert_eq!(p.mode(NavButton::Middle, shift_ctrl()), Some(DragMode::Zoom), "Ctrl+Shift beats Shift");
    assert_eq!(p.mode(NavButton::Right, NONE), Some(DragMode::Orbit));
    assert_eq!(p.mode(NavButton::Left, NONE), None);
    assert!(!p.left_drag_orbits);
}

#[test]
fn solidworks_orbits_on_middle_and_reverses_the_wheel() {
    let p = nav_preset("solidworks");
    assert_eq!(p.mode(NavButton::Middle, NONE), Some(DragMode::Orbit));
    assert_eq!(p.mode(NavButton::Middle, CTRL), Some(DragMode::Pan));
    assert_eq!(p.mode(NavButton::Middle, SHIFT), Some(DragMode::Zoom));
    assert_eq!(p.mode(NavButton::Right, NONE), None, "the right button stays off the camera");
    assert!(p.wheel_sign() < 0.0);
}

#[test]
fn the_other_presets_match_their_tables() {
    let cases: [(&str, NavButton, Modifiers, Option<DragMode>); 12] = [
        ("inventor", NavButton::Middle, NONE, Some(DragMode::Pan)),
        ("inventor", NavButton::Middle, SHIFT, Some(DragMode::Orbit)),
        ("inventor", NavButton::Middle, CTRL, Some(DragMode::Zoom)),
        ("right-drag-orbit", NavButton::Right, NONE, Some(DragMode::Orbit)),
        ("right-drag-orbit", NavButton::Right, CTRL, Some(DragMode::Pan)),
        ("right-drag-orbit", NavButton::Middle, NONE, Some(DragMode::Pan)),
        ("creo", NavButton::Middle, CTRL, Some(DragMode::Zoom)),
        ("creo", NavButton::Middle, SHIFT, Some(DragMode::Pan)),
        ("blender", NavButton::Middle, SHIFT, Some(DragMode::Pan)),
        ("blender", NavButton::Right, NONE, None),
        ("tinkercad", NavButton::Right, SHIFT, Some(DragMode::Pan)),
        ("tinkercad", NavButton::Right, NONE, Some(DragMode::Orbit)),
    ];
    for (id, button, mods, want) in cases {
        assert_eq!(nav_preset(id).id, id, "{id} is in the list");
        assert_eq!(nav_preset(id).mode(button, mods), want, "{id} {button:?} {mods:?}");
    }
    assert!(nav_preset("creo").drag_zoom_sign() < 0.0, "Creo zooms in on a drag down");
}

#[test]
fn a_press_starts_the_mapped_drag_and_the_right_button_wins() {
    let p = nav_preset("fusion");
    assert_eq!(p.pressed(false, false, NONE), None);
    assert_eq!(p.pressed(true, false, NONE), Some(DragMode::Pan));
    assert_eq!(p.pressed(true, true, NONE), Some(DragMode::Orbit), "the right button wins");
    let p = nav_preset("solidworks");
    assert_eq!(p.pressed(false, true, NONE), None, "off the camera");
    assert_eq!(p.pressed(true, true, NONE), Some(DragMode::Orbit), "the middle button still drags");
}

#[test]
fn the_hint_line_names_each_presets_own_orbit_and_pan() {
    for (id, want) in [
        ("camcraft", "Mouse: left pick/orbit · middle orbit · right pan · wheel zoom · F fit"),
        ("fusion", "Mouse: left pick · right orbit · middle pan · wheel zoom · F fit"),
        ("right-drag-orbit", "Mouse: left pick · right orbit · middle pan · wheel zoom · F fit"),
        ("solidworks", "Mouse: left pick · middle orbit · Ctrl+middle pan · wheel zoom (reversed) · F fit"),
        ("creo", "Mouse: left pick · middle orbit · Shift+middle pan · wheel zoom · F fit"),
        ("inventor", "Mouse: left pick · right orbit · middle pan · wheel zoom · F fit"),
        ("blender", "Mouse: left pick · middle orbit · Shift+middle pan · wheel zoom · F fit"),
        ("tinkercad", "Mouse: left pick · right orbit · middle pan · wheel zoom · F fit"),
    ] {
        assert_eq!(nav_preset(id).id, id, "{id} is in the list");
        assert_eq!(nav_preset(id).hint_line(), want, "{id}");
    }
}

#[test]
fn ids_and_labels_are_unique_and_every_preset_has_a_legend() {
    for (i, a) in NAV_PRESETS.iter().enumerate() {
        for b in NAV_PRESETS.iter().skip(i + 1) {
            assert_ne!(a.id, b.id);
            assert_ne!(a.label, b.label);
        }
        let rows = a.mapping_rows();
        assert!(rows.len() > a.bindings.len(), "{}: the bindings, the wheel and the click", a.id);
        assert!(!a.help.is_empty());
    }
}
