//! The mouse navigation presets through the shell's real pointer events:
//! the default keeps CamCraft's hands, Fusion pans on a middle drag and
//! orbits with Shift, SolidWorks turns the wheel round, a CAD preset's
//! left drag no longer orbits, and the Settings section picks a preset and
//! keeps it in `view.json`.
//!
//! Provenance: our own tests over the presets ported from SolidCraft.
//! Gate map: covers ui::nav_preset, ui::egui_app::settings_navigation,
//! the press arms of ui::egui_app::shell, app::view's navigation key.

use egui::accesskit::Role;
use egui_kittest::kittest::Queryable;

use super::*;
use crate::egui_app::settings_navigation as nav_rows;
use crate::egui_app::settings_window::Section;
use camcraft_app::view;

fn with_preset(id: &str) -> Harness<'static, ShellUi> {
    let mut h = shell_harness();
    h.state_mut().state.navigation = id.to_owned();
    h.run();
    h
}

/// Press `b` at the viewport centre with `keys` held, move, and return the
/// drag mode the move saw; the button is released afterwards.
fn drag_mode(h: &mut Harness<'static, ShellUi>, b: egui::PointerButton, keys: Modifiers) -> Option<DragMode> {
    let c = vp_center(h.state());
    set_pos(h, c);
    h.input_mut().modifiers = keys;
    button_at(h, b, c, true);
    let to = c + egui::vec2(20.0, 10.0);
    set_pos(h, to);
    let mode = h.state().state.drag;
    button_at(h, b, to, false);
    h.input_mut().modifiers = Modifiers::NONE;
    h.run();
    assert_eq!(h.state().state.drag, None, "the release ends the drag");
    mode
}

#[test]
fn the_default_preset_keeps_camcraft_hands() {
    let mut h = shell_harness();
    h.run();
    assert_eq!(h.state().state.navigation, view::DEFAULT_NAVIGATION);
    assert_eq!(drag_mode(&mut h, egui::PointerButton::Middle, Modifiers::NONE), Some(DragMode::Orbit));
    assert_eq!(drag_mode(&mut h, egui::PointerButton::Secondary, Modifiers::NONE), Some(DragMode::Pan));
    assert_eq!(drag_mode(&mut h, egui::PointerButton::Middle, Modifiers::SHIFT), Some(DragMode::Orbit), "keys change nothing");
}

#[test]
fn fusion_middle_pans_shift_middle_orbits_and_right_orbits() {
    let mut h = with_preset("fusion");
    let t0 = h.state().state.cam.target;
    assert_eq!(drag_mode(&mut h, egui::PointerButton::Middle, Modifiers::NONE), Some(DragMode::Pan));
    assert_ne!(h.state().state.cam.target, t0, "the middle drag moved the target");
    let yaw0 = h.state().state.cam.yaw;
    assert_eq!(drag_mode(&mut h, egui::PointerButton::Middle, Modifiers::SHIFT), Some(DragMode::Orbit));
    assert_ne!(h.state().state.cam.yaw, yaw0, "Shift+middle turned the camera");
    let both = Modifiers { shift: true, ctrl: true, command: true, ..Modifiers::NONE };
    assert_eq!(drag_mode(&mut h, egui::PointerButton::Middle, both), Some(DragMode::Zoom));
    assert_eq!(drag_mode(&mut h, egui::PointerButton::Secondary, Modifiers::NONE), Some(DragMode::Orbit));
    assert!(h.state().state.pending.is_empty(), "camera gestures are not commands");
}

#[test]
fn solidworks_leaves_the_right_button_off_the_camera() {
    let mut h = with_preset("solidworks");
    assert_eq!(drag_mode(&mut h, egui::PointerButton::Middle, Modifiers::NONE), Some(DragMode::Orbit));
    let ctrl = Modifiers { ctrl: true, command: true, ..Modifiers::NONE };
    assert_eq!(drag_mode(&mut h, egui::PointerButton::Middle, ctrl), Some(DragMode::Pan));
    let d0 = h.state().state.cam.dist;
    let t0 = h.state().state.cam.target;
    assert_eq!(drag_mode(&mut h, egui::PointerButton::Secondary, Modifiers::NONE), None);
    assert_eq!(h.state().state.cam.target, t0, "a right drag moves nothing");
    assert!((h.state().state.cam.dist - d0).abs() < 1e-12);
}

fn one_notch_in(h: &mut Harness<'static, ShellUi>) -> (f64, f64) {
    let c = vp_center(h.state());
    set_pos(h, c);
    let d0 = h.state().state.cam.dist;
    h.input_mut().events.push(Event::MouseWheel {
        unit: egui::MouseWheelUnit::Line,
        delta: egui::vec2(0.0, 1.0),
        phase: egui::TouchPhase::Move,
        source: egui::MouseWheelSource::Wheel,
        modifiers: Modifiers::NONE,
    });
    h.run_steps(2);
    (d0, h.state().state.cam.dist)
}

#[test]
fn solidworks_turns_the_wheel_round() {
    let (d0, d1) = one_notch_in(&mut with_preset("fusion"));
    assert!(d1 < d0, "Fusion: a roll away zooms in ({d1} vs {d0})");
    let (d0, d1) = one_notch_in(&mut with_preset("solidworks"));
    assert!(d1 > d0, "SolidWorks: a roll away zooms out ({d1} vs {d0})");
}

#[test]
fn a_cad_preset_left_drag_does_not_orbit_and_does_not_pick() {
    let mut h = with_preset("fusion");
    let yaw0 = h.state().state.cam.yaw;
    assert_eq!(drag_mode(&mut h, egui::PointerButton::Primary, Modifiers::NONE), None);
    h.run_steps(2);
    assert_eq!(h.state().state.cam.yaw, yaw0, "the camera stayed");
    assert!(h.state().state.pending.is_empty(), "a drag is not a click: {:?}", h.state().state.pending);
}

/// The folder of a test's view file; removed when the test ends.
struct Scratch(std::path::PathBuf);

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

#[test]
fn the_settings_section_picks_a_preset_and_keeps_it() {
    let d = Scratch(std::env::temp_dir().join(format!("camcraft-nav-{}", std::process::id())));
    let _ = std::fs::remove_dir_all(&d.0);
    std::fs::create_dir_all(&d.0).expect("make the test folder");
    let file = d.0.join(view::FILE_NAME);
    let mut h = shell_harness();
    h.state_mut().state.view_store = Some(file.clone());
    h.run();
    h.get_by_role_and_label(Role::Button, crate::egui_app::settings_drop::SETTINGS).click();
    h.run_steps(4);
    h.get_by_label(Section::Navigation.label()).click();
    h.run_steps(2);
    assert!(h.query_by_label("Middle drag").is_some(), "the legend names the default's middle drag");
    h.get_by_role_and_label(Role::ComboBox, nav_rows::PRESET).click();
    h.run();
    h.get_by_label("SolidWorks").click();
    h.run_steps(3);
    assert_eq!(h.state().state.navigation, "solidworks");
    assert_eq!(view::load(&file).0.navigation, "solidworks", "kept at once");
    assert!(h.query_by_label("Ctrl/Cmd+Middle drag").is_some(), "the legend follows the preset");
    assert!(h.state().state.pending.is_empty(), "a preset is view state, never a command");
    h.get_by_label(crate::egui_app::settings_window::RESET).click();
    h.run_steps(3);
    assert_eq!(h.state().state.navigation, view::DEFAULT_NAVIGATION);
    assert_eq!(view::load(&file).0.navigation, view::DEFAULT_NAVIGATION);
    // A fresh state reads the kept choice back.
    let mut st = crate::state::State::new();
    view::save(&file, &view::ViewPrefs { navigation: "fusion".into(), ..view::ViewPrefs::default() }).expect("save");
    st.load_view_from(&file);
    assert_eq!(st.navigation, "fusion");
    view::save(&file, &view::ViewPrefs { navigation: "from-a-newer-build".into(), ..view::ViewPrefs::default() }).expect("save");
    st.load_view_from(&file);
    assert_eq!(st.navigation, view::DEFAULT_NAVIGATION, "an unknown id reads as the default");
}
