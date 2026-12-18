//! The Mouse navigation page: a preset pick shows at once (the legend
//! follows it), Apply keeps it in `view.json`, Restore page defaults puts
//! CamCraft's own mapping back, and a kept or unknown id loads right.
//! Gate map: covers ui::egui_app::settings_navigation, ui::state_view's
//! navigation key, app::view's navigation key.
//! Provenance: our own tests over our own page; no vendor material.

use super::snapshot::pick;
use super::*;
use crate::egui_app::settings_navigation as nav;

#[test]
fn a_preset_pick_shows_at_once_is_kept_on_apply_and_restored() {
    let dir = temp_dir("navigation");
    let file = dir.join(view::FILE_NAME);
    let mut h = open_on(&dir, Section::Navigation);
    assert_eq!(h.state().state.navigation, view::DEFAULT_NAVIGATION);
    assert!(h.query_by_label("Middle drag").is_some(), "the legend names the default's middle drag");
    pick(&mut h, nav::PRESET, "SolidWorks");
    assert_eq!(h.state().state.navigation, "solidworks", "the pick shows at once");
    assert!(h.query_by_label("Ctrl/Cmd+Middle drag").is_some(), "the legend follows the preset");
    apply(&mut h);
    assert_eq!(view::load(&file).0.navigation, "solidworks", "kept on Apply");
    assert!(h.state().state.pending.is_empty(), "a preset is a setting, never a command");
    press(&mut h, settings::RESET);
    assert_eq!(h.state().state.navigation, view::DEFAULT_NAVIGATION, "Restore page defaults");
    apply(&mut h);
    assert_eq!(view::load(&file).0.navigation, view::DEFAULT_NAVIGATION);
}

#[test]
fn a_kept_preset_loads_and_an_unknown_one_reads_as_the_default() {
    let dir = temp_dir("navigation-load");
    let file = dir.join(view::FILE_NAME);
    let mut st = crate::state::State::new();
    view::save(&file, &view::ViewPrefs { navigation: "fusion".into(), ..view::ViewPrefs::default() }).expect("save");
    st.load_view_from(&file);
    assert_eq!(st.navigation, "fusion");
    view::save(&file, &view::ViewPrefs { navigation: "from-a-newer-build".into(), ..view::ViewPrefs::default() }).expect("save");
    st.load_view_from(&file);
    assert_eq!(st.navigation, view::DEFAULT_NAVIGATION);
}

/// No row of any preset's legend is cut off in the window.
#[test]
fn every_legend_row_is_painted_whole() {
    fn elided(shape: &egui::Shape, out: &mut Vec<String>) {
        match shape {
            egui::Shape::Vec(v) => v.iter().for_each(|s| elided(s, out)),
            egui::Shape::Text(t) if t.galley.elided => out.push(t.galley.text().to_owned()),
            _ => {}
        }
    }
    let dir = temp_dir("navigation-legend");
    let mut h = open_on(&dir, Section::Navigation);
    for preset in crate::nav_preset::NAV_PRESETS {
        h.state_mut().state.navigation = preset.id.to_owned();
        h.run_steps(3);
        let mut cut = Vec::new();
        h.output().shapes.iter().for_each(|s| elided(&s.shape, &mut cut));
        for (_, action) in preset.mapping_rows() {
            assert!(h.query_all_by_label(&action).next().is_some(), "{}: {action:?} is drawn", preset.id);
            assert!(!cut.contains(&action), "{}: {action:?} is cut off", preset.id);
        }
    }
}
