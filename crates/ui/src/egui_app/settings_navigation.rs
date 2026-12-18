//! The Mouse navigation page of the Settings window: the preset list
//! (CamCraft, Fusion, SolidWorks, ...) and the legend of what each mouse
//! button does under the chosen one. A pick shows at once; the window's
//! Apply and OK keep it in `view.json`, Cancel puts it back (#5957). It is
//! never on the undo history.
//!
//! Provenance: after SolidCraft's Preferences › Navigation page
//! (tangency-labs/solidcraft, MIT OR Apache-2.0, taken under MIT:
//! assets/ui/LICENSES.md), `crates/ui-egui/src/prefs/navigation.rs`;
//! the legend is the SolidCraft UI kit's `settings_mouse_mapping`. No
//! HSMWorks material.

use egui::{ComboBox, Ui};

use super::layout;
use super::settings_rows::row;
use crate::nav_preset::{CAMCRAFT, NAV_PRESETS, nav_preset};
use crate::state::State;

/// The page's name in the list.
pub(crate) const SECTION: &str = "Mouse navigation";
/// The preset row.
pub(crate) const PRESET: &str = "Mouse mapping";

/// The preset row and its legend.
pub(crate) fn draw(ui: &mut Ui, state: &mut State) {
    let chosen = nav_preset(&state.navigation);
    let rows = chosen.mapping_rows();
    let help = "Which mouse button, with which keys held, orbits, pans and zooms the view, as in the CAD program your hands know.";
    let mut pick = None;
    solidcraft_ui_kit::settings_mouse_mapping(ui, &rows, |ui| {
        row(ui, PRESET, Some(help), |ui| {
            layout::prop_row_hint(ui, PRESET, chosen.help, |ui| {
                let r = ComboBox::from_id_salt("settings-mouse-mapping").selected_text(chosen.label).show_ui(ui, |ui| {
                    for preset in NAV_PRESETS {
                        let r = ui.selectable_label(preset.id == chosen.id, preset.label).on_hover_text(preset.help);
                        if r.clicked() && preset.id != chosen.id {
                            pick = Some(preset);
                        }
                    }
                });
                layout::name_by_row(ui, r.response);
            });
        });
    });
    if let Some(preset) = pick {
        state.select_navigation(preset);
    }
}

/// Restore page defaults: CamCraft's own mapping.
pub(crate) fn defaults(state: &mut State) {
    if state.navigation != CAMCRAFT.id {
        state.select_navigation(&CAMCRAFT);
    }
}
