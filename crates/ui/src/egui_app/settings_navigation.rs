//! The Mouse navigation section of the Settings window: the preset list
//! (CamCraft, Fusion, SolidWorks, ...) and the legend of what each mouse
//! button does under the chosen one. The choice applies at once and is
//! kept in `view.json`, outside the project file and the undo history.
//!
//! Provenance: after SolidCraft's Preferences › Navigation page
//! (tangency-labs/solidcraft, Apache-2.0, `crates/ui-egui/src/prefs/navigation.rs`);
//! the legend is the SolidCraft UI kit's `settings_mouse_mapping`. No
//! HSMWorks material.

use egui::{ComboBox, Ui};

use super::layout;
use crate::nav_preset::{CAMCRAFT, NAV_PRESETS, nav_preset};
use crate::state::State;

/// The section's name in the list.
pub(crate) const SECTION: &str = "Mouse navigation";
/// The preset row.
pub(crate) const PRESET: &str = "Mouse mapping";

/// The preset row, the legend and the reset button.
pub(crate) fn draw(ui: &mut Ui, state: &mut State) {
    let chosen = nav_preset(&state.navigation);
    let rows = chosen.mapping_rows();
    solidcraft_ui_kit::settings_mouse_mapping(ui, &rows, |ui| {
        layout::prop_row_hint(ui, PRESET, chosen.help, |ui| {
            let r = ComboBox::from_id_salt("settings-mouse-mapping").selected_text(chosen.label).show_ui(ui, |ui| {
                for preset in NAV_PRESETS {
                    let r = ui.selectable_label(preset.id == chosen.id, preset.label).on_hover_text(preset.help);
                    if r.clicked() && preset.id != chosen.id {
                        state.select_navigation(preset);
                    }
                }
            });
            layout::name_by_row(ui, r.response);
        });
    });
    if super::settings_window::reset_button(ui, "Use CamCraft's own mapping: middle drag orbits, right drag pans.")
        && state.navigation != CAMCRAFT.id
    {
        state.select_navigation(&CAMCRAFT);
    }
}
