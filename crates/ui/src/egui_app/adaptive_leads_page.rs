//! 2D Adaptive's arc leads on the Lead in / Lead out tab: one switched
//! group for the lead-in and one for the lead-out, each with its
//! horizontal arc (radius, sweep) and the vertical radius of the Z part
//! before it (after it). Off is the model's `false`; an Auto number is its
//! 0 (the vertical radius: `None`). Draws into the draft params; the page's Apply rides the command
//! history (`docs/decisions/adaptive-arc-leads.md`).
//!
//! Provenance: our own UI over our own lead parameters; no vendor
//! material or text.

use egui::Ui;

use camcraft_app::links::Approach;
use camcraft_app::units::Unit;

use super::fields::{num, num_unit};
use super::layout::{auto_opt, auto_value, consequence, group, hint};

/// The two groups' titles.
pub(crate) const LEAD_IN: &str = "Arc lead-in";
pub(crate) const LEAD_OUT: &str = "Arc lead-out";

/// The lead-in and the lead-out of each pass.
pub(super) fn adaptive_leads(ui: &mut Ui, u: Unit, a: &mut Approach) {
    group(ui, LEAD_IN, Some(&mut a.arc_xy), |ui| {
        rows(ui, u, (&mut a.arc_radius, &mut a.arc_sweep, &mut a.arc_rise));
        consequence(ui, "where an arc has no room, that pass starts straight and a warning names the place");
    });
    group(ui, LEAD_OUT, Some(&mut a.arc_out), |ui| {
        rows(ui, u, (&mut a.arc_out_radius, &mut a.arc_out_sweep, &mut a.arc_out_rise));
        consequence(ui, "where an arc has no room, that pass ends straight and a warning names the place");
    });
}

fn rows(ui: &mut Ui, u: Unit, (radius, sweep, rise): (&mut f64, &mut f64, &mut Option<f64>)) {
    auto_value(ui, "Arc radius", "Auto", radius, "10% of tool Ø", 1.0, |ui, v| num(ui, u, v));
    auto_value(ui, "Arc sweep", "Auto", sweep, "90°", 90.0, |ui, v| num_unit(ui, v, "°"));
    auto_opt(ui, "Vertical radius", "Auto", rise, "10% of tool Ø", 1.0, |ui, v| num(ui, u, v));
    hint(ui, "0 is no vertical arc: the tool goes straight down to the horizontal one");
}
