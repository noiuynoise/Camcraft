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

use camcraft_app::lead_sizes::LeadSize;
use camcraft_app::links::Approach;
use camcraft_app::units::Unit;

use super::fields::{num, num_unit};
use super::layout::{auto_opt, auto_value, consequence, group, hint};

/// The two groups' titles.
pub(crate) const LEAD_IN: &str = "Arc lead-in";
pub(crate) const LEAD_OUT: &str = "Arc lead-out";

/// The lead-in and the lead-out of each pass; `min`: the minimum cutting
/// radius, which sizes an Auto radius and says what is sure to fit.
pub(super) fn adaptive_leads(ui: &mut Ui, u: Unit, min: Option<f64>, a: &mut Approach) {
    group(ui, LEAD_IN, Some(&mut a.arc_xy), |ui| {
        rows(ui, u, min, (&mut a.arc_radius, &mut a.arc_sweep, &mut a.arc_rise));
    });
    group(ui, LEAD_OUT, Some(&mut a.arc_out), |ui| {
        rows(ui, u, min, (&mut a.arc_out_radius, &mut a.arc_out_sweep, &mut a.arc_out_rise));
    });
    if a.arc_xy || a.arc_out {
        consequence(ui, "where an arc has no room, that pass starts or ends straight and a warning names the place");
        // The sizes of a lead read no tool while a minimum radius is set.
        for (on, onto, name) in [(a.arc_xy, true, LEAD_IN), (a.arc_out, false, LEAD_OUT)] {
            if on && let Some(why) = min.and_then(|m| LeadSize::of(a, onto, 0.0, min).unsure(m)) {
                consequence(ui, &format!("{name}: {why}"));
            }
        }
    }
}

fn rows(ui: &mut Ui, u: Unit, min: Option<f64>, (radius, sweep, rise): (&mut f64, &mut f64, &mut Option<f64>)) {
    let (across, up) = if min.is_some() { ("0.9 of the minimum cutting radius", "0.5 of the minimum cutting radius") } else { ("10% of tool Ø", "10% of tool Ø") };
    auto_value(ui, "Arc radius", "Auto", radius, across, 1.0, |ui, v| num(ui, u, v));
    auto_value(ui, "Arc sweep", "Auto", sweep, "90°", 90.0, |ui, v| num_unit(ui, v, "°"));
    auto_opt(ui, "Vertical radius", "Auto", rise, up, 1.0, |ui, v| num(ui, u, v));
    hint(ui, "0 is no vertical arc: the tool goes straight down to the horizontal one");
}
