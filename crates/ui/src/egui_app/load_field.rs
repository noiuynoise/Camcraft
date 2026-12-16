//! The adaptive "Optimal load (% of D)" field (M11.4 B): edits the
//! ae/D ratio the params store as a percentage of the tool diameter and
//! quotes the derived contact angle `acos(1 - 2 ae/D)` as a hint. Where
//! it shows, the Stepover row does not: one radial-step field per
//! strategy (`PocketStrategy::steps_by_load`, #1512).
//! Provenance: straight-wall radial-engagement geometry of peripheral
//! milling (machining handbooks; `camcraft_app::load` carries the law).

use egui::Ui;

use camcraft_app::load::degrees_of_load;

/// The field's label - one spelling for every adaptive pane.
pub(super) const OPTIMAL_LOAD_LABEL: &str = "Optimal load (% of D)";

/// Draw the percent editor over `load` (a ratio). The draft is written
/// only when the user moved the number, so a value loaded from a file
/// (the exact 45-degree default, 14.6446...%) is never re-rounded by a
/// redraw or by focus that leaves without typing (#5038: the seam's
/// commit policy) - the EditOperationParams commit path sees no phantom
/// edit.
/// No clamp: the panel never normalizes, the parameter door refuses an
/// out-of-range load by name (0 < ae/D <= 50%).
pub(super) fn optimal_load_field(ui: &mut Ui, load: &mut f64) {
    let mut pct = *load * 100.0;
    let changed = super::layout::prop_row(ui, OPTIMAL_LOAD_LABEL, |ui| {
        let field = super::fields::numeric::Field { suffix: " %", max_decimals: Some(2), ..super::fields::numeric::Field::new(0.1) };
        super::layout::drag_sized_row(ui, &mut pct, super::fields::numeric::UNBOUNDED, field).changed()
    });
    if changed {
        *load = pct / 100.0;
    }
    super::layout::hint(
        ui,
        &format!(
            "radial width ae = {:.2}% of the tool diameter - about {:.1}° of cutter contact (acos(1 - 2 ae/D)); rings step by ae",
            *load * 100.0,
            degrees_of_load(*load)
        ),
    );
    super::layout::hint(ui, LOAD_SETS_STEP);
}

/// The length form's label: the radial width ae in the document's unit.
pub(super) const OPTIMAL_LOAD_LENGTH_LABEL: &str = "Optimal load";

/// 2D Adaptive's Passes tab: the load entered and stored as a length, the
/// radial width ae in the document's unit (`AdaptiveTune::load_width`).
/// A file from before the width keeps its ratio `load` (ae/D) until the
/// field is edited: it shows as `load x tool_d` and the first edit stores
/// the width. As in [`optimal_load_field`], the draft is written only when
/// the user moved the number (#5038). With neither a width nor a tool to
/// convert through, the percent form edits the ratio.
pub(super) fn optimal_load_length_field(
    ui: &mut Ui,
    u: camcraft_app::units::Unit,
    load: &mut f64,
    tune: &mut camcraft_app::links::AdaptiveTune,
    tool_d: Option<f64>,
) {
    let d = tool_d.filter(|d| d.is_finite() && *d > 0.0);
    let Some(mut ae) = tune.load_width.or(d.map(|d| *load * d)) else {
        optimal_load_field(ui, load);
        super::layout::hint(ui, "select a tool to enter the load as a length");
        return;
    };
    let changed = super::layout::prop_row(ui, OPTIMAL_LOAD_LENGTH_LABEL, |ui| super::fields::num_changed(ui, u, &mut ae));
    if changed {
        tune.load_width = Some(ae);
    }
    if let Some(d) = d {
        let ratio = tune.load(*load, d);
        super::layout::hint(
            ui,
            &format!(
                "radial width ae of the cut = {:.1}% of the {} {} tool - about {:.1}° of cutter contact (acos(1 - 2 ae/D)); at most half the diameter",
                ratio * 100.0,
                camcraft_app::units::len(d, u, 3),
                u.suffix(),
                degrees_of_load(ratio)
            ),
        );
    } else {
        super::layout::hint(ui, "radial width ae of the cut; at most half the tool diameter");
    }
    super::layout::hint(ui, LOAD_SETS_STEP);
}

/// Said under every Optimal load field (#1512): the load is the step, so
/// the page shows no Stepover beside it.
pub(super) const LOAD_SETS_STEP: &str =
    "this load sets the step between passes - Stepover is not used here (it spaces Zigzag, Waterline and Auto)";
