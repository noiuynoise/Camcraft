//! The 3D Adaptive operation page: heights (coarse and fine stepdown),
//! passes (pass order, radial and axial stock to leave, optimal load,
//! minimum radius, microlift and the lead radii), leads and feeds. Copied
//! from the Steered 2D Adaptive page, less the orientation editor (the
//! kind takes no 3+2 index), plus the fine stepdown and the axial
//! allowance.
//!
//! Provenance: our own UI over the operation parameter model; no vendor
//! material or text.

use super::fields::*;

/// What the page reads and edits of a 3D Adaptive.
pub(super) struct Adaptive3DDraft<'a> {
    pub(super) links: &'a mut camcraft_app::links::Links,
    pub(super) stock_to_leave: &'a mut f64,
    pub(super) axial_stock_to_leave: &'a mut f64,
    pub(super) clearance_z: &'a mut Height,
    pub(super) retract_z: &'a mut Option<Height>,
    pub(super) top_z: &'a mut Height,
    pub(super) bottom_z: &'a mut Height,
    pub(super) stepdown: &'a mut f64,
    pub(super) fine_stepdown: &'a mut f64,
    pub(super) feed: &'a mut f64,
    pub(super) plunge_feed: &'a mut f64,
    pub(super) climb: &'a mut bool,
    pub(super) entry: &'a mut camcraft_app::machining3d::Entry3D,
    pub(super) helix_radius: &'a mut f64,
    pub(super) optimal_load: &'a mut f64,
    pub(super) tune: &'a mut camcraft_app::links::AdaptiveTune,
    pub(super) pass_start: &'a mut camcraft_app::machining2d::PassStart,
    /// The op's tool diameter (mm), over which the load reads as a length.
    pub(super) tool_d: Option<f64>,
}

const TAG: &str = "adaptive3d";

/// The fields of the open tab.
pub(super) fn adaptive3d_pane(ui: &mut Ui, world: &flecs_ecs::prelude::World, op_ctx: Option<&str>, u: Unit, tab: usize, d: Adaptive3DDraft<'_>) {
    if tab == SEC_HEIGHTS {
        height_editor(ui, "Clearance Z", world, op_ctx, d.clearance_z, &format!("{TAG}.clearance"));
        height_editor(ui, "Top Z", world, op_ctx, d.top_z, &format!("{TAG}.top"));
        height_editor(ui, "Bottom Z", world, op_ctx, d.bottom_z, &format!("{TAG}.bottom"));
        group(ui, LEVELS, None, |ui| {
            retract_hop(ui, world, op_ctx, d.retract_z, d.top_z, d.clearance_z, &format!("{TAG}.retract"));
            prop_row(ui, "Coarse stepdown", |ui| num(ui, u, d.stepdown));
            prop_row(ui, "Fine stepdown", |ui| num(ui, u, d.fine_stepdown));
            hint(ui, "cut upward from each coarse level; 0 turns it off");
        });
    } else if tab == SEC_PASSES {
        super::pass_start_row::pass_start_row(ui, TAG, d.pass_start);
        prop_row(ui, "Radial stock to leave", |ui| num(ui, u, d.stock_to_leave));
        prop_row(ui, "Axial stock to leave", |ui| num(ui, u, d.axial_stock_to_leave));
        super::load_field::optimal_load_length_field(ui, u, d.optimal_load, d.tune, d.tool_d);
        hint(ui, "each coarse level is cleared at full depth, then fine levels climb the slope bottom-up; every pass is steered to hold the optimal load and never cuts under an overhang");
        super::adaptive_tune_rows::steered_passes_rows(ui, u, d.tune);
    } else if tab == SEC_LEADS {
        lead_page::leads_tab_with_retract(ui, u, TAG, Some((d.entry, d.helix_radius)), d.links, d.retract_z.is_some(), Default::default());
        super::approach_page::approach_distance_group(ui, u, *d.pass_start, &mut d.links.approach);
    } else if tab == SEC_FEEDS {
        prop_row(ui, "Feed", |ui| num_feed(ui, u, d.feed));
        super::adaptive_tune_rows::link_feed_row(ui, u, *d.feed, d.tune);
        prop_row(ui, "Plunge feed", |ui| num_feed(ui, u, d.plunge_feed));
        check_row(ui, "Climb milling", d.climb);
    }
}
