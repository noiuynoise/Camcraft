//! The Steered 2D Adaptive operation page: heights, passes (pass order,
//! stock to leave, optimal load, minimum radius, microlift and the lead
//! radii), leads and feeds. It has no Method, Trochoidal, arc-turn, rest or
//! corner-relief rows because the operation carries none of them.
//!
//! Provenance: our own UI over the operation parameter model; no vendor
//! material or text.

use super::fields::*;

/// What the page reads and edits of a Steered 2D Adaptive.
pub(super) struct SteeredDraft<'a> {
    pub(super) links: &'a mut camcraft_app::links::Links,
    pub(super) stock_to_leave: &'a mut f64,
    pub(super) clearance_z: &'a mut Height,
    pub(super) retract_z: &'a mut Option<Height>,
    pub(super) top_z: &'a mut Height,
    pub(super) bottom_z: &'a mut Height,
    pub(super) stepdown: &'a mut f64,
    pub(super) feed: &'a mut f64,
    pub(super) plunge_feed: &'a mut f64,
    pub(super) climb: &'a mut bool,
    pub(super) entry: &'a mut camcraft_app::machining3d::Entry3D,
    pub(super) helix_radius: &'a mut f64,
    pub(super) optimal_load: &'a mut f64,
    pub(super) tune: &'a mut camcraft_app::links::AdaptiveTune,
    pub(super) tilt: &'a mut Option<Tilt>,
    pub(super) pass_start: &'a mut camcraft_app::machining2d::PassStart,
    /// The op's tool diameter (mm), over which the load reads as a length.
    pub(super) tool_d: Option<f64>,
}

const TAG: &str = "steered";

/// The fields of the open tab.
pub(super) fn steered_pane(ui: &mut Ui, world: &flecs_ecs::prelude::World, op_ctx: Option<&str>, u: Unit, tab: usize, d: SteeredDraft<'_>) {
    if tab == SEC_HEIGHTS {
        orientation_editor(ui, u, d.tilt);
        height_editor(ui, "Clearance Z", world, op_ctx, d.clearance_z, &format!("{TAG}.clearance"));
        height_editor(ui, "Top Z", world, op_ctx, d.top_z, &format!("{TAG}.top"));
        height_editor(ui, "Bottom Z", world, op_ctx, d.bottom_z, &format!("{TAG}.bottom"));
        group(ui, LEVELS, None, |ui| {
            retract_hop(ui, world, op_ctx, d.retract_z, d.top_z, d.clearance_z, &format!("{TAG}.retract"));
            prop_row(ui, "Stepdown", |ui| num(ui, u, d.stepdown));
        });
    } else if tab == SEC_PASSES {
        super::pass_start_row::pass_start_row(ui, TAG, d.pass_start);
        prop_row(ui, "Stock to leave", |ui| num(ui, u, d.stock_to_leave));
        super::load_field::optimal_load_length_field(ui, u, d.optimal_load, d.tune, d.tool_d);
        hint(ui, "a path steered to hold the optimal load; it enters from the air on a vertical arc, or helixes into material, and meets each pass on an XY lead arc");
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
