//! The steered adaptive planner's own input (the `steer` planner's setup):
//! what the op sets, and the one translation to the emitter's `PocketParams`.
//! Provenance: our own design (reports/seam-map.md), public machining
//! handbooks on adaptive clearing; no third-party code.

use crate::entry::Entry3D;
use crate::links::Links;

use super::pocket::{PocketParams, PocketStrategy};

/// How the steered op enters stock that no start reaches from the air.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SteeredEntry {
    /// A helix at `SteeredParams::helix_radius`.
    #[default]
    Helix,
    /// A straight plunge.
    Plunge,
}

/// The steered adaptive op's setup.
#[derive(Clone, Copy, Debug)]
pub struct SteeredParams {
    pub tool_diameter: f64,
    pub stock_to_leave: f64,
    pub clearance_z: f64,
    pub retract_z: Option<f64>,
    pub top_z: f64,
    pub bottom_z: f64,
    pub stepdown: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub climb: bool,
    pub entry: SteeredEntry,
    pub helix_radius: f64,
    pub optimal_load: f64,
    pub links: Links,
}

impl SteeredParams {
    /// The emitter's params: strategy Adaptive, no blend, a positive
    /// internal stepover (the load sets the step), the entry mapped.
    pub(super) fn pocket_params(&self) -> PocketParams {
        PocketParams {
            tool_diameter: self.tool_diameter,
            stepover: 0.25 * self.tool_diameter.abs().max(f64::MIN_POSITIVE),
            stock_to_leave: self.stock_to_leave,
            clearance_z: self.clearance_z,
            top_z: self.top_z,
            bottom_z: self.bottom_z,
            stepdown: self.stepdown,
            feed: self.feed,
            plunge_feed: self.plunge_feed,
            climb: self.climb,
            strategy: PocketStrategy::Adaptive,
            retract_z: self.retract_z,
            entry: match self.entry {
                SteeredEntry::Helix => Entry3D::Helix,
                SteeredEntry::Plunge => Entry3D::Plunge,
            },
            helix_radius: self.helix_radius,
            optimal_load: self.optimal_load,
            blend_turns: false,
            blend_radius: None,
            links: self.links,
        }
    }
}
