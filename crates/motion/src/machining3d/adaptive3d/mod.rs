//! 3D Adaptive roughing: slice the part into coarse Z levels, clear each
//! with the Steered 2D Adaptive planner, then step back up in fine levels
//! to take the stair the coarse cut left against sloped faces.
//!
//! Provenance: our own design (the 3D adaptive roughing design, recorded in
//! docs/decisions/adaptive3d-motion-core.md); Z-level roughing with rest
//! levels is general machining practice. No vendor material consulted.
//!
//! Phase 1 (this module's geometry): the pass schedule ([`levels`]), the
//! keep-out and area of a level ([`region`]) and the stock tracking between
//! passes ([`stock`]).
//!
//! Phase 2 (the loop): [`run`] calls `adaptive_op_steered` once per pass
//! of the schedule and [`join`] links the passes at the clearance plane.

pub mod join;
pub mod levels;
pub mod region;
pub mod run;
pub mod stock;
pub mod untangle;

pub use levels::{schedule, Pass, MIN_FINE_GAP};
pub use region::{area_at, keep_out, stock_with_part};
pub use run::{adaptive3d, adaptive3d_with, Adaptive3DOut, Adaptive3DParams, CarriedDown, PassReport, Planner};
pub use stock::{band_worth_cutting, carried, cleared, reachable, BAND_FLOOR_MM2, CARRY_WIDTH_PER_D};

#[cfg(test)]
mod fake;
#[cfg(test)]
mod fixtures;
#[cfg(test)]
mod heavy;
#[cfg(test)]
mod plots;
#[cfg(test)]
mod run_tests;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod untangle_tests;
