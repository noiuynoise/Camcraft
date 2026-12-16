//! The steered 2D Adaptive planner (not yet wired into the app): the
//! stock is a fine bit grid (`grid`); a path planner moves the cutter one
//! step at a time in the direction that cuts up to the asked width
//! (`overlap`, `path`), and where it runs out of cut a link planner picks
//! the next start (`link`). The concept is the user's (2D Adaptive ledger,
//! DM, 2026-12-14); the details are our own design. The plan is
//! deterministic (caps count work, never the clock), cancellable
//! (`crate::cancel`) and refuses by name past the grid's cell cap. The
//! planner reads and cuts the stock only through `stock::Stock`.

// The arc front names its point as `super::Point2` (it is shared with tools/stockbench).
use crate::geo2d::Point2;

mod arcfront;
mod barrier;
pub(in crate::machining2d) mod dual;
mod diag;
mod film;
mod wall;
mod fence;
mod front;
pub(in crate::machining2d) mod grid;
pub(in crate::machining2d) mod link;
mod loops;
pub(in crate::machining2d) mod overlap;
pub(in crate::machining2d) mod path;
pub(in crate::machining2d) mod plan;
pub(in crate::machining2d) mod stats;
pub(in crate::machining2d) mod stock;

#[cfg(test)]
mod cross_tests;
#[cfg(test)]
mod fine_tests;
#[cfg(test)]
mod front_tests;
#[cfg(test)]
mod gate3_tests;
#[cfg(test)]
mod mapped_tests;
#[cfg(test)]
mod overlap_tests;
#[cfg(test)]
mod plan_tests;
#[cfg(test)]
mod radius_tests;
