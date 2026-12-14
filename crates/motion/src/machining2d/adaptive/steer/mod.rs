//! The steered 2D Adaptive planner, a prototype for viewing only: the
//! stock is a fine bit grid (`grid`); a path planner moves the cutter one
//! step at a time in the direction that cuts up to the asked width
//! (`overlap`, `path`), and where it runs out of cut a link planner picks
//! the next start (`link`). The concept is the user's (2D Adaptive ledger,
//! DM, 2026-12-14); the details are our own design. Not wired into the app.

mod barrier;
mod fence;
mod front;
mod grid;
mod link;
mod loops;
mod overlap;
mod path;
mod plan;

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
