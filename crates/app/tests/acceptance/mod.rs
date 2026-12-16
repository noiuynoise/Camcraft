//! Support of `adaptive_acceptance`: the fixtures, their lowering to a real
//! operation, and the checker of the posted path. Not a suite itself.
//! Provenance: our own test support; no vendor material consulted.

mod baseline;
pub mod check;
mod check_tests;
pub mod cut;
pub mod fixture;
mod floor_pins;
pub mod geom;
mod lead_tests;
pub mod lead_law;
pub mod leads;
pub mod lower;
mod mutants;
pub mod post;
pub mod probes;
pub mod report;
mod review_tests;
pub mod run;
pub mod shape;
pub mod stock;
mod tune;
mod turn;
mod whole_pins;
