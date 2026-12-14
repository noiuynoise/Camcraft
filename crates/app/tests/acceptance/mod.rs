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
pub mod probes;
pub mod report;
pub mod run;
pub mod shape;
pub mod stock;
