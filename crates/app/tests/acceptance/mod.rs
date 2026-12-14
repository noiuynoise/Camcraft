//! Support of `adaptive_acceptance`: the fixtures, their lowering to a real
//! operation, and the checker of the posted path. Not a suite itself.
//! Provenance: our own test support; no vendor material consulted.

mod baseline;
pub mod check;
mod check_tests;
pub mod cut;
pub mod fixture;
pub mod geom;
pub mod lower;
pub mod probes;
pub mod report;
pub mod run;
pub mod shape;
pub mod stock;
mod tune;
mod turn;
