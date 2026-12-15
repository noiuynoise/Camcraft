//! The helper half of `acceptance`: fixtures, lowering, the run and the
//! checker, without the test-bearing modules of `mod.rs`. A binary that only
//! needs the helpers loads this with `#[path = "acceptance/support.rs"] mod
//! acceptance;`, so it does not re-run the 77 tests of `adaptive_acceptance`.
//! Provenance: our own test support; no vendor material consulted.

// A binary that loads only these helpers does not call each one (the test
// modules of `mod.rs` use the rest).
#![allow(dead_code)]

pub mod check;
pub mod cut;
pub mod fixture;
pub mod geom;
pub mod lead_law;
pub mod leads;
pub mod lower;
pub mod post;
pub mod probes;
pub mod report;
pub mod run;
pub mod shape;
pub mod stock;
