//! Support of `adaptive3d_acceptance`: the fixtures, their lowering to a
//! real 3D Adaptive operation, and the checker of the posted path. Not a
//! suite itself. Provenance: our own test support; no vendor material.

pub mod check;
mod check_tests;
pub mod fixture;
pub mod mesh;
pub mod run;
