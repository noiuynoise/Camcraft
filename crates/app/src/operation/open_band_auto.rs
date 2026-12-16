//! The Auto-plan note and the band test of a 2D Adaptive on an open-edge band (#6102); split from `open_band.rs`.
//! Provenance: our own design notes; the law is `open_band`'s, no vendor material consulted.

use super::*;

/// #6102: the note of a 2D Adaptive at "Pass starts at" Auto on a band
/// or a blind slot: it keeps the Auto plan, never the plan from the air.
pub const ADAPTIVE_AUTO_IN_BAND: &str = "Pass starts at Auto keeps the plan inside the open-edge band: its edges and the stock outline (plus the extension) bound the cut, so it is not entered from the air past them";

/// Does `op`'s selection spell a band or a blind slot (the law above)?
/// A selection the law refuses reads as one: the caller only narrows
/// what it plans, and the refusal comes back by name from the region.
pub fn spells_band(world: &World, op: &Operation) -> bool {
    let SrcRef::Selection(items) = &op.src else {
        return false;
    };
    if !band_kind(&op.params) {
        return false;
    }
    let setup = op.setup.as_deref();
    stitch_open_runs(world, setup, items, None)
        .and_then(|(_, stitched)| walls(world, setup, items, &op.params, None, &stitched))
        .map_or(true, |w| w.is_some())
}
