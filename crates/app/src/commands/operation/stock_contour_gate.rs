//! The stock-contour door of the operation commands: a contour that an edit
//! adds must name a feature that exists, so a wrong pick is refused when the
//! command is made, not found in the generator. A contour the operation
//! already held stays editable, so an older document opens.
//! Provenance: our own construction gate; no vendor material consulted.

use flecs_ecs::prelude::World;

use crate::commands::CommandError;
use crate::operation::OpParams;

pub(super) fn stock_contour_gate(world: &World, next: &OpParams, prev: &OpParams) -> Result<(), CommandError> {
    let (OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. } | OpParams::Adaptive3D { loops, .. }) = next else { return Ok(()) };
    let held: Vec<_> = match prev {
        OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. } | OpParams::Adaptive3D { loops, .. } => loops.picked().flat_map(|(g, _)| g.iter().cloned()).collect(),
        _ => Vec::new(),
    };
    for pick in loops.picked().flat_map(|(g, _)| g).filter(|g| !held.contains(g)) {
        crate::pick::check_pickable(world, pick).map_err(|why| CommandError::Invalid(format!("stock contour: {why}")))?;
    }
    Ok(())
}
