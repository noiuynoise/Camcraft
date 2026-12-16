//! The stock contour of a 2D Adaptive: the outline that a loop set to
//! Outside is cleared out to. One reading for the region and for the air
//! proof, so the region's outer edge is the stock's edge to the last bit
//! and the plan enters over it from the air.
//! Provenance: our own (`pass_start_stock`, `air_stock`); no vendor source.

use flecs_ecs::prelude::World;

use crate::geometry::{Triangle, slice};
use crate::machining2d::GenError;
use crate::model;

use super::material::FOOTPRINT_SAMPLES;
use super::{AdaptiveLoops, OpParams, Region, StockContour};

/// The facets of the setup's stock.
pub(super) fn facets(world: &World, setup: Option<&str>) -> Option<Vec<Triangle>> {
    let name = crate::setup::stock_entity_name(world, setup);
    model::find_by_name(world, &name)
        .and_then(|e| model::world_facets(world, &e))
        .filter(|f| !f.is_empty())
}

/// The stock contour `loops` declares over the stock body `stock`: the
/// union of the declared outlines. None declared is the setup stock's own
/// outline, the same as the explicit choice; the operation says that it was
/// assumed (`Warning::SetupStockAssumed`). `picked` holds the region of each
/// picked contour, in order (`stock_contour_pick::resolve`).
pub(super) fn outline(loops: &AdaptiveLoops, picked: &[Region], stock: Option<&[Triangle]>) -> Result<Region, GenError> {
    let mut all = Region::empty();
    let declared: &[StockContour] = if loops.stock_contour.is_empty() { &[StockContour::StockOutline] } else { &loops.stock_contour };
    let mut next = picked.iter();
    for contour in declared {
        let one = match contour {
            StockContour::StockOutline => stock.and_then(silhouette),
            StockContour::Picked { .. } => next.next().cloned(),
        };
        let Some(one) = one else {
            return Err(GenError::Invalid(NO_STOCK.into()));
        };
        all = if all.is_empty() { one } else { all.union(&one)? };
    }
    Ok(all)
}

/// The whole silhouette of a stock body: its sliced footprint joined with
/// its shadow, the reading of `pass_start_stock::footprint`.
pub(super) fn silhouette(stock: &[Triangle]) -> Option<Region> {
    let sliced = slice::project(stock, FOOTPRINT_SAMPLES).ok().filter(|r| !r.is_empty());
    super::air_stock::silhouette(Some(stock), sliced.as_ref()).or(sliced)
}

/// No stock body to clear out to.
pub(super) const NO_STOCK: &str =
    "a loop set to Outside is cleared out to the stock contour, and this setup has no stock - set up stock, or set the loop to Inside";

/// The stock `params` declares by picks: the union of its contours. `None`
/// where nothing is picked, so the setup stock stands as it always did.
pub(super) fn declared(world: &World, setup: Option<&str>, params: &OpParams) -> Option<Result<Region, GenError>> {
    let (OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. } | OpParams::Adaptive3D { loops, .. }) = params else { return None };
    if !loops.stock_declared() {
        return None;
    }
    let stock = facets(world, setup);
    let made = super::stock_contour_pick::resolve(world, setup, params, loops, stock.as_deref())
        .and_then(|picked| outline(loops, &picked, stock.as_deref()));
    Some(made)
}
