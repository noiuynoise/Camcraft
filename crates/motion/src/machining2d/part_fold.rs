//! Part material past the stock outline is no air (#6102 review): the
//! plans from the air past an open stock edge read everything outside the
//! stock outline as free, so a part that sticks out past the stock is
//! folded into the outline they read, and taken out of the area they cut.
//! Every reader of that outline then keeps off it: the kernel's air side
//! (`air_side_of`: its air is the reach less the outline, its centre area
//! eroded by r + leave), the zone map (`zones::map`: the outline less the
//! area is the keep, the legal centres stay r + leave off it), the descent
//! checks (`in_air`) and the #1950 air plan (its centre area is the area,
//! eroded by r + leave). The verdicts' air (`zone_verify_region`) is read
//! against the outline with the part grown by the stock to leave.
//! Provenance: our own design (`docs/decisions/6102-open-edge-air-entry.md`).

use crate::geo2d::{GeoError, Region};

/// Below this (mm^2) part material past the stock is noise of the slices.
const PART_AREA_MIN: f64 = 1e-4;

/// The part past the stock, folded in: what the air plans read.
#[derive(Clone, Debug, PartialEq)]
pub struct PartAir {
    /// The stock outline joined with the part outside it: nothing in it
    /// is air.
    pub outline: Region,
    /// The operation's area less the part outside the stock: no move
    /// cuts part material there as if it were stock.
    pub region: Region,
    /// The part outside the stock.
    pub out: Region,
}

/// The part `shadow` (the part material standing above the cut, in the
/// area's frame) folded into the stock `outline` for the area `region`.
/// `None` where no part stands outside the stock: the caller keeps its
/// outline and its region as they are, byte for byte.
pub fn part_air(region: &Region, outline: &Region, shadow: &Region) -> Result<Option<PartAir>, GeoError> {
    if shadow.is_empty() {
        return Ok(None);
    }
    let out = shadow.difference(outline)?;
    if out.area().abs() < PART_AREA_MIN {
        return Ok(None);
    }
    let cut = region.intersect(&out)?.area().abs() >= PART_AREA_MIN;
    let region = if cut { region.difference(&out)? } else { region.clone() };
    Ok(Some(PartAir { outline: outline.union(&out)?, region, out }))
}

impl PartAir {
    /// The outline the verdicts read (`zone_verify_region`): the stock
    /// outline joined with the part outside it grown by the stock to leave
    /// `leave`, so law (b) holds every tool disc `leave` off that part, as
    /// the plan holds it.
    pub fn verify_outline(&self, leave: f64) -> Result<Region, GeoError> {
        let grown = if leave > 0.0 { self.out.offset(leave)? } else { self.out.clone() };
        self.outline.union(&grown)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geo2d::{Loop, Point2};

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
        let l = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).expect("loop");
        Region::new(vec![l]).expect("region")
    }

    #[test]
    fn a_part_inside_the_stock_changes_nothing() {
        let (region, stock) = (rect(-10.0, -10.0, 30.0, 10.0), rect(-30.0, -20.0, 30.0, 20.0));
        assert_eq!(part_air(&region, &stock, &rect(-30.0, -20.0, 30.0, 20.0)).expect("ok"), None);
        assert_eq!(part_air(&region, &stock, &Region::empty()).expect("ok"), None);
    }

    #[test]
    fn a_part_past_the_stock_joins_the_outline_and_leaves_the_area() {
        let (region, stock) = (rect(-10.0, -10.0, 40.0, 10.0), rect(-30.0, -20.0, 30.0, 20.0));
        let part = rect(32.0, -25.0, 45.0, -4.0);
        let fold = part_air(&region, &stock, &part).expect("ok").expect("a part past the stock");
        assert!((fold.outline.area() - (stock.area() + part.area())).abs() < 1e-6);
        assert!((fold.region.area() - (region.area() - 8.0 * 6.0)).abs() < 1e-6);
        assert!(fold.region.intersect(&part).expect("meet").area().abs() < 1e-9);
        assert!(fold.verify_outline(0.5).expect("grown").area() > fold.outline.area());
    }
}
