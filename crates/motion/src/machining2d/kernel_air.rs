//! The caller side of the kernel's air side (#6102, #5568): a thin adapter
//! that reads the stock of a `StartSide` and asks the path kernel's
//! `region_air` for the air side of a cutter-centre area. It decides
//! nothing: the kernel finds the air side, this maps its refusal to a
//! `GenError`. Only the open-edge entry under "Pass starts at" Outside
//! calls it; Auto passes no stock and never reaches it. It goes away when
//! the kernel plans 2D Adaptive (#4895).
//! Provenance: our own design (`docs/decisions/6102-open-edge-air-entry.md`).

use crate::geo2d::Region;
use camcraft_pathkernel::region_air::{AIR_GAP, AirAsk, AirSide, air_side};

use super::face::GenError;
use super::pass_start::{PassStart, StartSide};

/// The air side of the pocket area `area` for a tool of radius `r` that
/// leaves `leave` on the walls and may travel `reach` past the stock
/// outline, when `side` asks for the Outside start and knows the stock.
/// `Ok(None)`: Auto or Inside, no stock, an Outside band round a part (the
/// air rings of #1950 plan it), or no air side (a closed pocket keeps its
/// entry).
// The spiral and trochoidal call sites of #5568 / #6102 use it; until
// they land only the pin below does.
#[cfg_attr(not(test), allow(dead_code))]
pub(crate) fn air_side_of(area: &Region, side: &StartSide, keep_out: &Region, r: f64, leave: f64, reach: f64) -> Result<Option<AirSide>, GenError> {
    if side.start != PassStart::Outside || side.around_part {
        return Ok(None);
    }
    let Some(stock) = side.stock.as_ref() else {
        return Ok(None);
    };
    air_side(area, stock, keep_out, AirAsk { r, leave, gap: AIR_GAP, reach }).map_err(|e| GenError::Invalid(format!("open-edge entry: {e}")))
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
    fn only_outside_with_stock_reads_the_air_side() {
        let area = rect(0.0, -20.0, 35.0, 20.0);
        let none = Region::empty();
        let stock = rect(-35.0, -35.0, 35.0, 35.0);
        let side = |start, stock: Option<Region>, around_part| StartSide { start, stock, around_part };
        assert!(air_side_of(&area, &side(PassStart::Outside, Some(stock.clone()), false), &none, 5.0, 0.0, 11.0).expect("ok").is_some());
        assert!(air_side_of(&area, &side(PassStart::Auto, Some(stock.clone()), false), &none, 5.0, 0.0, 11.0).expect("ok").is_none());
        assert!(air_side_of(&area, &side(PassStart::Inside, Some(stock.clone()), false), &none, 5.0, 0.0, 11.0).expect("ok").is_none());
        assert!(air_side_of(&area, &side(PassStart::Outside, None, false), &none, 5.0, 0.0, 11.0).expect("ok").is_none());
        assert!(air_side_of(&area, &side(PassStart::Outside, Some(stock), true), &none, 5.0, 0.0, 11.0).expect("ok").is_none());
    }
}
