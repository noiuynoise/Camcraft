//! The air side of a closed region (#6102, #5568): a pocket area whose
//! cutter-centre area reaches past the stock outline is open to the air
//! there. This module finds that air side - where the tool disc is fully
//! clear of the stock, so it can go down from the clearance plane without
//! touching material - and whether the open edge is wide enough for the
//! tool to walk from the air into the stock. It adds to stage 1 and
//! changes no other stage: `region` still builds an `Inside` region with
//! no air; a caller that asks for the open-edge entry reads this value
//! beside it. A pure function of its inputs; the stock is the stock
//! outline, not the part (a clamp or a fixture is not read here).
//! Provenance: entering from outside the stock, as public machining
//! handbooks describe it and as the slot test of Zhou et al. 2023 (Appl.
//! Sci. 13, 6550) enters and leaves outside the stock; our own design.

use crate::{KERNEL_TOL, Point2, Refusal, Region, Stage, finite, seg_dist};
use camcraft_geometry::geo2d::GeoError;

/// The gap (mm) between the stock and the tool disc at an air descent: the
/// descent touches no stock (the 5 um of #1950 in the old planner).
pub const AIR_GAP: f64 = 0.005;

/// Refusal reason: the inputs of the air side are not usable numbers.
pub const BAD_AIR_INPUT: &str = "the air side needs a finite tool radius above 0 and a finite gap of 0 or more";
/// Refusal reason: a boolean of the air side failed.
pub const AIR_GEOMETRY: &str = "the air side of the region could not be computed from its geometry";
/// Reason (for a caller's note or fallback): the open edge is too narrow
/// for the asked width to pass from the air into the stock.
pub const NARROW_MOUTH: &str = "the open edge is narrower than the entry needs: the tool cannot walk in from the air here";
/// Reason (for a caller's note or fallback): no place in the air has the
/// room that the entry asks for.
pub const NO_AIR_ROOM: &str = "no place in the air outside the stock has the room that the entry needs";

fn geo<T>(r: Result<T, GeoError>) -> Result<T, Refusal> {
    r.map_err(|_| Refusal::new(Stage::Region, AIR_GEOMETRY))
}

/// True when the region has an area above the kernel tolerance.
fn has_area(r: &Region) -> bool {
    let a = r.area();
    !r.is_empty() && a.is_finite() && a > KERNEL_TOL
}

/// The distance from `p` to the nearest side of a loop of `r`.
fn edge_dist(r: &Region, p: Point2) -> f64 {
    r.loops()
        .iter()
        .flat_map(|l| {
            let pts = l.points();
            pts.iter().zip(pts.iter().cycle().skip(1)).map(|(a, b)| seg_dist(p, *a, *b)).collect::<Vec<_>>()
        })
        .fold(f64::INFINITY, f64::min)
}

/// The point on a side of a loop of `r` nearest to `p`, if `r` has a side.
fn nearest_on(r: &Region, p: Point2) -> Option<Point2> {
    let mut best: Option<(f64, Point2)> = None;
    for l in r.loops() {
        let pts = l.points();
        for (a, b) in pts.iter().zip(pts.iter().cycle().skip(1)) {
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let len2 = dx * dx + dy * dy;
            let t = if len2 > 0.0 { (((p.x - a.x) * dx + (p.y - a.y) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
            let q = Point2::new(a.x + t * dx, a.y + t * dy);
            let d = (q.x - p.x).hypot(q.y - p.y);
            if d.is_finite() && best.is_none_or(|(e, _)| d < e) {
                best = Some((d, q));
            }
        }
    }
    best.map(|(_, q)| q)
}

/// The air side of one cutter-centre area against one stock outline.
#[derive(Clone, Debug, PartialEq)]
pub struct AirSide {
    stock: Region,
    center: Region,
    zone: Region,
    descend: Region,
    r: f64,
    gap: f64,
}

/// The air side of the cutter-centre area `center` (the area the tool
/// centre may reach, already kept `r` plus the stock to leave off the part)
/// against the stock outline `stock`, for a tool of radius `r` and a
/// descent gap `gap` ([`AIR_GAP`] by default).
///
/// `Ok(None)`: the area has no air side - the stock is empty, no centre
/// place keeps the disc clear of the stock, the area holds no stock to cut,
/// or no piece of the centre area joins the air to the stock (a closed
/// pocket). The caller then keeps its closed-region entry.
pub fn air_side(center: &Region, stock: &Region, r: f64, gap: f64) -> Result<Option<AirSide>, Refusal> {
    if !finite(&[r, gap]) || r <= KERNEL_TOL || gap < 0.0 {
        return Err(Refusal::new(Stage::Region, BAD_AIR_INPUT));
    }
    if !has_area(stock) || !has_area(center) {
        return Ok(None);
    }
    let descend = geo(center.difference(&geo(stock.offset(r + gap))?))?;
    if !has_area(&descend) || !has_area(&geo(center.intersect(stock))?) {
        return Ok(None);
    }
    let zone = geo(geo(center.offset(r))?.difference(stock))?;
    let side = AirSide { stock: stock.clone(), center: center.clone(), zone, descend, r, gap };
    if !side.joins(&side.center)? {
        return Ok(None);
    }
    Ok(Some(side))
}

impl AirSide {
    /// The stock outline that the air side was read against.
    pub fn stock(&self) -> &Region {
        &self.stock
    }

    /// The cutter-centre area.
    pub fn center(&self) -> &Region {
        &self.center
    }

    /// The air zone: what the tool disc sweeps of the area outside the
    /// stock outline (the centre area grown by `r`, less the stock).
    pub fn zone(&self) -> &Region {
        &self.zone
    }

    /// The descent area: the centre places whose disc is clear of the stock
    /// by the gap. A descent anywhere in it touches no stock at any height.
    pub fn descend(&self) -> &Region {
        &self.descend
    }

    /// The tool radius.
    pub fn radius(&self) -> f64 {
        self.r
    }

    /// The descent gap.
    pub fn gap(&self) -> f64 {
        self.gap
    }

    /// Is the tool disc about `p` fully outside the stock, by the gap, and
    /// is `p` in the centre area? `false` for a point that is not finite.
    pub fn clear(&self, p: Point2) -> bool {
        self.clear_by(p, 0.0)
    }

    /// As [`AirSide::clear`], with `room` more: a circle of radius `room`
    /// about `p` (a helix or an arc about the descent) is in the centre area
    /// and its tool disc is clear of the stock by the gap.
    pub fn clear_by(&self, p: Point2, room: f64) -> bool {
        finite(&[p.x, p.y, room])
            && room >= 0.0
            && !self.stock.contains(p)
            && edge_dist(&self.stock, p) >= self.r + self.gap + room
            && self.center.contains(p)
            && (room <= 0.0 || edge_dist(&self.center, p) >= room)
    }

    /// A descent point with `room` about it (see [`AirSide::clear_by`]),
    /// the one nearest to `toward`. `Ok(None)` when no such place exists
    /// ([`NO_AIR_ROOM`]): the caller falls back by name. The point is
    /// checked with `clear_by` before it is given.
    pub fn descent(&self, toward: Point2, room: f64) -> Result<Option<Point2>, Refusal> {
        if !finite(&[toward.x, toward.y, room]) || room < 0.0 {
            return Err(Refusal::new(Stage::Region, BAD_AIR_INPUT));
        }
        if self.clear_by(toward, room) {
            return Ok(Some(toward));
        }
        // A little inside the eroded area, so that the chosen point on its
        // side passes the check after the float error of the offsets.
        let inner = geo(self.descend.offset(-(room + 4.0 * KERNEL_TOL.max(1e-4))))?;
        let at = if inner.contains(toward) { Some(toward) } else { nearest_on(&inner, toward) };
        Ok(at.filter(|p| self.clear_by(*p, room)))
    }

    /// Can a tool path of half-width `half` beyond the tool radius (0 for
    /// the tool alone; the loop radius less `r` for a trochoid) pass from
    /// the descent area into the stock? True when one piece of the centre
    /// area eroded by `half` meets both. `false` names [`NARROW_MOUTH`].
    pub fn passes(&self, half: f64) -> Result<bool, Refusal> {
        if !half.is_finite() || half < 0.0 {
            return Err(Refusal::new(Stage::Region, BAD_AIR_INPUT));
        }
        let eroded = if half <= KERNEL_TOL { self.center.clone() } else { geo(self.center.offset(-half))? };
        self.joins(&eroded)
    }

    /// True when one piece of `area` meets both the descent area and the
    /// inside of the stock. A piece is one outer loop with the holes of
    /// `area` inside it.
    fn joins(&self, area: &Region) -> Result<bool, Refusal> {
        let inside = geo(self.stock.offset(-KERNEL_TOL.max(1e-4)))?;
        for l in area.loops().iter().filter(|l| l.is_ccw()) {
            let piece = geo(geo(Region::new(vec![l.clone()]))?.intersect(area))?;
            if has_area(&geo(piece.intersect(&self.descend))?) && has_area(&geo(piece.intersect(&inside))?) {
                return Ok(true);
            }
        }
        Ok(false)
    }
}

#[cfg(test)]
#[path = "region_air_tests.rs"]
mod tests;
