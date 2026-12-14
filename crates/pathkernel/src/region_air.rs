//! The air side of a closed region (#6102, #5568): a pocket area whose
//! cutter-centre area reaches past the stock outline is open to the air
//! there, and so is an area that ends on the stock outline (a slot open
//! at the side of the stock). This module finds that air side - where the tool disc is fully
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

/// The inset (mm) of the stock that counts as "inside the stock" for the
/// test that a piece holds stock to cut.
const STOCK_TOL: f64 = 1e-4;

/// The share of a piece of the area's stock that the tool must reach from
/// centre places outside the stock for that piece to count as cut from
/// the air. A band narrower than the tool along the stock edge is reached
/// whole, but for its inside corners; of a deep slot narrower than the
/// tool only the mouth is (its disc dips in at the stock edge).
const REACHED_SHARE: f64 = 0.5;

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

/// What the air side is asked for: the tool radius, the stock to leave on
/// the part walls, the descent gap ([`AIR_GAP`] by default) and the reach -
/// how far past the stock outline the tool may travel in the air. A descent
/// with `room` about it, or a path that keeps `half` off the edge, needs a
/// reach of at least `2 r + gap + 2 room` (or `+ 2 half`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AirAsk {
    pub r: f64,
    pub leave: f64,
    pub gap: f64,
    pub reach: f64,
}

/// The air side of one pocket area against one stock outline.
#[derive(Clone, Debug, PartialEq)]
pub struct AirSide {
    stock: Region,
    center: Region,
    zone: Region,
    descend: Region,
    r: f64,
    gap: f64,
}

/// The pieces of `area`: each outer loop with the holes of `area` in it.
fn pieces(area: &Region) -> Result<Vec<Region>, Refusal> {
    let mut out = Vec::new();
    for l in area.loops().iter().filter(|l| l.is_ccw()) {
        let piece = geo(geo(Region::new(vec![l.clone()]))?.intersect(area))?;
        if has_area(&piece) {
            out.push(piece);
        }
    }
    Ok(out)
}

/// Does a disc of radius `r` (the tool's, and the stock to leave, which
/// stays by the user's word) about the centres `piece` sweep at least
/// [`REACHED_SHARE`] of one of the pieces `work` of the area's stock?
fn reaches(piece: &Region, work: &[Region], r: f64) -> Result<bool, Refusal> {
    let swept = geo(piece.offset(r))?;
    for w in work {
        if geo(w.intersect(&swept))?.area() >= REACHED_SHARE * w.area() {
            return Ok(true);
        }
    }
    Ok(false)
}

/// The air side of the pocket area `area` (the picked area, the walls of
/// the part round it) against the stock outline `stock`.
///
/// An area that meets or crosses the stock outline is open there: past the
/// outline is air, no part and no stock. The area is joined with the air
/// within `ask.reach` of it (`area.offset(reach) - stock`), less the
/// `keep_out` area (grown by `r`), and kept `r + leave` off the part walls:
/// that is the cutter-centre area of the open entry ([`AirSide::center`]).
/// A part wall inside the stock stays a wall: the join only adds what lies
/// outside the stock outline. Only the pieces of that centre area that
/// join a descent place to the stock are kept.
///
/// `Ok(None)`: the area has no air side - the stock is empty, the area does
/// not reach the stock outline through a mouth that the tool fits, or it
/// holds no stock that the tool reaches. The caller then keeps its closed-region entry.
pub fn air_side(area: &Region, stock: &Region, keep_out: &Region, ask: AirAsk) -> Result<Option<AirSide>, Refusal> {
    let AirAsk { r, leave, gap, reach } = ask;
    if !finite(&[r, leave, gap, reach]) || r <= KERNEL_TOL || leave < 0.0 || gap < 0.0 || reach < 0.0 {
        return Err(Refusal::new(Stage::Region, BAD_AIR_INPUT));
    }
    if !has_area(stock) || !has_area(area) {
        return Ok(None);
    }
    let air = geo(geo(area.offset(reach))?.difference(stock))?;
    let mut open = geo(area.union(&air))?;
    if has_area(keep_out) {
        open = geo(open.difference(&geo(keep_out.offset(r))?))?;
    }
    let all = geo(open.offset(-(r + leave)))?;
    let off = geo(stock.offset(r + gap))?;
    let inside = geo(stock.offset(-STOCK_TOL))?;
    let work = pieces(&geo(area.intersect(stock))?)?;
    let mut keep = Region::empty();
    for piece in pieces(&all)? {
        let down = geo(piece.difference(&off))?;
        if has_area(&down) && (has_area(&geo(piece.intersect(&inside))?) || reaches(&piece, &work, r + leave)?) {
            keep = geo(keep.union(&piece))?;
        }
    }
    if !has_area(&keep) {
        return Ok(None);
    }
    let descend = geo(keep.difference(&off))?;
    let zone = geo(geo(keep.offset(r))?.difference(stock))?;
    Ok(Some(AirSide { stock: stock.clone(), center: keep, zone, descend, r, gap }))
}

impl AirSide {
    /// The stock outline that the air side was read against.
    pub fn stock(&self) -> &Region {
        &self.stock
    }

    /// The cutter-centre area of the open entry: the area joined with the
    /// air past the stock, kept `r + leave` off the part walls - only its
    /// pieces that join the air to the stock. Each move below the retract
    /// plane of an open entry stays in it.
    pub fn center(&self) -> &Region {
        &self.center
    }

    /// The air zone: what the tool disc sweeps of the area outside the
    /// stock outline (the centre area grown by `r`, less the stock).
    pub fn zone(&self) -> &Region {
        &self.zone
    }

    /// The descent area: the centre places whose disc is clear of the stock
    /// by the gap. It comes from polygon offsets, whose chord error can
    /// exceed the gap: a descent is proved with [`AirSide::clear`] or
    /// [`AirSide::clear_by`], never with `descend().contains`.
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

    /// Can a path whose tool-centre stays `half` off the centre area's
    /// edge (0 for the tool alone; for a trochoid, the radius of its
    /// tool-centre loop) pass from the descent area into the stock? (No path
    /// does for a band cut from the air beside it.) True
    /// when one piece of the centre area eroded by `half` meets both.
    /// `false` names [`NARROW_MOUTH`].
    pub fn passes(&self, half: f64) -> Result<bool, Refusal> {
        if !half.is_finite() || half < 0.0 {
            return Err(Refusal::new(Stage::Region, BAD_AIR_INPUT));
        }
        let eroded = if half <= KERNEL_TOL { self.center.clone() } else { geo(self.center.offset(-half))? };
        let inside = geo(self.stock.offset(-STOCK_TOL))?;
        for piece in pieces(&eroded)? {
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
