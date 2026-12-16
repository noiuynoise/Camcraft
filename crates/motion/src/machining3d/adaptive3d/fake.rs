//! A cheap stand-in for the steered planner in tests: it clears a level's
//! reachable stock with concentric rings of legal cutter centres. Provenance:
//! our own test scaffold (offset-ring pocketing, general practice).

use crate::cl::{Move, MoveKind, Toolpath};
use crate::geo2d::{Point2, Region};
use crate::geometry::Point3;
use crate::machining2d::GenError;

use super::region::window;

/// The ring path that clears `area ∩ stock` at the plane `z` with a tool of
/// radius `r`, the centre kept `r + leave` off the keep (`stock - area`).
/// `shrink` takes that much off the centre region first: a planner that
/// stops short. Each ring is a closed feed loop entered by a plunge from
/// `clear` and left by a rapid up to it.
pub fn rings(area: &Region, stock: &Region, z: f64, r: f64, leave: f64, clear: f64, shrink: Option<&Region>) -> Result<Toolpath, GenError> {
    let remove = area.intersect(stock)?;
    let mut moves = Vec::new();
    if remove.is_empty() {
        return Ok(Toolpath::new(moves));
    }
    let Some(win) = window(stock, 4.0 * r + leave)? else { return Ok(Toolpath::new(moves)) };
    let keep = stock.difference(area)?;
    let legal = if keep.is_empty() { win } else { win.difference(&keep.offset(r + leave)?)? };
    let mut centres = legal.intersect(&remove.offset(r - 0.05)?)?;
    if let Some(s) = shrink {
        centres = centres.difference(s)?;
    }
    let mut ring = centres;
    let mut at: Option<Point3> = None;
    let mut guard = 0;
    while !ring.is_empty() && guard < 400 {
        for l in ring.loops() {
            let pts: Vec<Point2> = l.points().to_vec();
            let Some(&p0) = pts.first() else { continue };
            let start = Point3::new(p0.x, p0.y, z);
            let top = Point3::new(p0.x, p0.y, clear);
            if let Some(a) = at {
                moves.push(Move::new(MoveKind::Rapid, a, Point3::new(a.x, a.y, clear), None));
                moves.push(Move::new(MoveKind::Rapid, Point3::new(a.x, a.y, clear), top, None));
            }
            moves.push(Move::new(MoveKind::Plunge, top, start, Some(300.0)));
            let mut prev = start;
            for p in pts.iter().skip(1).chain(std::iter::once(&p0)) {
                let q = Point3::new(p.x, p.y, z);
                moves.push(Move::new(MoveKind::Feed, prev, q, Some(1000.0)));
                prev = q;
            }
            at = Some(prev);
        }
        ring = ring.offset(-0.9 * r)?;
        guard += 1;
    }
    if let Some(a) = at {
        moves.push(Move::new(MoveKind::Rapid, a, Point3::new(a.x, a.y, clear), None));
    }
    Ok(Toolpath::new(moves))
}
