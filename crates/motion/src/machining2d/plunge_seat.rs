//! Where a tool that is not centre-cutting comes back down between two
//! passes. The plunge law (`plunge_law`) lets it down where the core of
//! its disc is over cut floor; its rim can still stand over stock there:
//! the wall pass of a pocket starts a hair outside the rows that stop
//! short of the wall, beside a film of the level's full depth. Such a tool
//! is let down on the nearest cut beside the start instead, where its whole
//! disc is proved clear, and feeds onto the start at depth.
//! Provenance: our own design; the shop rule that a tool without centre
//! teeth goes down only in a cleared hole (machining handbooks).

use crate::cl::{MoveKind, MoveRole, PathBuilder};
use crate::entry::chord_hits_plan;
use crate::geo2d::Point2;
use crate::geometry::Point3;
use crate::plunge_law::{CORE, disc_cleared, disc_into_solid};

use super::descent::feed_down;
use super::levels::{Cert, Motion};

/// Spots tried at most, nearest first.
const TRIES: usize = 16;
/// Height slack of "at this depth", mm, as the plunge law's.
const Z_EPS: f64 = 1e-6;
/// Chord tolerance the earlier arcs are read at (mm), as the plunge law's.
const CHORD_TOL: f64 = 0.01;

/// The nearest spot to `e` on an earlier cut at depth `z`, within the reach
/// the plunge law calls the column cleared by, where the whole disc of
/// radius `tool_r` is proved clear. `None`: `e` itself serves, or no spot.
fn seat(b: &PathBuilder, e: Point2, z: f64, mat_top: f64, tool_r: f64) -> Option<Point2> {
    if !disc_into_solid(b, e, z, mat_top, tool_r) {
        return None;
    }
    let dist = |p: Point2| (p.x - e.x).hypot(p.y - e.y);
    let mut spots: Vec<(f64, Point2)> = b
        .moves()
        .iter()
        .filter(|m| m.kind != MoveKind::Rapid && m.from.z.max(m.to.z) <= z + Z_EPS)
        .flat_map(|m| m.segments3(CHORD_TOL))
        .flat_map(|(p, q)| {
            let (dx, dy) = (q.x - p.x, q.y - p.y);
            let l2 = dx * dx + dy * dy;
            let t = if l2 > 0.0 { (((e.x - p.x) * dx + (e.y - p.y) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
            [Point2::new(p.x, p.y), Point2::new(q.x, q.y), Point2::new(p.x + t * dx, p.y + t * dy)]
        })
        .map(|p| (dist(p), p))
        .filter(|(d, _)| *d <= tool_r * (1.0 - CORE))
        .collect();
    spots.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.x.total_cmp(&b.1.x)).then(a.1.y.total_cmp(&b.1.y)));
    spots.dedup_by(|a, b| a.1 == b.1);
    spots.into_iter().take(TRIES).map(|(_, p)| p).find(|&p| disc_cleared(b.moves(), p, z, tool_r))
}

/// Down from `plane` onto the pass start `e` at `z`: straight, or for a tool
/// that is not centre-cutting by its [`seat`] and a cut onto `e`, where that
/// cut is inside the certified area and crosses no pass of the level.
/// Returns the cut, for the level's crossing law.
#[allow(clippy::too_many_arguments, reason = "the level's path, its target, its planes, its motion and its plan: one call site, each a distinct thing")]
pub(super) fn down(b: &mut PathBuilder, e: Point2, z: f64, plane: f64, mat_top: f64, m: &Motion, cert: Option<&Cert<'_>>, passes: &[Vec<Point2>]) -> Option<Vec<Point2>> {
    let via = cert
        .filter(|_| !m.links.approach.center_cutting)
        .and_then(|c| seat(b, e, z, mat_top, m.tool_r()).filter(|&s| c.chord_ok(s, e) && !chord_hits_plan(s, e, passes)));
    let s = via.unwrap_or(e);
    super::move_role::rapid(b, Point3::new(s.x, s.y, plane));
    feed_down(b, s, z, mat_top, m, m.plunge_feed);
    via.map(|s| {
        let feed = m.links.approach.lead_feed(m.feed);
        super::move_role::tagged(b, MoveRole::Cut, |b| b.push(MoveKind::Feed, Point3::new(e.x, e.y, z), Some(feed)));
        vec![s, e]
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two rows cut at Z -4 that stop 0.01 mm short of the corner (8, -8).
    fn rows() -> PathBuilder {
        let mut b = PathBuilder::new(Point3::new(7.99, 8.0, -4.0));
        b.push(MoveKind::Feed, Point3::new(7.99, -7.99, -4.0), Some(500.0));
        b.push(MoveKind::Feed, Point3::new(-7.99, -7.99, -4.0), Some(500.0));
        b
    }

    #[test]
    fn the_seat_is_the_nearest_spot_whose_whole_disc_is_clear() {
        let b = rows();
        let at = |x: f64, y: f64, z: f64| seat(&b, Point2::new(x, y), z, 0.0, 2.0);
        assert_eq!(at(8.0, -8.0, -4.0), Some(Point2::new(7.99, -7.99)), "beside the film");
        assert_eq!(at(0.0, -7.99, -4.0), None, "on the row: the start itself is clear");
        assert_eq!(at(8.0, -8.0, -5.0), None, "nothing is cut that deep");
        assert_eq!(at(0.0, 0.0, -4.0), None, "no cut within the core's reach");
    }
}
