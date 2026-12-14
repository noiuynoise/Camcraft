//! The one pair law (a) lets stand: the arc lead of a 2D Adaptive pass over
//! the path of an EARLIER cut at the same Z
//! (`docs/decisions/adaptive-arc-leads.md`). Where the two paths cross, the
//! whole tool disc stands on floor that the earlier cut passed over with
//! the same disc, so the lead meets no stock there; the gouge, stock and
//! load laws read the rest of it. Every other pair is a crossing.
//!
//! A role is the emitter's word, so a lead is taken for one only where the
//! move has a lead's shape: one planar arc of a quarter turn or less, of a
//! radius within [`MOST_RADIUS_PER_D`], between a cut and a move that is
//! none. Provenance: our own law.

use crate::cl::{Move, MoveKind, MoveRole, Toolpath};
use crate::geo2d::Point2;

/// The largest radius of a lead that may stand over an earlier cut, per
/// tool diameter: past it the move is read as the cut it may be.
pub const MOST_RADIUS_PER_D: f64 = 2.0;

/// Slack of the quarter turn (radians): the output lattice on a small arc.
const TURN_SLACK: f64 = 0.02;

/// May the feed moves `early` and `late` (path order) of `path` cross, for a
/// tool of diameter `d`?
pub(super) fn over_cut(path: &Toolpath, early: usize, late: usize, d: f64) -> bool {
    let (Some(e), Some(l)) = (path.moves.get(early), path.moves.get(late)) else { return false };
    early < late
        && path.role_of(late) == Some(MoveRole::Lead)
        && matches!(path.role_of(early), Some(MoveRole::Cut | MoveRole::Lead))
        && e.from.z == e.to.z
        && l.from.z == l.to.z
        && e.to.z == l.to.z
        && lead_shape(l, d)
        && ends_a_cut(path, late)
}

/// Is `m` one planar arc a lead can be?
fn lead_shape(m: &Move, d: f64) -> bool {
    let Some(a) = m.arc.filter(|a| a.plane.is_xy()) else { return false };
    let v = |p: Point2| (p.x - a.center.x, p.y - a.center.y);
    let (u, w) = (v(Point2::new(m.from.x, m.from.y)), v(Point2::new(m.to.x, m.to.y)));
    let rho = u.0.hypot(u.1);
    let (cross, dot) = (u.0 * w.1 - u.1 * w.0, u.0 * w.0 + u.1 * w.1);
    let turn = if a.ccw { cross } else { -cross }.atan2(dot);
    rho.is_finite() && rho <= MOST_RADIUS_PER_D * d && turn > 0.0 && turn <= std::f64::consts::FRAC_PI_2 + TURN_SLACK
}

/// Does the lead `i` stand at one end of a cut: a feed cut on one side, and
/// no cut and no second lead on the other?
fn ends_a_cut(path: &Toolpath, i: usize) -> bool {
    let cut = |j: Option<usize>| j.is_some_and(|j| path.role_of(j) == Some(MoveRole::Cut) && path.moves.get(j).is_some_and(|m| m.kind == MoveKind::Feed));
    let other = |j: Option<usize>| j.is_none_or(|j| !matches!(path.role_of(j), Some(MoveRole::Cut | MoveRole::Lead)));
    let (before, after) = (i.checked_sub(1), Some(i + 1));
    (cut(before) && other(after)) || (cut(after) && other(before))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cl::PathBuilder;
    use crate::geometry::Point3;
    use crate::verify::crossed_pairs;

    const D: f64 = 10.0;

    /// An earlier move along the X axis as `first`, then a quarter arc (or
    /// `late`'s own shape) from (0, -3) over it onto a cut along +X at y =
    /// 1.5 (the arc's end (4, 1.5) is tangent to it).
    fn path(first: MoveRole, role: MoveRole, arc: bool, late_first: bool) -> Toolpath {
        let mut b = PathBuilder::new(Point3::new(-20.0, 0.0, 5.0));
        let hop = |b: &mut PathBuilder, x: f64, y: f64| {
            b.set_role(None);
            b.push(MoveKind::Rapid, Point3::new(b.at().x, b.at().y, 5.0), None);
            b.push(MoveKind::Rapid, Point3::new(x, y, 5.0), None);
            b.push(MoveKind::Plunge, Point3::new(x, y, 0.0), Some(100.0));
        };
        let wall = |b: &mut PathBuilder| {
            hop(b, -20.0, 0.0);
            b.set_role(Some(first));
            b.push(MoveKind::Feed, Point3::new(20.0, 0.0, 0.0), Some(500.0));
        };
        let onto = |b: &mut PathBuilder| {
            hop(b, 0.0, -2.5);
            b.set_role(Some(role));
            let to = Point3::new(4.0, 1.5, 0.0);
            if arc {
                b.push_arc(MoveKind::Feed, to, Some(500.0), Point2::new(4.0, -2.5), false);
            } else {
                b.push(MoveKind::Feed, to, Some(500.0));
            }
            b.set_role(Some(MoveRole::Cut));
            b.push(MoveKind::Feed, Point3::new(20.0, 1.5, 0.0), Some(500.0));
        };
        if late_first {
            onto(&mut b);
            wall(&mut b);
        } else {
            wall(&mut b);
            onto(&mut b);
        }
        b.finish()
    }

    /// The crossings law (a) keeps of `p`.
    fn kept(p: &Toolpath, d: f64) -> usize {
        let pairs = crossed_pairs(p, 0.01);
        assert_eq!(pairs.len(), 1, "the fixture crosses once: {pairs:?}");
        pairs.iter().filter(|x| !over_cut(p, x[0], x[1], d)).count()
    }

    #[test]
    fn a_lead_arc_over_an_earlier_cut_is_no_crossing() {
        assert_eq!(kept(&path(MoveRole::Cut, MoveRole::Lead, true, false), D), 0);
    }

    #[test]
    fn every_other_pair_blocks() {
        use MoveRole::{AwayLink, Cut, FloorLink, Lead};
        for (what, p) in [
            ("a cut over a cut", path(Cut, Cut, true, false)),
            ("a floor link over a cut", path(Cut, FloorLink, true, false)),
            ("a lead over a floor link", path(FloorLink, Lead, true, false)),
            ("a lead over an away link", path(AwayLink, Lead, true, false)),
            ("a cut over an earlier lead", path(Cut, Lead, true, true)),
            ("a straight move called a lead", path(Cut, Lead, false, false)),
        ] {
            assert_eq!(kept(&p, D), 1, "{what}");
        }
    }

    /// A move too large for a lead of this tool is read as a cut, and so is
    /// an arc past the quarter turn and one inside a run of cuts.
    #[test]
    fn a_cut_mislabelled_as_a_lead_blocks() {
        assert_eq!(kept(&path(MoveRole::Cut, MoveRole::Lead, true, false), 1.9), 1, "radius 4 on a 1.9 mm tool");
        let long = |turn: f64, split: bool| {
            let mut b = PathBuilder::new(Point3::new(-20.0, 0.0, 0.0));
            b.set_role(Some(MoveRole::Cut));
            b.push(MoveKind::Feed, Point3::new(20.0, 0.0, 0.0), Some(500.0));
            let (c, r) = (Point2::new(4.0, -2.5), 4.0);
            let at = |t: f64| Point3::new(c.x - r * t.cos(), c.y + r * t.sin(), 0.0);
            b.set_role(None);
            b.push(MoveKind::Rapid, Point3::new(0.0, -2.5, 5.0), None);
            b.push(MoveKind::Plunge, at(0.0), Some(100.0));
            if split {
                b.set_role(Some(MoveRole::Cut));
                b.push_arc(MoveKind::Feed, at(0.2), Some(500.0), c, false);
            }
            b.set_role(Some(MoveRole::Lead));
            b.push_arc(MoveKind::Feed, at(turn), Some(500.0), c, false);
            b.set_role(Some(MoveRole::Cut));
            b.push(MoveKind::Feed, Point3::new(at(turn).x + 1.0, at(turn).y, 0.0), Some(500.0));
            b.finish()
        };
        assert_eq!(kept(&long(1.5, false), D), 0, "the same arc as a lead");
        assert_eq!(kept(&long(1.8, false), D), 1, "past a quarter turn");
        assert_eq!(kept(&long(1.5, true), D), 1, "a cut on both sides");
    }

    /// A lead at another height than the cut, or one that comes down, has no
    /// such floor under it.
    #[test]
    fn a_lead_that_is_not_at_the_cuts_plane_is_not_exempt() {
        let mut p = path(MoveRole::Cut, MoveRole::Lead, true, false);
        let late = crossed_pairs(&p, 0.01)[0];
        p.moves[late[0]].from.z = 0.01;
        assert!(!over_cut(&p, late[0], late[1], D));
    }
}
