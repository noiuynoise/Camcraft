//! Move-role helpers for the 2D Adaptive emitters: state what a pushed
//! move is FOR (cut, lead, floor link, away link, descent). Provenance:
//! our own design, 2D Adaptive plan 3.2. A role is stated at the push
//! site, never inferred from geometry; it is always reset to `None`
//! after, so it never leaks onto the next move. Do not nest `tagged`.

use crate::approach::Approach;
use crate::cl::{MoveKind, MoveRole, PathBuilder};
use crate::geo2d::Point2;
use crate::geometry::Point3;

/// Run `f` with every move it pushes stamped `role`; the stamp is cleared
/// after, also when `f` returns early (its `?` leaves `f`, not this).
pub(super) fn tagged<R>(
    b: &mut PathBuilder,
    role: MoveRole,
    f: impl FnOnce(&mut PathBuilder) -> R,
) -> R {
    b.set_role(Some(role));
    let r = f(b);
    b.set_role(None);
    r
}

/// A descent move that is not proved to run in free air.
pub(super) const DESCENT: MoveRole = MoveRole::Descent { in_air: false };

/// A vertical arc of a lead, down (a lead-in's) or up (a lead-out's): clear
/// of all stock, and at the cutting feed, not the links' (decision DD6).
pub(super) const Z_ARC: MoveRole = MoveRole::Descent { in_air: true };

/// A rapid between walks or over a hop: an away link.
pub(super) fn rapid(b: &mut PathBuilder, to: Point3) {
    tagged(b, MoveRole::AwayLink, |b| b.push(MoveKind::Rapid, to, None));
}

/// A same-level feed link (keep-down traverse, microlift ride).
pub(super) fn floor_feed(b: &mut PathBuilder, to: Point3, feed: f64) {
    tagged(b, MoveRole::FloorLink, |b| {
        b.push(MoveKind::Feed, to, Some(feed))
    });
}

/// A keep-down link feed: FloorLink where the plan claims cleared floor
/// (the Adaptive plan), else a Cut - a classic pocket's link is meant to cut.
pub(super) fn link_feed(b: &mut PathBuilder, to: Point3, m: &super::levels::Motion) {
    let role = if m.floor_links { MoveRole::FloorLink } else { MoveRole::Cut };
    tagged(b, role, |b| b.push(MoveKind::Feed, to, Some(m.feed)));
}

/// A feed down (or a fed move) that is a descent step.
pub(super) fn descent_feed(b: &mut PathBuilder, to: Point3, feed: f64) {
    tagged(b, DESCENT, |b| b.push(MoveKind::Feed, to, Some(feed)));
}

/// A straight feed walk along `qs` at plane `z`; the caller tags it.
pub(super) fn feed_line(b: &mut PathBuilder, qs: &[Point2], z: f64, feed: f64) {
    for q in qs {
        b.push(MoveKind::Feed, Point3::new(q.x, q.y, z), Some(feed));
    }
}

/// The vertical lift of `fed_retract::lift_approach`, as an away link.
pub(super) fn away_lift(
    b: &mut PathBuilder,
    target_z: f64,
    mat_top: f64,
    hop_z: f64,
    a: &Approach,
) {
    tagged(b, MoveRole::AwayLink, |b| {
        crate::fed_retract::lift_approach(b, target_z, mat_top, hop_z, a)
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machining2d::levels::Motion;

    /// Only the Adaptive plan claims a keep-down link runs over cleared floor.
    #[test]
    fn only_the_adaptive_plan_states_a_floor_link() {
        let role_of = |floor: bool| {
            let m = Motion::new(10.0, None, 800.0, 300.0).with_floor_links(floor);
            let mut b = PathBuilder::new(Point3::new(0.0, 0.0, -1.0));
            link_feed(&mut b, Point3::new(5.0, 0.0, -1.0), &m);
            b.finish().role_of(0)
        };
        assert_eq!(role_of(true), Some(MoveRole::FloorLink));
        assert_eq!(role_of(false), Some(MoveRole::Cut));
    }
}
