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

/// The role of a straight plunge at `p`: in air where `p` stands inside the
/// helix circle of the seat the planner proved free (`EntryRoom::in_air`: the
/// tool's disc about every point of that circle is off the stock).
pub(super) fn plunge_role(m: &super::levels::Motion, p: Point2) -> MoveRole {
    MoveRole::Descent { in_air: in_seat(m, p) }
}

/// Does `p` stand inside the helix circle of the seat proved in free air?
pub(super) fn in_seat(m: &super::levels::Motion, p: Point2) -> bool {
    m.air_seat.is_some_and(|(s, r)| (s.x - p.x).hypot(s.y - p.y) <= r + SEAT_SLACK)
}

/// The role of a helix about `center`: in air, as a whole, where it is the
/// seat's own (its centre is the seed). It says what the descent is for, not
/// where its moves go, so a seat helix that strays is still judged; a helix
/// moved elsewhere, a ramp and a zig-zag are stand-ins nobody proved in air.
pub(super) fn helix_role(m: &super::levels::Motion, center: Point2) -> MoveRole {
    MoveRole::Descent { in_air: m.air_seat.is_some_and(|(s, _)| (s.x - center.x).hypot(s.y - center.y) <= SEAT_SLACK) }
}

/// How far a posted descent may stand off the planned seat and be its own
/// (mm): the output lattice snaps a helix centre by less than 1e-6.
const SEAT_SLACK: f64 = 1e-5;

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

    /// V3 judges what the planner declared: only a seat gives a descent the
    /// in-air role, and only to the descent that stands at it.
    #[test]
    fn only_a_descent_at_the_proved_seat_is_in_air() {
        let p = Point2::new;
        let air = |on: bool| MoveRole::Descent { in_air: on };
        let none = Motion::new(10.0, None, 800.0, 300.0);
        assert_eq!((plunge_role(&none, p(0.0, 0.0)), helix_role(&none, p(0.0, 0.0))), (air(false), air(false)));
        let m = none.with_air_seat(Some((p(20.0, 0.0), 2.0)));
        assert_eq!(plunge_role(&m, p(20.0, 0.0)), air(true));
        assert_eq!(plunge_role(&m, p(18.0, 0.0)), air(true), "the helix circle's own start");
        assert_eq!(plunge_role(&m, p(17.9, 0.0)), air(false), "past the proved circle");
        assert_eq!(helix_role(&m, p(20.0, 0.0)), air(true));
        assert_eq!(helix_role(&m, p(19.0, 0.0)), air(false), "a helix moved off the seat");
    }
}
