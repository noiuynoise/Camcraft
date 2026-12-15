//! Tests of the vertical leads' geometry, posting and decision on synthetic
//! shapes (the posted-path tests are in `adaptive_steered_tests` and the
//! app's `steered_vlead`).

use super::*;
use crate::cl::MoveKind;
use crate::machining2d::adaptive::air_zones_tests::rect;
use crate::machining2d::adaptive::steer::grid::Grid;
use crate::machining2d::vlead_map::{Decider, overlaps};

fn arc(r: f64) -> VArc {
    VArc { at: Point2::new(4.0, -2.0), dir: Point2::new(0.6, 0.8), r }
}

fn on_circle(a: &VArc, z: f64, p: Point3) -> f64 {
    // The distance of `p` from the circle's centre, along the arc's plane.
    let along = (p.x - a.at.x) * a.dir.x + (p.y - a.at.y) * a.dir.y;
    let side = ((p.x - a.at.x) * a.dir.y - (p.y - a.at.y) * a.dir.x).abs();
    assert!(side < 1e-9, "the fan leaves the vertical plane: {side}");
    along.hypot(p.z - (z + a.r))
}

#[test]
fn entry_fan_ends_level_and_tangent_within_the_sagitta() {
    for r in [0.4, 1.0, 3.0] {
        let a = arc(r);
        let z = 7.5;
        let fan = a.fan(z, true);
        let last = fan.last().copied().unwrap_or(Point3::new(f64::NAN, f64::NAN, f64::NAN));
        assert!((last.x - a.at.x).abs() < 1e-9 && (last.y - a.at.y).abs() < 1e-9 && (last.z - z).abs() < 1e-9, "r {r}: ends at the pass start, level");
        assert!(fan.iter().all(|p| p.z >= z - 1e-9 && p.z <= z + r + 1e-9), "r {r}: stays between the cut plane and the top");
        // The last chord leaves nearly horizontal: tangent to the pass.
        let prev = fan[fan.len().saturating_sub(2)];
        let run = (last.x - prev.x).hypot(last.y - prev.y);
        let rise = prev.z - last.z;
        assert!(rise / run < 0.2, "r {r}: the last chord is not tangent: rise {rise} run {run}");
        // Every point is on the circle; every chord's midpoint within the sagitta.
        let top = Point3::new(a.run_end(-1.0).x, a.run_end(-1.0).y, z + r);
        let chain: Vec<Point3> = std::iter::once(top).chain(fan.iter().copied()).collect();
        for p in &chain {
            assert!((on_circle(&a, z, *p) - r).abs() < 1e-9, "r {r}: off the circle");
        }
        for w in chain.windows(2) {
            let mid = Point3::new((w[0].x + w[1].x) / 2.0, (w[0].y + w[1].y) / 2.0, (w[0].z + w[1].z) / 2.0);
            let sag = r - on_circle(&a, z, mid);
            assert!(sag <= FAN_SAGITTA + 1e-9, "r {r}: sagitta {sag} over {FAN_SAGITTA}");
        }
    }
}

#[test]
fn exit_fan_is_the_mirror() {
    let a = arc(1.5);
    let z = -3.0;
    let up = a.fan(z, false);
    let down = a.fan(z, true);
    let end = up.last().copied().unwrap_or(Point3::new(f64::NAN, f64::NAN, f64::NAN));
    let e = a.run_end(1.0);
    assert!((end.x - e.x).abs() < 1e-9 && (end.y - e.y).abs() < 1e-9 && (end.z - (z + a.r)).abs() < 1e-9, "ends at the top over the run-out");
    assert_eq!(up.len(), down.len());
    let first = up[0];
    assert!(first.z - z < 0.1, "leaves level: first chord rises {}", first.z - z);
}

#[test]
fn no_radius_no_fan() {
    for r in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(arc(r).fan(0.0, true).is_empty(), "r {r}");
    }
}

#[test]
fn enter_is_rapid_then_a_feed_fan_and_leave_is_all_feed() {
    let a = arc(1.0);
    let z = 2.0;
    let mut b = PathBuilder::new(Point3::new(0.0, 0.0, 30.0));
    enter(&mut b, &a, z, 20.0, 800.0);
    let ms = b.moves();
    assert!(ms.len() > 4);
    assert!(ms[0].kind == MoveKind::Rapid && ms[1].kind == MoveKind::Rapid, "two rapids down to the arc top");
    assert!((ms[1].to.z - (z + a.r)).abs() < 1e-9, "the rapid stops at the arc top");
    assert!(ms[2..].iter().all(|m| m.kind == MoveKind::Feed), "the arc is feed lines only");
    let end = ms[ms.len() - 1].to;
    assert!((end.x - a.at.x).abs() < 1e-9 && (end.z - z).abs() < 1e-9);
    let mut b = PathBuilder::new(Point3::new(a.at.x, a.at.y, z));
    leave(&mut b, &a, z, 800.0);
    assert!(b.moves().iter().all(|m| m.kind == MoveKind::Feed && m.to.z >= z - 1e-9), "an exit arc is feed lines up");
}

#[test]
fn overlap_is_collinear_and_more_than_a_point() {
    let p = |x: f64, y: f64| Point2::new(x, y);
    assert!(overlaps((p(0.0, 0.0), p(5.0, 0.0)), (p(3.0, 0.0), p(8.0, 0.0))));
    assert!(overlaps((p(0.0, 0.0), p(5.0, 0.0)), (p(5.0, 0.0), p(2.0, 0.0))), "the same line back over it");
    assert!(!overlaps((p(0.0, 0.0), p(5.0, 0.0)), (p(5.0, 0.0), p(9.0, 0.0))), "meeting at an end is not an overlap");
    assert!(!overlaps((p(0.0, 0.0), p(5.0, 0.0)), (p(0.0, 1.0), p(5.0, 1.0))), "parallel and apart");
    assert!(!overlaps((p(0.0, 0.0), p(5.0, 0.0)), (p(2.0, -1.0), p(2.0, 1.0))), "a proper crossing is `hit`'s, not this");
    assert!(!overlaps((p(1.0, 1.0), p(1.0, 1.0)), (p(0.0, 1.0), p(2.0, 1.0))), "a point has no run");
}

fn decider<'a>(open: &'a crate::geo2d::Region, r_in: f64, r_out: f64) -> Decider<'a> {
    Decider { r_in, r_out, tool_r: 3.0, open, misfit: Vec::new() }
}

/// An arc whose run-in stands in stock is a straight descent and counted,
/// never an arc of a smaller radius; once the stock is cut it is the asked arc.
#[test]
fn a_blocked_run_in_is_straight_and_counted_never_smaller() {
    let open = rect(-30.0, -30.0, 30.0, 30.0);
    let mut g = Grid::new(&rect(-30.0, -30.0, 30.0, 30.0), 0.5).expect("grid");
    let mut d = decider(&open, 2.0, 2.0);
    let at = Point2::new(0.0, 0.0);
    let dir = Some(Point2::new(1.0, 0.0));
    assert_eq!(d.entry(&g, at, dir), VLead::Straight, "stock stands at the run-in");
    assert_eq!(d.misfit.len(), 1);
    assert!(d.notes().iter().any(|n| n.contains("1 vertical leads do not fit") && n.contains("(0.00, 0.00)")), "{:?}", d.notes());
    g.cut(Point2::new(-8.0, 0.0), Point2::new(8.0, 0.0), 4.0);
    match d.entry(&g, at, dir) {
        VLead::Arc(a) => assert!((a.r - 2.0).abs() < 1e-12, "the asked radius, not a smaller one: {}", a.r),
        VLead::Straight => panic!("the run-in is clear now"),
    }
    assert!(matches!(d.exit(&g, at, dir), VLead::Arc(a) if (a.r - 2.0).abs() < 1e-12));
    assert_eq!(d.misfit.len(), 1, "the fitting leads are not counted");
}

#[test]
fn radius_zero_is_straight_with_its_note_and_no_count() {
    let open = rect(-30.0, -30.0, 30.0, 30.0);
    let g = Grid::new(&rect(-30.0, -30.0, 30.0, 30.0), 0.5).expect("grid");
    let mut d = decider(&open, 0.0, 0.0);
    let dir = Some(Point2::new(1.0, 0.0));
    assert_eq!(d.entry(&g, Point2::new(0.0, 0.0), dir), VLead::Straight);
    assert_eq!(d.exit(&g, Point2::new(0.0, 0.0), dir), VLead::Straight);
    assert!(d.misfit.is_empty(), "radius 0 is asked for, not a misfit");
    assert_eq!(d.notes(), vec!["adaptive (steered): vertical lead radius 0: straight descents".to_string()]);
}

#[test]
fn no_heading_is_straight() {
    let open = rect(-30.0, -30.0, 30.0, 30.0);
    let mut g = Grid::new(&rect(-30.0, -30.0, 30.0, 30.0), 0.5).expect("grid");
    g.cut(Point2::new(-8.0, 0.0), Point2::new(8.0, 0.0), 4.0);
    let mut d = decider(&open, 1.0, 1.0);
    assert_eq!(d.entry(&g, Point2::new(0.0, 0.0), None), VLead::Straight);
    assert_eq!(d.misfit.len(), 1);
}

#[test]
fn tally_sums_lengths_and_ignores_the_rest() {
    let t = Tally::default();
    assert_eq!(t.get(), 0.0);
    t.add(2.5);
    t.add(-1.0);
    t.add(f64::NAN);
    t.add(0.0);
    t.add(1.25);
    assert!((t.get() - 3.75).abs() < 1e-12);
    let c = t.clone();
    t.add(1.0);
    assert!((c.get() - 3.75).abs() < 1e-12, "a clone is a copy of the sum");
    assert!(c != t);
}

#[test]
fn a_second_emit_of_the_same_lead_set_does_not_grow_the_seat_tally() {
    use super::super::levels::Motion;
    let set = std::sync::Arc::new(VLeads::default());
    let emit = || {
        let _m = Motion::new(30.0, None, 800.0, 400.0).with_vleads(Some(set.clone()));
        // One seat of this emit drops 3.5 mm by rapid.
        set.entry_drop.add(3.5);
        set.entry_drop.get()
    };
    let first = emit();
    let second = emit();
    assert!((first - 3.5).abs() < 1e-12 && (second - 3.5).abs() < 1e-12, "first {first}, second {second}");
}

/// A high return at plane 0 after a prior plane 0.01 above it (the ladder's
/// gap case: its own link plunges from the hop plane).
fn high_join(gap: bool, inn: VLead) -> (f64, usize) {
    use super::super::levels::Motion;
    let leads = std::sync::Arc::new(VLeads { joins_in: vec![Some(inn)], joins_out: vec![Some(VLead::Straight)], ..VLeads::default() });
    let m = Motion::new(30.0, None, 800.0, 400.0).with_vleads(Some(leads.clone()));
    let mut b = PathBuilder::new(Point3::new(-10.0, 0.0, 5.0));
    if gap {
        b.push(MoveKind::Rapid, Point3::new(-10.0, 0.0, 0.01), None);
        b.push(MoveKind::Feed, Point3::new(10.0, 0.0, 0.01), Some(500.0));
        b.push(MoveKind::Rapid, Point3::new(0.0, -10.0, 5.0), None);
        b.push(MoveKind::Plunge, Point3::new(0.0, -10.0, 0.0), Some(150.0));
        b.push(MoveKind::Rapid, Point3::new(0.0, -10.0, 5.0), None);
        b.push(MoveKind::Plunge, Point3::new(0.0, -10.0, 0.0), Some(150.0));
        b.push(MoveKind::Feed, Point3::new(0.0, -5.0, 0.0), Some(500.0));
    } else {
        b = PathBuilder::new(Point3::new(0.0, -5.0, 0.0));
    }
    let ret = Return { lift: 1.0, high: true, up: vec![Point2::new(0.0, -3.0)], via: vec![Point2::new(0.0, 3.0)], down: vec![Point2::new(0.0, 5.0)] };
    assert!(high_link(&mut b, &ret, 0, 0.0, 0.0, &m), "led");
    (leads.entry_drop.get(), b.moves().len())
}

#[test]
fn a_high_join_where_the_ladder_plunges_tells_the_budget_its_rapid_drop() {
    let arc = VLead::Arc(VArc { at: Point2::new(0.0, 5.0), dir: Point2::new(0.0, 1.0), r: 1.0 });
    // Hop plane 30; the arc's top is 1: the ladder's feed-plunge from the
    // hop is now a rapid down to the top.
    let (d, _) = high_join(true, arc);
    assert!((d - 29.0).abs() < 1e-9, "arc join: {d}");
    // A straight join lands at the lift (1.0): the same drop.
    let (d, _) = high_join(true, VLead::Straight);
    assert!((d - 29.0).abs() < 1e-9, "straight join: {d}");
    // Where the ladder's link rides a profile (a counted rapid and feeds)
    // nothing moved from feed to rapid: no allowance.
    let (d, _) = high_join(false, arc);
    assert_eq!(d, 0.0, "profile join");
}
