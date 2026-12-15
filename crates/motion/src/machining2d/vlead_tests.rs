//! Tests of the vertical leads' geometry, posting and decision on synthetic
//! shapes (the posted-path tests are in `adaptive_steered_tests` and the
//! app's `steered_vlead`).

use super::*;
use crate::cl::MoveKind;
use crate::machining2d::adaptive::air_zones_tests::rect;
use crate::machining2d::adaptive::steer::grid::Grid;
use crate::machining2d::vlead_map::{Decider, overlaps};

fn arc(r: f64) -> VArc {
    VArc { at: Point2::new(4.0, -2.0), dir: Point2::new(0.6, 0.8), r, xy: None }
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
fn xy_arcs_are_quarter_circles_tangent_at_both_ends() {
    let b = Point2::new(3.0, 1.0);
    let d = Point2::new(0.6, -0.8);
    for left in [true, false] {
        for (x, inn) in [(XyArc::lead_in(b, d, 1.5, left), true), (XyArc::lead_out(b, d, 1.5, left), false)] {
            let pass_end = if inn { x.to } else { x.from };
            assert!((pass_end.x - b.x).abs() < 1e-12 && (pass_end.y - b.y).abs() < 1e-12, "meets the pass at b");
            let t = x.tangent(b);
            assert!((t.x - d.x).abs() < 1e-9 && (t.y - d.y).abs() < 1e-9, "tangent on the pass at b: {t:?}");
            // The far end's tangent is the normal: a quarter circle.
            let far = if inn { x.from } else { x.to };
            let tf = x.tangent(far);
            assert!((tf.x * d.x + tf.y * d.y).abs() < 1e-9, "quarter turn");
            let fan = x.fan();
            assert!(fan.len() > 2);
            let last = fan[fan.len() - 1];
            assert!((last.x - x.to.x).abs() < 1e-12 && (last.y - x.to.y).abs() < 1e-12);
            let mut prev = x.from;
            for p in &fan {
                assert!(((p.x - x.c.x).hypot(p.y - x.c.y) - 1.5).abs() < 1e-9, "on the circle");
                let mid = Point2::new((prev.x + p.x) / 2.0, (prev.y + p.y) / 2.0);
                assert!(1.5 - (mid.x - x.c.x).hypot(mid.y - x.c.y) <= FAN_SAGITTA + 1e-9, "sagitta");
                prev = *p;
            }
            assert_eq!(x.chords().len(), fan.len());
        }
    }
}
