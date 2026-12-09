//! Laws of the entry from the air onto open-edge loops (#6102): the
//! descent is in air clear of the stock, the arc ends on the loop's start
//! tangent to it, it stays in the centre area, and where no arc fits the
//! answer is none, never a descent in material.

use super::*;
use crate::load::{LoopShape, open_loops};
use crate::region_air::{AIR_GAP, AirAsk, air_side};
use crate::Region;
use camcraft_geometry::geo2d::Loop;

const R: f64 = 5.0;
const B: f64 = 2.9;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let l = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).expect("loop");
    Region::new(vec![l]).expect("region")
}

fn air() -> AirSide {
    let rho = B / 10f64.to_radians().cos();
    let ask = AirAsk { r: R, leave: 0.0, gap: AIR_GAP, reach: 2.0 * R + AIR_GAP + 2.0 * rho + R };
    air_side(&rect(0.0, -8.0, 35.0, 8.0), &rect(-35.0, -35.0, 35.0, 35.0), &Region::empty(), ask).expect("no refusal").expect("an air side")
}

fn tool() -> ToolShape {
    ToolShape::disc(R, 0.0, false, 20.0).expect("tool")
}

fn first_loop(a: &AirSide) -> crate::load::OpenLoop {
    let shape = LoopShape { b: B, rho: B / 10f64.to_radians().cos(), fillet: 0.5, spacing: 1.0, ccw: true };
    let got = open_loops(a, Point2::new(25.0, 0.0), Point2::new(-1.0, 0.0), shape).expect("no refusal").expect("a way in");
    got.loops.first().cloned().expect("a loop")
}

#[test]
fn the_descent_is_in_air_and_the_arc_is_tangent_to_the_first_loop() {
    let a = air();
    let lp = first_loop(&a);
    let t = lp.tangent().expect("tangent");
    let lead = open_lead(&a, lp.start, t, B, (-3.0, 1.0), tool(), 0.01).expect("no refusal").expect("an arc");
    let d = lead.descent().expect("descent");
    // In air, read on the stock square itself: outside it by r + gap.
    let off = ((d.x.abs() - 35.0).max(0.0)).hypot((d.y.abs() - 35.0).max(0.0));
    assert!(off >= R + AIR_GAP - 1e-9, "descent {d:?} is {off} off the stock");
    assert!(a.clear(d));
    let pts = lead.points();
    assert!(pts.first().is_some_and(|p| crate::near(*p, d)) && pts.last().is_some_and(|p| crate::near(*p, lp.start)));
    // Tangent at the join, read on the arc itself: no corner.
    let (c, e) = (lead.center(), lp.start);
    let (vx, vy) = (e.x - c.x, e.y - c.y);
    let at_end = if lead.ccw() { Point2::new(-vy, vx) } else { Point2::new(vy, -vx) };
    let len = at_end.x.hypot(at_end.y);
    let corner = ((at_end.x * t.x + at_end.y * t.y) / len).clamp(-1.0, 1.0).acos().to_degrees();
    assert!(corner <= 0.5, "corner {corner} deg");
    assert!(((c.x - e.x).hypot(c.y - e.y) - lead.radius()).abs() < 1e-9);
    // The proof and the kind.
    assert_eq!(lead.entry().kind(), EntryKind::ArcLead);
    assert!(matches!(lead.entry().proof(), Proof::InAir(_)));
    assert!(pts.iter().all(|q| crate::in_area(&a.center().offset(ROOM_TOL).expect("grown"), *q)));
}

#[test]
fn no_arc_from_the_air_reaches_a_start_deep_in_the_stock() {
    let a = air();
    let got = open_lead(&a, Point2::new(10.0, 2.9), Point2::new(-1.0, 0.0), B, (-3.0, 1.0), tool(), 0.01).expect("no refusal");
    assert!(got.is_none(), "{got:?}");
}

#[test]
fn bad_numbers_are_refused() {
    let a = air();
    let p = Point2::new(45.0, 0.0);
    assert!(open_lead(&a, p, Point2::new(0.0, 0.0), B, (-3.0, 1.0), tool(), 0.01).is_err());
    assert!(open_lead(&a, p, Point2::new(-1.0, 0.0), 0.0, (-3.0, 1.0), tool(), 0.01).is_err());
    assert!(open_lead(&a, p, Point2::new(-1.0, 0.0), B, (f64::NAN, 1.0), tool(), 0.01).is_err());
}
