//! Laws of the open-edge entry loops (#6102): they start in the air with
//! their loop disc clear of the stock, the last one is laid about the
//! lane's start, they stay in the centre area, they are read against the
//! stock edge under the limit, and a narrow mouth or a wall in the way is
//! named, never planned.

use super::*;
use crate::region_air::{AIR_GAP, AirAsk, air_side};
use camcraft_geometry::geo2d::Loop;

const R: f64 = 5.0;
const B: f64 = 2.9;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let l = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).expect("loop");
    Region::new(vec![l]).expect("region")
}

fn stock() -> Region {
    rect(-35.0, -35.0, 35.0, 35.0)
}

fn shape() -> LoopShape {
    LoopShape { b: B, rho: B / 10f64.to_radians().cos(), fillet: 0.5, spacing: 1.0, ccw: true }
}

fn air(area: &Region) -> AirSide {
    let ask = AirAsk { r: R, leave: 0.0, gap: AIR_GAP, reach: 2.0 * R + AIR_GAP + 2.0 * shape().rho + R };
    air_side(area, &stock(), &Region::empty(), ask).expect("no refusal").expect("an air side")
}

/// A slot 16 wide that ends on the stock edge at x = 35.
fn slot() -> Region {
    rect(0.0, -8.0, 35.0, 8.0)
}

/// The distance from `p` to the stock square's sides (independent of the
/// air side's own check).
fn off_stock(p: Point2) -> f64 {
    let dx = (p.x.abs() - 35.0).max(0.0);
    let dy = (p.y.abs() - 35.0).max(0.0);
    dx.hypot(dy)
}

#[test]
fn the_loops_start_in_the_air_and_end_on_the_lane_start() {
    let a = air(&slot());
    let start = Point2::new(25.0, 0.0);
    let got = open_loops(&a, start, Point2::new(-1.0, 0.0), shape()).expect("no refusal").expect("a way in");
    // The first loop is laid where its loop disc is clear of the stock by
    // the gap: r + rho + gap past the edge, read on the square itself.
    assert!(off_stock(got.from) >= R + shape().rho + AIR_GAP - 1e-9, "from {:?}", got.from);
    assert!((got.run - (got.from.x - start.x)).abs() < 1e-9 && got.from.y.abs() < 1e-12);
    // The last loop's front arc is about the lane's start.
    let last = got.loops.last().expect("loops");
    assert!(last.cut.last().is_some_and(|a| crate::near(a.center, start)), "{last:?}");
    // The loops are no farther apart than the spacing, and each starts on
    // the wall v = -b (y = +b for a run to -x, counter-clockwise).
    for w in got.loops.windows(2) {
        let d = (w[1].start.x - w[0].start.x).hypot(w[1].start.y - w[0].start.y);
        assert!(d <= shape().spacing + 1e-9 && d > 0.0, "spacing {d}");
    }
    for lp in &got.loops {
        assert!((lp.start.y - B).abs() < 1e-9, "start {:?}", lp.start);
        assert!(lp.points(0.01).expect("points").iter().all(|q| q.y.abs() <= shape().rho + 1e-9 && q.x <= got.from.x + shape().rho + 1e-9));
    }
}

#[test]
fn every_loop_point_is_in_the_centre_area() {
    let a = air(&slot());
    let got = open_loops(&a, Point2::new(25.0, 0.0), Point2::new(-1.0, 0.0), shape()).expect("no refusal").expect("a way in");
    for lp in &got.loops {
        for q in lp.points(0.01).expect("points") {
            assert!(in_area(a.center(), q), "{q:?} leaves the centre area");
            // Never in the part: the slot walls are at y = +-8 inside the stock.
            assert!(q.x > 35.0 || q.y.abs() <= 8.0 - R + 1e-6, "{q:?} in the part");
        }
    }
}

#[test]
fn the_loops_read_under_the_limit_on_the_stock_edge() {
    let area = slot();
    let a = air(&area);
    let got = open_loops(&a, Point2::new(25.0, 0.0), Point2::new(-1.0, 0.0), shape()).expect("no refusal").expect("a way in");
    // The first loop is in the air, its disc the gap off the stock: it
    // reads only the raster's band past the tool edge (the law reads three
    // quarters of a cell, r / 20, outside it), far below a cut.
    let (first, _) = entry_load(&a, &area, &[], &got.loops[..1]).expect("read");
    assert!(first <= 0.05, "the first loop cuts {first}");
    // All of them: a 1 mm step on a 10 mm tool stays well under 90 degrees
    // (ae/D 0.5), and no loop slots.
    let (peak, at) = entry_load(&a, &area, &[], &got.loops).expect("read");
    assert!(peak > 0.0 && peak < 0.5, "peak {peak} at {at:?}");
}

#[test]
fn a_narrow_mouth_is_named() {
    // A slot 12 wide: its centre area is 2 wide, narrower than the band.
    let area = rect(0.0, -6.0, 35.0, 6.0);
    let a = air(&area);
    let got = open_loops(&a, Point2::new(25.0, 0.0), Point2::new(-1.0, 0.0), shape()).expect("no refusal");
    assert_eq!(got, Err(NARROW_MOUTH));
}

#[test]
fn a_wall_in_the_way_is_named() {
    // The run back from the start goes to -x, into the slot's closed end.
    let a = air(&slot());
    let got = open_loops(&a, Point2::new(20.0, 0.0), Point2::new(1.0, 0.0), shape()).expect("no refusal");
    assert_eq!(got, Err(NO_WAY_IN));
}

#[test]
fn a_start_in_the_air_lays_one_loop_there() {
    // A slot that runs 15 mm past the edge: a start in the air needs no run.
    let area = rect(0.0, -8.0, 60.0, 8.0);
    let a = air(&area);
    let start = Point2::new(50.0, 0.0);
    let got = open_loops(&a, start, Point2::new(-1.0, 0.0), shape()).expect("no refusal").expect("a way in");
    assert!(got.run <= 1e-12 && got.loops.len() == 1 && crate::near(got.from, start), "{got:?}");
}

#[test]
fn bad_numbers_are_refused() {
    let a = air(&slot());
    let p = Point2::new(25.0, 0.0);
    let d = Point2::new(-1.0, 0.0);
    let bad = [
        LoopShape { b: 0.0, ..shape() },
        LoopShape { rho: 1.0, ..shape() },
        LoopShape { fillet: -1.0, ..shape() },
        LoopShape { spacing: 0.0, ..shape() },
        LoopShape { b: f64::NAN, ..shape() },
    ];
    for s in bad {
        assert!(open_loops(&a, p, d, s).is_err(), "{s:?}");
    }
    assert!(open_loops(&a, p, Point2::new(0.0, 0.0), shape()).is_err());
}
