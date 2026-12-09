//! Pins of the air growth area (#5568): the open bay and the slot that
//! ends on the stock edge of `region_air_tests`.

use super::*;
use crate::region_air::{AIR_GAP, AirAsk, air_side};
use camcraft_geometry::geo2d::Loop;

const R: f64 = 5.0;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let l = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).expect("loop");
    Region::new(vec![l]).expect("region")
}

fn side(area: &Region, room: f64) -> AirSide {
    let ask = AirAsk { r: R, leave: 0.0, gap: AIR_GAP, reach: 2.0 * R + AIR_GAP + 2.0 * room + 1.0 };
    air_side(area, &rect(-35.0, -35.0, 35.0, 35.0), &Region::empty(), ask).expect("ok").expect("an air side")
}

#[test]
fn the_growth_keeps_the_air_near_the_stock() {
    for area in [rect(0.0, -20.0, 48.0, 20.0), rect(0.0, -20.0, 35.0, 20.0)] {
        let s = side(&area, 2.02);
        let g = air_growth(&s, Point2::new(17.5, 0.0), 2.02).expect("ok").expect("a growth");
        assert!(s.clear_by(g.seed, 2.02), "{:?}", g.seed);
        assert!(g.center.contains(g.seed) && s.center().contains(g.seed));
        let (_, hi) = g.center.bounds().expect("bounds");
        let edge = 35.0 + R + AIR_GAP + 2.0 * 2.02 + GROWTH_AIR_PER_R * R;
        assert!(hi.x <= edge + 1e-3, "{hi:?}");
        assert!(g.center.difference(s.center()).expect("diff").area() < 1e-6, "inside the air side's centre");
        assert!(g.center.contains(Point2::new(20.0, 0.0)), "the stock side is kept");
    }
}

#[test]
fn bad_inputs_are_refused_and_no_room_is_none() {
    let s = side(&rect(0.0, -20.0, 48.0, 20.0), 2.0);
    assert!(air_growth(&s, Point2::new(f64::NAN, 0.0), 1.0).is_err());
    assert!(air_growth(&s, Point2::new(20.0, 0.0), -1.0).is_err());
    assert_eq!(air_growth(&s, Point2::new(20.0, 0.0), 30.0).expect("ok"), None);
}
