//! Pins of the air side (#6102, #5568): the open bay of the handoff
//! probe, a closed pocket, a narrow mouth, an air piece that does not
//! join the stock, and the descent check.

use super::*;
use camcraft_geometry::geo2d::Loop;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let l = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).expect("loop");
    Region::new(vec![l]).expect("region")
}

const R: f64 = 5.0;

/// The open bay: area x in [0,48], y in [-20,20] over a 70x70 stock
/// centred on the origin; the walls are at x = 0 and y = +-20, the area is
/// open past the stock edge at x = 35. Its centre area is the area less R.
fn bay() -> (Region, Region) {
    (rect(R, -20.0 + R, 48.0 - R, 20.0 - R), rect(-35.0, -35.0, 35.0, 35.0))
}

#[test]
fn open_bay_has_an_air_side() {
    let (center, stock) = bay();
    let side = air_side(&center, &stock, R, AIR_GAP).expect("no refusal").expect("an air side");
    // The descent area is x in [35 + R + gap, 43].
    let (lo, hi) = side.descend().bounds().expect("bounds");
    assert!((lo.x - (35.0 + R + AIR_GAP)).abs() < 1e-3, "descend starts past the stock by r + gap: {lo:?}");
    assert!((hi.x - 43.0).abs() < 1e-6 && (lo.y + 15.0).abs() < 1e-6 && (hi.y - 15.0).abs() < 1e-6);
    // The air zone is what the disc sweeps outside the stock: x in [35, 48].
    let (zlo, zhi) = side.zone().bounds().expect("zone bounds");
    assert!((zlo.x - 35.0).abs() < 1e-3 && (zhi.x - 48.0).abs() < 1e-3, "{zlo:?} {zhi:?}");
    assert!(side.passes(0.0).expect("passes"));
}

#[test]
fn clear_is_the_disc_test() {
    let (center, stock) = bay();
    let side = air_side(&center, &stock, R, AIR_GAP).expect("ok").expect("side");
    assert!(side.clear(Point2::new(42.0, 0.0)));
    assert!(!side.clear(Point2::new(39.0, 0.0)), "the disc reaches the stock edge");
    assert!(!side.clear(Point2::new(22.0, 0.0)), "in the stock");
    assert!(!side.clear(Point2::new(46.0, 0.0)), "outside the centre area (into the wall)");
    assert!(!side.clear(Point2::new(f64::NAN, 0.0)));
    assert!(side.clear_by(Point2::new(41.6, 0.0), 1.0));
    assert!(!side.clear_by(Point2::new(41.6, 0.0), 2.0), "a 2 mm circle reaches the stock or the wall");
}

#[test]
fn descent_is_checked_and_nearest() {
    let (center, stock) = bay();
    let side = air_side(&center, &stock, R, AIR_GAP).expect("ok").expect("side");
    let p = side.descent(Point2::new(22.0, 3.0), 1.0).expect("no refusal").expect("a descent");
    assert!(side.clear_by(p, 1.0), "{p:?}");
    assert!(p.x < 41.1 && (p.y - 3.0).abs() < 1e-3, "nearest the asked point: {p:?}");
    // A point already clear is kept.
    let q = Point2::new(42.0, -5.0);
    assert_eq!(side.descent(q, 0.5).expect("ok"), Some(q));
    // The descent area is 3 mm wide: no room for a 2 mm circle.
    assert_eq!(side.descent(Point2::new(22.0, 0.0), 2.0).expect("ok"), None);
    assert!(side.descent(Point2::new(22.0, 0.0), -1.0).is_err());
}

#[test]
fn closed_pocket_has_no_air_side() {
    let stock = rect(-35.0, -35.0, 35.0, 35.0);
    let center = rect(-10.0, -10.0, 10.0, 10.0);
    assert_eq!(air_side(&center, &stock, R, AIR_GAP).expect("ok"), None);
}

#[test]
fn all_air_has_no_air_side() {
    let stock = rect(-35.0, -35.0, 35.0, 35.0);
    let center = rect(50.0, -10.0, 60.0, 10.0);
    assert_eq!(air_side(&center, &stock, R, AIR_GAP).expect("ok"), None);
}

#[test]
fn an_air_piece_that_does_not_join_the_stock_is_no_air_side() {
    let stock = rect(-35.0, -35.0, 35.0, 35.0);
    let center = rect(-10.0, -10.0, 10.0, 10.0).union(&rect(50.0, -10.0, 60.0, 10.0)).expect("union");
    assert_eq!(air_side(&center, &stock, R, AIR_GAP).expect("ok"), None);
}

#[test]
fn a_narrow_mouth_does_not_pass_a_wide_path() {
    // A wide room in the stock with a 4 mm neck (centre area) out to the air.
    let stock = rect(-35.0, -35.0, 35.0, 35.0);
    let center = rect(-10.0, -10.0, 10.0, 10.0).union(&rect(5.0, -2.0, 50.0, 2.0)).expect("union");
    let side = air_side(&center, &stock, R, AIR_GAP).expect("ok").expect("side");
    assert!(side.passes(0.0).expect("ok"));
    assert!(side.passes(1.5).expect("ok"));
    assert!(!side.passes(2.5).expect("ok"), "{NARROW_MOUTH}");
    assert!(side.passes(-1.0).is_err());
}

#[test]
fn bad_inputs_are_refused() {
    let (center, stock) = bay();
    for (r, gap) in [(0.0, AIR_GAP), (f64::NAN, AIR_GAP), (R, -1.0), (R, f64::INFINITY)] {
        let e = air_side(&center, &stock, r, gap).expect_err("refused");
        assert_eq!(e.reason(), BAD_AIR_INPUT);
    }
    assert_eq!(air_side(&center, &Region::empty(), R, AIR_GAP).expect("ok"), None);
}
