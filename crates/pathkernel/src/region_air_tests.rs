//! Pins of the air side (#6102, #5568): the open bay of the handoff
//! probe, a slot that ends on the stock edge, a closed pocket, a thin
//! wall, a narrow mouth, a keep-out, an air piece that does not join the
//! stock, a band narrower than the tool, and the descent check.

use super::*;
use camcraft_geometry::geo2d::Loop;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let l = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).expect("loop");
    Region::new(vec![l]).expect("region")
}

const R: f64 = 5.0;

fn ask() -> AirAsk {
    AirAsk { r: R, leave: 0.0, gap: AIR_GAP, reach: 2.0 * R + AIR_GAP + 1.0 }
}

fn stock() -> Region {
    rect(-35.0, -35.0, 35.0, 35.0)
}

fn side(area: &Region) -> Option<AirSide> {
    air_side(area, &stock(), &Region::empty(), ask()).expect("no refusal")
}

/// The open bay of the handoff probe: area x in [0,48], y in [-20,20] over
/// a 70x70 stock centred on the origin; the walls are at x = 0 and
/// y = +-20, the area runs past the stock edge at x = 35.
fn bay() -> Region {
    rect(0.0, -20.0, 48.0, 20.0)
}

#[test]
fn open_bay_has_an_air_side() {
    let s = side(&bay()).expect("an air side");
    // The descent area starts past the stock by r + gap and runs to the
    // reach less r: x in [40.005, 54.005].
    let (lo, hi) = s.descend().bounds().expect("bounds");
    assert!((lo.x - (35.0 + R + AIR_GAP)).abs() < 1e-3, "{lo:?}");
    assert!((hi.x - (48.0 + ask().reach - R)).abs() < 1e-2, "{hi:?}");
    // In the stock the centre is the area less R: the walls stay walls.
    assert!(s.center().contains(Point2::new(20.0, 14.9)) && !s.center().contains(Point2::new(20.0, 15.1)));
    assert!(!s.center().contains(Point2::new(4.9, 0.0)));
    // The zone is outside the stock only.
    assert!(!s.zone().contains(Point2::new(34.0, 0.0)) && s.zone().contains(Point2::new(36.0, 0.0)));
    assert!(s.passes(0.0).expect("passes"));
}

#[test]
fn a_slot_that_ends_on_the_stock_edge_is_open() {
    // The usual pick: the slot's area ends exactly on the stock outline.
    let s = side(&rect(0.0, -20.0, 35.0, 20.0)).expect("an air side");
    let (lo, _) = s.descend().bounds().expect("bounds");
    assert!((lo.x - (35.0 + R + AIR_GAP)).abs() < 1e-3, "{lo:?}");
    assert!(s.center().contains(Point2::new(33.0, 0.0)), "the centre runs through the open edge");
    assert!(s.passes(0.0).expect("passes"));
}

#[test]
fn a_thin_wall_keeps_the_pocket_closed() {
    // 1 mm of part between the area and the stock edge: not open.
    assert_eq!(side(&rect(0.0, -20.0, 34.0, 20.0)), None);
}

#[test]
fn clear_is_the_disc_test() {
    let s = side(&bay()).expect("side");
    assert!(s.clear(Point2::new(42.0, 0.0)));
    assert!(!s.clear(Point2::new(39.0, 0.0)), "the disc reaches the stock edge");
    assert!(!s.clear(Point2::new(22.0, 0.0)), "in the stock");
    assert!(!s.clear(Point2::new(70.0, 0.0)), "outside the centre area");
    assert!(!s.clear(Point2::new(f64::NAN, 0.0)));
    assert!(s.clear_by(Point2::new(41.6, 0.0), 1.0));
    assert!(!s.clear_by(Point2::new(41.6, 0.0), 2.0), "a 2 mm circle reaches the stock");
}

#[test]
fn descent_is_checked_and_nearest() {
    let s = side(&bay()).expect("side");
    let p = s.descent(Point2::new(22.0, 3.0), 1.0).expect("no refusal").expect("a descent");
    assert!(s.clear_by(p, 1.0), "{p:?}");
    assert!(p.x < 41.1 && (p.y - 3.0).abs() < 1e-3, "nearest the asked point: {p:?}");
    let q = Point2::new(45.0, -5.0);
    assert_eq!(s.descent(q, 0.5).expect("ok"), Some(q), "a clear point is kept");
    assert_eq!(s.descent(Point2::new(22.0, 0.0), 20.0).expect("ok"), None, "{NO_AIR_ROOM}");
    assert!(s.descent(Point2::new(22.0, 0.0), -1.0).is_err());
}

#[test]
fn descent_never_lands_in_a_piece_that_does_not_join() {
    let area = bay().union(&rect(80.0, -10.0, 100.0, 10.0)).expect("union");
    let s = side(&area).expect("side");
    assert!(!s.center().contains(Point2::new(90.0, 0.0)), "the far air piece is dropped");
    let p = s.descent(Point2::new(90.0, 0.0), 1.0).expect("ok").expect("a descent");
    assert!(p.x < 60.0 && s.clear_by(p, 1.0), "{p:?}");
}

#[test]
fn closed_pocket_has_no_air_side() {
    assert_eq!(side(&rect(-15.0, -15.0, 15.0, 15.0)), None);
}

#[test]
fn all_air_has_no_air_side() {
    assert_eq!(side(&rect(50.0, -10.0, 60.0, 10.0)), None);
}

#[test]
fn an_air_piece_that_does_not_join_the_stock_is_no_air_side() {
    let area = rect(-15.0, -15.0, 15.0, 15.0).union(&rect(50.0, -10.0, 60.0, 10.0)).expect("union");
    assert_eq!(side(&area), None);
}

#[test]
fn a_keep_out_closes_the_mouth() {
    let keep = rect(36.0, -40.0, 40.0, 40.0);
    assert_eq!(air_side(&rect(0.0, -20.0, 35.0, 20.0), &stock(), &keep, ask()).expect("ok"), None);
}

#[test]
fn a_narrow_mouth_does_not_pass_a_wide_path() {
    // A room in the stock with a 14 mm neck that ends on the stock edge:
    // its centre is 4 mm wide.
    let area = rect(-15.0, -15.0, 15.0, 15.0).union(&rect(0.0, -7.0, 35.0, 7.0)).expect("union");
    // The reach covers a 2.5 mm loop: 2 r + gap + 2 * 2.5, and more.
    let wide = AirAsk { reach: 25.0, ..ask() };
    let s = air_side(&area, &stock(), &Region::empty(), wide).expect("ok").expect("side");
    assert!(s.passes(0.0).expect("ok"));
    assert!(s.passes(1.5).expect("ok"));
    assert!(!s.passes(2.5).expect("ok"), "{NARROW_MOUTH}");
    assert!(s.passes(-1.0).is_err());
}

/// A band of stock narrower than the tool round a part (or on one side of
/// it), open on its outer side, is cut from the air beside it: the tool
/// centre never enters the stock.
#[test]
fn a_band_narrower_than_the_tool_has_an_air_side() {
    for w in [0.5, 1.0, 2.0, 3.0, 4.0, 9.0] {
        let part = rect(-35.0 + w, -35.0 + w, 35.0 - w, 35.0 - w);
        let s = side(&stock().difference(&part).expect("ring")).unwrap_or_else(|| panic!("a {w} mm ring"));
        assert!(s.clear(Point2::new(35.0 + R + 0.1, 0.0)), "{w}: a descent beside it");
        assert!(!s.center().contains(Point2::new(35.0 - w + R - 0.01, 0.0)), "{w}: the part stays a wall");
        let s = side(&rect(35.0 - w, -35.0, 35.0, 35.0)).unwrap_or_else(|| panic!("a {w} mm side"));
        assert!(s.clear(Point2::new(35.0 + R + 0.1, 0.0)), "{w}: a descent beside it");
    }
}

/// A slot narrower than the tool stays closed to it, though the disc dips
/// into its mouth at the stock edge.
#[test]
fn a_slot_narrower_than_the_tool_has_no_air_side() {
    assert_eq!(side(&rect(5.0, -3.0, 35.0, 3.0)), None);
    assert_eq!(side(&rect(5.0, -4.9, 48.0, 4.9)), None);
}

#[test]
fn bad_inputs_are_refused() {
    let bad = [
        AirAsk { r: 0.0, ..ask() },
        AirAsk { r: f64::NAN, ..ask() },
        AirAsk { gap: -1.0, ..ask() },
        AirAsk { leave: -0.1, ..ask() },
        AirAsk { reach: f64::INFINITY, ..ask() },
    ];
    for a in bad {
        let e = air_side(&bay(), &stock(), &Region::empty(), a).expect_err("refused");
        assert_eq!(e.reason(), BAD_AIR_INPUT);
    }
    assert_eq!(air_side(&bay(), &Region::empty(), &Region::empty(), ask()).expect("ok"), None);
}
