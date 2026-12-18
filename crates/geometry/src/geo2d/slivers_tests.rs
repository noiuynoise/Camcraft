//! Unit pins of the lobe pass (#6102): a needle pinched into a loop is
//! cut off, a real lobe is kept, the region only shrinks, and two real
//! pieces are never merged. Ours.

use super::*;
use crate::geo2d::Point2;

/// Height of a needle off the top wall (mm): 10 nm, ten grid cells.
const H: f64 = 1e-5;

fn lp(pts: &[(f64, f64)]) -> Loop {
    Loop { pts: pts.iter().map(|&(x, y)| Point2::new(x, y)).collect() }
}

/// A 10 x 10 square whose top wall carries a lobe pinched at (5, 10):
/// out to `a`, across to `b`, back to the pinch. As a raw member loop,
/// the way a boolean hands it on.
fn pinched(a: (f64, f64), b: (f64, f64)) -> Region {
    Region { loops: vec![lp(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (5.0, 10.0), a, b, (5.0, 10.0), (0.0, 10.0)])] }
}

fn crosses(r: &Region) -> bool {
    r.loops().iter().any(|l| Region::new(vec![l.clone()]).is_err())
}

/// The area of `a` that stands past `b`.
fn past(a: &Region, b: &Region) -> f64 {
    a.difference(b).map(|d| d.loops().iter().map(|l| l.area().abs()).sum()).unwrap_or(f64::INFINITY)
}

#[test]
fn a_needle_crossing_the_wall_is_cut_off_and_the_region_only_shrinks() {
    // The needle crosses the loop's own wall at the pinch, so its lobe
    // runs clockwise: its signed area adds to the shoelace sum while the
    // point set loses it, so shrink is read by containment.
    let r = pinched((4.0, 10.0 + H), (6.0, 10.0 + H));
    assert!(crosses(&r), "the fixture reads as a loop that crosses itself");
    let Ok(clean) = r.without_pinched_slivers(1e-4) else { panic!("lobe pass") };
    assert!(!crosses(&clean), "{clean:?}");
    assert_eq!(clean.loops().len(), 1);
    assert!(past(&clean, &r) <= GROW_TOL, "the region only shrinks");
    assert!(past(&r, &clean) > 0.0 && past(&r, &clean) < 1e-4, "only the needle goes");
    assert!((clean.area() - 100.0).abs() < 1e-9, "{}", clean.area());
}

#[test]
fn a_lobe_that_only_touches_its_loop_is_no_crossing_and_is_kept() {
    let r = pinched((6.0, 10.0 + H), (4.0, 10.0 + H));
    assert!(!crosses(&r), "the even-odd split reads one loop");
    assert_eq!(r.without_pinched_slivers(1e-4).ok(), Some(r.clone()), "kept byte for byte");
}

#[test]
fn a_real_lobe_is_kept_and_the_loop_still_refuses() {
    let r = pinched((4.0, 11.0), (6.0, 11.0));
    assert!(crosses(&r));
    let Ok(clean) = r.without_pinched_slivers(1e-4) else { panic!("lobe pass") };
    assert_eq!(clean, r, "a lobe of 1 mm2 is no sliver: the region is returned as it is");
    assert!(crosses(&clean), "the refusal stands");
}

#[test]
fn two_real_pieces_are_never_merged_into_one() {
    // Two squares that touch at one corner, as one loop (a bow tie).
    let r = Region { loops: vec![lp(&[(0.0, 0.0), (5.0, 0.0), (5.0, 5.0), (10.0, 5.0), (10.0, 10.0), (5.0, 10.0), (5.0, 5.0), (0.0, 5.0)])] };
    assert!(crosses(&r));
    let Ok(clean) = r.without_pinched_slivers(1e-4) else { panic!("lobe pass") };
    assert_eq!(clean, r);
}

#[test]
fn a_simple_region_and_its_holes_are_kept_byte_for_byte() {
    let Ok(r) = Region::new(vec![lp(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]), lp(&[(2.0, 2.0), (3.0, 2.0), (3.0, 3.0)])]) else {
        panic!("plate")
    };
    assert_eq!(r.without_pinched_slivers(1e-4).ok(), Some(r.clone()));
    // A pinched hole is not touched: only material lobes are dropped.
    let hole = Region { loops: vec![lp(&[(0.0, 0.0), (0.0, 10.0), (5.0, 10.0), (4.0, 10.0 + H), (6.0, 10.0 + H), (5.0, 10.0), (10.0, 10.0), (10.0, 0.0)])] };
    assert!(!hole.loops()[0].is_ccw());
    assert_eq!(hole.without_pinched_slivers(1e-4).ok(), Some(hole.clone()));
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let r = pinched((6.0, 10.0 + H), (4.0, 10.0 + H));
        assert_eq!(r.without_pinched_slivers(bad).ok(), Some(r.clone()), "min {bad}");
    }
}

#[test]
fn outer_slivers_drop_material_only() {
    let Ok(plate) = Region::new(vec![lp(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)])]) else { panic!("plate") };
    let speck = lp(&[(20.0, 0.0), (20.3, 0.0), (20.3, 0.000_002)]);
    let pore = lp(&[(6.0, 6.0), (6.3, 6.000_002), (6.3, 6.0)]);
    let r = Region { loops: vec![plate.loops()[0].clone(), speck, pore.clone()] };
    let Ok(clean) = r.without_outer_slivers(1e-4) else { panic!("outer pass") };
    assert_eq!(clean.loops(), &[plate.loops()[0].clone(), pore], "the speck goes, the pore stays");
    assert!(past(&clean, &r) <= GROW_TOL);
}

#[test]
fn a_drop_that_would_orphan_a_hole_is_refused() {
    // A speck of 8.1e-5 mm2 with a pore in it: dropping the speck alone
    // would leave the pore as material with no parent, a growth.
    let speck = lp(&[(20.0, 0.0), (20.009, 0.0), (20.009, 0.009), (20.0, 0.009)]);
    let pore = lp(&[(20.003, 0.003), (20.003, 0.006), (20.006, 0.006), (20.006, 0.003)]);
    let r = Region { loops: vec![speck, pore] };
    assert!(r.loops()[0].is_ccw() && !r.loops()[1].is_ccw());
    assert_eq!(r.without_outer_slivers(1e-4).ok(), Some(r.clone()), "the region never grows");
}
