//! #6102: the pocket region on a part (`area::pocket_region_on_part`, the
//! no-extra path through `minus_standing`) on a shelf with a curved,
//! tessellated wall: a D-ended bar (a 72-gon boss whose wall overhangs
//! by 10 nm, so its near-vertical facets cast shadows a grid cell wide)
//! that runs into a wall at the shelf's end. Every loop of the region
//! reads alone (no loop crosses itself) and the region is the shelf less
//! the bar's footprint. A guard of the path, not a red case: this mesh
//! does not pinch the shelf outline the way the user's part did, so it
//! holds without the lobe pass (`Region::without_pinched_slivers`, pinned
//! in `geo2d::slivers` and held out of `minus_standing` until a synthetic
//! shelf pinches). Ours; no vendor material consulted.

use super::area::pocket_region_on_part;
use super::*;
use crate::geo2d::Point2;
use crate::geometry::Point3;
use crate::units::Unit;

const N: usize = 72;
const R: f64 = 7.5;

/// A boss of `N` facets on (0, 0), radius R at Z0 and R + `over` at Z20.
fn boss(over: f64) -> Vec<Triangle> {
    let ring = |i: usize, z: f64, r: f64| {
        let a = std::f64::consts::TAU * (i % N) as f64 / N as f64;
        Point3::new(r * a.cos(), r * a.sin(), z)
    };
    let mut f = Vec::with_capacity(4 * N);
    for i in 0..N {
        let (b0, b1, t0, t1) = (ring(i, 0.0, R), ring(i + 1, 0.0, R), ring(i, 20.0, R + over), ring(i + 1, 20.0, R + over));
        f.extend([Triangle::new(b0, b1, t1), Triangle::new(b0, t1, t0)]);
        f.extend([Triangle::new(Point3::new(0.0, 0.0, 20.0), t0, t1), Triangle::new(Point3::ZERO, b1, b0)]);
    }
    f
}

fn boxf(lo: [f64; 3], hi: [f64; 3]) -> Vec<Triangle> {
    crate::geometry::cube(Point3::new(lo[0], lo[1], lo[2]), Point3::new(hi[0], hi[1], hi[2])).facets.to_vec()
}

#[test]
fn a_shelf_round_a_tessellated_boss_has_no_loop_that_crosses_itself() {
    let part = [boss(1e-5), boxf([0.0, -R, 0.0], [40.0, R, 20.0]), boxf([30.0, -40.0, 0.0], [40.0, 40.0, 20.0])].concat();
    let shelf = [(-20.0, -15.0), (30.0, -15.0), (30.0, 15.0), (-20.0, 15.0)].map(|(x, y)| Point2::new(x, y));
    let Ok(shelf) = Loop::new(shelf.to_vec()) else { panic!("shelf") };
    let region = match pocket_region_on_part(vec![shelf], &part, &[19.05, 12.3, 7.1], Unit::Millimeters) {
        Ok(r) => r,
        Err(e) => panic!("the shelf: {e}"),
    };
    for l in region.loops() {
        assert!(Region::new(vec![l.clone()]).is_ok(), "a loop of {} points, {:e} mm2, crosses itself", l.points().len(), l.area());
    }
    // The shelf less the bar and the half 72-gon (its widest ring, R + 10 nm, at the top).
    let half = 0.25 * N as f64 * R * R * (std::f64::consts::TAU / N as f64).sin();
    let want = 50.0 * 30.0 - 30.0 * 2.0 * R - half;
    assert!((region.area() - want).abs() < 1e-2, "area {} against {want}", region.area());
}
