//! The steered plans never turn tighter than the minimum cutting radius:
//! the smallest three-point circumradius over the emitted points of every
//! pass, on ACC-2, S, T and Q at 2 mm. Ours.

use super::path::RADIUS_TOL;
use super::plan::{Caps, plan};
use super::plan_tests::{ask, shapes};
use crate::geo2d::Point2;
use crate::load::DEFAULT_OPTIMAL_LOAD as LOAD;

/// The smallest circumradius of three consecutive points (mm), read here
/// on its own, apart from the planner's.
fn smallest(pts: &[Point2]) -> f64 {
    pts.windows(3)
        .filter_map(|w| {
            let (a, b, c) = (w[0], w[1], w[2]);
            let d = |p: Point2, q: Point2| (q.x - p.x).hypot(q.y - p.y);
            let cross = ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)).abs();
            (cross > 0.0 && d(a, b) > 1e-9 && d(b, c) > 1e-9).then(|| d(a, b) * d(b, c) * d(c, a) / (2.0 * cross))
        })
        .fold(f64::INFINITY, f64::min)
}

#[test]
fn no_pass_turns_under_the_minimum_radius() {
    const RHO: f64 = 2.0;
    let caps = Caps { secs: 120.0, ..Caps::default() };
    let mut bad = Vec::new();
    for (id, _, area, stock) in shapes() {
        let p = match plan(&area, &stock, &ask(Some(RHO)), LOAD, true, caps) {
            Ok(p) => p,
            Err(e) => {
                println!("{id}: refused: {e}");
                continue;
            }
        };
        let worst = p.walks.iter().map(|w| smallest(&w.pts)).fold(f64::INFINITY, f64::min);
        println!("{id}: {} passes, smallest radius {worst:.4} mm", p.walks.len());
        if worst < RHO - RADIUS_TOL {
            bad.push(format!("{id}: {worst:.4}"));
        }
    }
    assert!(bad.is_empty(), "turns under {RHO} mm: {bad:?}");
}
