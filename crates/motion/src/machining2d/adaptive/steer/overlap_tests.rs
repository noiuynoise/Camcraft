//! Gate 1 of the steered planner: the overlap read on the grid against
//! exact answers, and against the load the old planner's stock reads on the
//! same moves. Ours.

use super::super::air_zones_tests::{poly, rect};
use super::super::raster::Raster;
use super::grid::Grid;
use super::stock::Stock;
use super::overlap::Cutter;
use crate::geo2d::{Point2, Region};
use crate::load::load_at_rim;

const R: f64 = 5.0;
/// The step the planner takes (mm).
const STEP: f64 = 0.2;

fn p(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

fn disc(c: Point2, r: f64) -> Region {
    let n = 1440;
    poly(&(0..n).map(|k| f64::from(k) * std::f64::consts::TAU / f64::from(n)).map(|a| (c.x + r * a.cos(), c.y + r * a.sin())).collect::<Vec<_>>())
}

/// One state: a name, the stock (as a region and as an exact test), the
/// cutter's centre after the step and its heading.
struct State {
    name: String,
    stock: Region,
    inside: Box<dyn Fn(Point2) -> bool>,
    c: Point2,
    u: Point2,
    /// The overlap by hand (of D), where it has a closed form.
    hand: Option<f64>,
}

/// The exact overlap: a fine sampling of the leading half circle on the
/// exact stock, less the disc the cutter stood in before the step.
fn exact(s: &State) -> f64 {
    let n = 200_000;
    let from = p(s.c.x - STEP * s.u.x, s.c.y - STEP * s.u.y);
    let hit = (0..n)
        .filter(|&k| {
            let l = R * (2.0 * (f64::from(k) + 0.5) / f64::from(n) - 1.0);
            let a = (R * R - l * l).sqrt();
            let q = p(s.c.x + a * s.u.x - l * s.u.y, s.c.y + a * s.u.y + l * s.u.x);
            (s.inside)(q) && (q.x - from.x).hypot(q.y - from.y) >= R
        })
        .count();
    hit as f64 / f64::from(n)
}

fn states() -> Vec<State> {
    let mut out = Vec::new();
    // A straight front turned by `deg`, its stock on the right, met by `ae`
    // on the side and then with the heading tilted into it by 10 degrees.
    for deg in [0.0f64, 7.0, 30.0, 45.0, 63.0, 90.0] {
        for ae in [0.2, 0.8, 1.464, 1.538, 3.0] {
            for tilt in [0.0f64, 10.0] {
                let t = deg.to_radians();
                let (f, nrm) = (p(t.cos(), t.sin()), p(-t.sin(), t.cos()));
                let on = move |a: f64, b: f64| (a * f.x + b * nrm.x, a * f.y + b * nrm.y);
                let stock = poly(&[on(-30.0, -20.0), on(30.0, -20.0), on(30.0, 0.0), on(-30.0, 0.0)]);
                let c = on(0.0, R - ae);
                let h = (deg - tilt).to_radians();
                let inside = move |q: Point2| q.x * nrm.x + q.y * nrm.y <= 0.0 && q.x * nrm.x + q.y * nrm.y >= -20.0;
                // Right side to the front: phi(ae) past the normal, tilted.
                let phi = ((R - ae) / R).acos();
                let hand = (phi + tilt.to_radians() < std::f64::consts::FRAC_PI_2).then(|| (1.0 - (phi + tilt.to_radians()).cos()) / 2.0);
                let side = if tilt > 0.0 && tilt.to_radians() > phi { None } else { hand };
                out.push(State { name: format!("straight {deg:.0} deg ae {ae} tilt {tilt:.0}"), stock, inside: Box::new(inside), c: p(c.0, c.1), u: p(h.cos(), h.sin()), hand: side });
            }
        }
    }
    // Round a boss (convex) and inside a bore (concave), the stock on the
    // right, the radial depth `ae`.
    for rb in [8.0, 20.0] {
        for ae in [0.8, 1.464] {
            let d = rb + R - ae;
            let inside = move |q: Point2| q.x.hypot(q.y) <= rb;
            out.push(State { name: format!("convex R{rb} ae {ae}"), stock: disc(p(0.0, 0.0), rb), inside: Box::new(inside), c: p(0.0, d), u: p(1.0, 0.0), hand: None });
            let d = rb - R + ae;
            let block = rect(-28.0, -28.0, 28.0, 28.0);
            let Ok(stock) = block.difference(&disc(p(0.0, 0.0), rb)) else { panic!("bore") };
            let inside = move |q: Point2| q.x.hypot(q.y) >= rb && q.x.abs() <= 28.0 && q.y.abs() <= 28.0;
            out.push(State { name: format!("concave R{rb} ae {ae}"), stock, inside: Box::new(inside), c: p(0.0, -d), u: p(1.0, 0.0), hand: None });
        }
    }
    // A sliver `w` thick: along the cutter's side, end-on at the middle of
    // the cutter, and lying square across its way.
    for w in [0.01, 0.05, 0.3] {
        let mk = |y0: f64| rect(-20.0, y0, 20.0, y0 + w);
        out.push(State { name: format!("sliver {w} along the side"), stock: mk(-R), inside: Box::new(move |q| (-R..=-R + w).contains(&q.y) && q.x.abs() <= 20.0), c: p(0.0, 0.0), u: p(1.0, 0.0), hand: Some(w / (2.0 * R)) });
        out.push(State { name: format!("sliver {w} end-on at the middle"), stock: mk(0.31), inside: Box::new(move |q| (0.31..=0.31 + w).contains(&q.y) && q.x.abs() <= 20.0), c: p(0.0, 0.0), u: p(1.0, 0.0), hand: Some(w / (2.0 * R)) });
        let x0 = R - 0.1;
        out.push(State { name: format!("sliver {w} square across"), stock: rect(x0, -20.0, x0 + w, 20.0), inside: Box::new(move |q| (x0..=x0 + w).contains(&q.x) && q.y.abs() <= 20.0), c: p(0.0, 0.0), u: p(1.0, 0.0), hand: None });
    }
    out
}

/// The reading of `s` on a grid of cell `h`, its cells shifted by `by`.
fn read(s: &State, h: f64, by: Point2) -> f64 {
    let mv = |q: Point2| p(q.x + by.x, q.y + by.y);
    let loops: Vec<_> = s.stock.loops().iter().map(|l| crate::geo2d::Loop::new(l.points().iter().map(|&q| mv(q)).collect())).collect::<Result<_, _>>().unwrap_or_else(|e| panic!("{e}"));
    // A far corner pins the grid's origin, so the shift is a sub-cell one.
    let pin = poly(&[(-60.0, -60.0), (-59.0, -60.0), (-60.0, -59.0)]);
    let stock = Region::new(loops).and_then(|r| r.union(&pin)).unwrap_or_else(|e| panic!("{e}"));
    let mut g = Grid::new(&stock, h).unwrap_or_else(|e| panic!("{e}"));
    let c = mv(s.c);
    let from = p(c.x - STEP * s.u.x, c.y - STEP * s.u.y);
    g.cut(from, from, R);
    Cutter::new(R, h).overlap(&g, c, s.u)
}

/// What the old planner's stock reads (as a load) at the same place.
fn oracle(s: &State) -> f64 {
    let (d, h) = (2.0 * R, 2.0 * R / super::super::GRID_PER_D);
    let mut ras = Raster::from_region(&s.stock, h, 3.0 * R).unwrap_or_else(|e| panic!("{e}"));
    ras.open_air(&rect(-90.0, -90.0, 90.0, 90.0));
    let from = p(s.c.x - STEP * s.u.x, s.c.y - STEP * s.u.y);
    ras.cut(from, from, R);
    let rim = crate::quality::rim_for(d, h);
    load_at_rim(ras.engage(s.c, s.u, rim), d, rim)
}

/// The overlap read on the grid's safe layer is never under the exact
/// answer, at every place of the cells, for every cell, on every state:
/// slivers and films square across the way included (a film thinner than a
/// cell is read as the cell). Over it (the safe side) by at most three
/// quarters of the margin between the full step (14.64 % of D) and the
/// limit (15.38 %) for the cells the planner takes (D / 500 and finer), the
/// most in a tight bore (+0.52 % of D at 0.02 mm); slivers and films are
/// printed and not held on that side.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn the_overlap_reads_the_exact_width() {
    let cells = [0.08, 0.04, 0.025, 0.02, 0.01];
    let mut worst = [(0.0f64, 0.0f64); 5];
    let mut under = 0.0f64;
    for s in states() {
        let want = exact(&s);
        if let Some(by_hand) = s.hand {
            assert!((want - by_hand).abs() < 3e-4, "{}: {want} by sampling, {by_hand} by hand", s.name);
        }
        let mut row = format!("{:<36} exact {:6.2}  old {:6.2} |", s.name, 100.0 * want, 100.0 * oracle(&s));
        for (k, &h) in cells.iter().enumerate() {
            let e: Vec<f64> = (0..16).map(|i| read(&s, h, p(h * f64::from(i % 4) / 4.0 + 0.1 * h, h * f64::from(i / 4) / 4.0 + 0.1 * h)) - want).collect();
            let (lo, hi) = e.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |m, &v| (m.0.min(v), m.1.max(v)));
            row += &format!(" {h}: {:+.2}..{:+.2}", 100.0 * lo, 100.0 * hi);
            under = under.min(lo);
            if !s.name.starts_with("sliver") || s.name.contains("0.3") && !s.name.contains("across") {
                worst[k] = (worst[k].0.min(lo), worst[k].1.max(hi));
            }
        }
        println!("{row}");
    }
    println!("worst (slivers under 0.3 and across aside), % of D, cells {cells:?}: {:?}", worst.map(|w| ((1e4 * w.0).round() / 100.0, (1e4 * w.1).round() / 100.0)));
    let margin = 0.05 * crate::load::DEFAULT_OPTIMAL_LOAD;
    assert!(under >= -1e-12, "read under the exact answer by {under}");
    assert!(worst[3..].iter().all(|w| w.1 < 0.75 * margin), "{worst:?}");
}

/// A cut is taken back exactly.
#[test]
fn an_undone_cut_leaves_the_grid_as_it_was() {
    let mut g = Grid::new(&rect(0.0, 0.0, 40.0, 30.0), 0.05).unwrap_or_else(|e| panic!("{e}"));
    let n = g.standing();
    assert_eq!(n, 800 * 600);
    let m = g.mark();
    let a = g.cut_cells(p(0.0, 10.0), p(30.0, 12.0), R);
    let b = g.cut_cells(p(30.0, 12.0), p(30.0, 25.0), R);
    assert!(a > 0 && b > 0 && g.standing() == n - a - b && g.clear(p(0.0, 10.0), p(30.0, 12.0), R));
    g.undo(m);
    assert_eq!(g.standing(), n);
    assert!(!g.clear(p(0.0, 10.0), p(30.0, 12.0), R));
}
