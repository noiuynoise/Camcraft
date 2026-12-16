//! Gate 2 of the steered planner: passes one at a time on a straight front
//! that meets a wall. Ours.

use super::super::air_zones_tests::{poly, rect};
use super::fence::Fence;
use super::grid::{Grid, cell_for};
use super::stock::Stock;
use super::overlap::Cutter;
use super::path::{INSET, Law, Pass, Pose, Start, Steer, smoothed};
use crate::geo2d::{Point2, Region};
use crate::load::DEFAULT_OPTIMAL_LOAD as LOAD;

const R: f64 = 5.0;
const STEP: f64 = 2.0 * R * LOAD;

pub(super) fn law(turn: f64) -> Law {
    Law { r: R, target: LOAD, limit: 1.05 * LOAD, bite: 0.005, turn, climb: true, step: 0.2 }
}

struct Run {
    passes: Vec<Pass>,
    /// Per pass: the stock left within reach above the line the pass cut
    /// down to (mm2).
    left: Vec<f64>,
}

/// Passes along the front `y = 0` (stock under it, air over it and at
/// `x < 0`) toward a wall from `(len, 0)` at `deg` to the front, the stock
/// in between.
fn run(deg: f64, len: f64, n: usize, turn: f64) -> (Run, Region, Region) {
    let (s, c) = deg.to_radians().sin_cos();
    let deep = 75.0;
    let part = poly(&[(len, 0.0), (len - c * 2.0 * deep / s, -2.0 * deep), (len + 30.0, -2.0 * deep), (len + 30.0, 40.0), (len, 40.0)]);
    let part = if deg < 90.0 { poly(&[(len, 0.0), (len - c * 2.0 * deep / s, -2.0 * deep), (len + 60.0, -2.0 * deep), (len + 60.0, 0.0)]) } else { part };
    let stock = rect(0.0, -deep, len + 5.0, 0.0).difference(&part).unwrap_or_else(|e| panic!("{e}"));
    let room = rect(-30.0, -deep, len + 30.0, 30.0);
    let keep = part.offset(R + 0.006).unwrap_or_else(|e| panic!("{e}"));
    let opened = room.difference(&keep).and_then(|l| l.offset_round(-turn, 2.5e-4)).and_then(|l| l.offset_round(turn, 2.5e-4));
    let legal = opened.unwrap_or_else(|e| panic!("{e}"));
    let reach = legal.offset(R).and_then(|l| l.intersect(&stock)).unwrap_or_else(|e| panic!("{e}"));
    let hard = Fence::new(&legal).unwrap_or_else(|e| panic!("{e}"));
    let fence = legal.offset_round(-INSET, 2.5e-4).map_err(|e| e.to_string()).and_then(|l| Fence::new(&l)).unwrap_or_else(|e| panic!("{e}"));
    let mut grid = Grid::new(&reach, cell_for(0.02, 2.0 * R)).unwrap_or_else(|e| panic!("{e}"));
    let cutter = Cutter::new(R, grid.h);
    let mut st = Steer { grid: &mut grid, cutter: &cutter, fence: &fence, hard: &hard, law: law(turn), barrier: None };
    let (mut passes, mut left) = (Vec::new(), Vec::new());
    let t0 = std::time::Instant::now();
    for k in 1..=n {
        let y = R - k as f64 * STEP;
        let start = Start { pose: Pose { p: Point2::new(-R - 0.5, y), u: Point2::new(1.0, 0.0) }, straight: R + 0.5 };
        let mark = st.grid.mark();
        let raw = st.pass(&start);
        st.grid.undo(mark);
        let pts = (0..3).fold(raw.pts.clone(), |p, _| smoothed(&p));
        let (pts, loads) = match st.walk(&pts, law(turn).limit) {
            Some(l) => (pts, l),
            None => {
                println!("  {deg} deg, turn {turn}, pass {k}: the smoothed path does not hold, the raw one is kept");
                st.grid.undo(mark);
                let l = st.walk(&raw.pts, 1.0).unwrap_or_default();
                (raw.pts.clone(), l)
            }
        };
        st.grid.keep();
        let above = (0..(len / 0.05) as usize * (k as f64 * STEP / 0.05) as usize)
            .map(|i| (i % (len / 0.05) as usize, i / (len / 0.05) as usize))
            .filter(|&(i, j)| st.grid.at(Point2::new(0.05 * (i as f64 + 0.5), -0.05 * (j as f64 + 0.5))))
            .count() as f64
            * 0.05
            * 0.05;
        left.push(above);
        passes.push(Pass { pts, loads, ..raw });
    }
    println!("{deg} deg, turn {turn}: {:.1} s", t0.elapsed().as_secs_f64());
    (Run { passes, left }, stock, keep)
}

#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn every_pass_on_a_straight_front_is_full_in_the_middle() {
    let mut doc = Vec::new();
    let mut over = 0.0f64;
    let cases: Vec<(f64, f64, usize, f64)> = [(90.0, 80.0, 12), (45.0, 90.0, 12), (10.0, 150.0, 12), (90.0, 80.0, 45)].iter().flat_map(|c| [(c.0, c.1, c.2, 0.5), (c.0, c.1, c.2, 2.0)]).collect();
    let runs: Vec<_> = std::thread::scope(|s| {
        let h: Vec<_> = cases.iter().map(|&(deg, len, n, turn)| s.spawn(move || run(deg, len, n, turn))).collect();
        h.into_iter().map(|h| h.join().unwrap_or_else(|_| panic!("a run"))).collect()
    });
    for ((deg, _, _, turn), (r, stock, keep)) in cases.into_iter().zip(runs) {
        {
            println!("wall at {deg} deg, turn {turn}");
            for (k, (p, left)) in r.passes.iter().zip(&r.left).enumerate() {
                let seg = |i: usize| (p.pts[i + 1].x - p.pts[i].x).hypot(p.pts[i + 1].y - p.pts[i].y);
                let total: f64 = (0..p.loads.len()).map(seg).sum();
                let full: f64 = (0..p.loads.len()).filter(|&i| p.loads[i] > 0.9 * LOAD).map(seg).sum();
                let top = p.loads.iter().copied().fold(0.0, f64::max);
                assert!(full / total > 0.65, "pass {}: {:.1} % full", k + 1, 100.0 * full / total);
                println!("  {:>2}: {:6.1} mm, {:5.1} % at 0.9 of the target or more, worst {:.2} %, left above {:.3} mm2, end {:?}, back {}", k + 1, total, 100.0 * full / total, 100.0 * top, left, p.end, p.back);
            }
            let lens: Vec<f64> = r.passes.iter().map(|p| p.loads.iter().copied().fold(0.0, f64::max)).collect();
            over = over.max(lens.iter().copied().fold(0.0, f64::max));
            let geo = |g: &Region| g.loops().iter().map(|l| l.points().iter().map(|q| [q.x, q.y]).collect::<Vec<_>>()).collect::<Vec<_>>();
            doc.push(serde_json::json!({"deg": deg, "turn": turn, "stock": geo(&stock), "keep": geo(&keep), "left": r.left,
                "passes": r.passes.iter().map(|p| serde_json::json!({"pts": p.pts.iter().map(|q| [q.x, q.y]).collect::<Vec<_>>(), "loads": p.loads, "end": format!("{:?}", p.end)})).collect::<Vec<_>>()}));
        }
    }
    if let Ok(out) = std::env::var("STEER_FRONT_JSON") {
        std::fs::write(&out, serde_json::json!(doc).to_string()).unwrap_or_else(|e| panic!("{e}"));
    }
    assert!(over <= 1.05 * LOAD, "a pass over the limit: {over}");
}

/// A pass that starts in the air beside a straight stock edge, under a high
/// target (half the diameter) at a free turn of 0.5 mm, reaches the target
/// before its heading has turned a full circle: no turn toward the stock
/// that reads under the target makes it circle in the air (AE5, V5).
#[test]
fn a_pass_off_a_straight_edge_meets_a_high_target_before_a_full_circle() {
    let target = 0.5;
    let turn = 0.5;
    let stock = rect(-20.0, -60.0, 120.0, 0.0);
    let legal = rect(-40.0, -80.0, 140.0, 40.0);
    let hard = Fence::new(&legal).unwrap_or_else(|e| panic!("{e}"));
    let fence = legal.offset_round(-INSET, 2.5e-4).map_err(|e| e.to_string()).and_then(|l| Fence::new(&l)).unwrap_or_else(|e| panic!("{e}"));
    let mut grid = Grid::new(&stock, cell_for(0.02, 2.0 * R)).unwrap_or_else(|e| panic!("{e}"));
    let cutter = Cutter::new(R, grid.h);
    let law = Law { target, limit: 1.05 * target, ..law(turn) };
    let mut st = Steer { grid: &mut grid, cutter: &cutter, fence: &fence, hard: &hard, law, barrier: None };
    let start = Start { pose: Pose { p: Point2::new(0.0, R + 0.5), u: Point2::new(1.0, 0.0) }, straight: 0.0 };
    let pass = st.pass(&start);
    let first = pass.loads.iter().position(|&l| l >= 0.9 * target);
    let upto = first.unwrap_or(pass.loads.len());
    let heading = |i: usize| (pass.pts[i + 1].y - pass.pts[i].y).atan2(pass.pts[i + 1].x - pass.pts[i].x);
    let mut turned = 0.0f64;
    for i in 1..upto.min(pass.pts.len().saturating_sub(1)) {
        let mut d = heading(i) - heading(i - 1);
        while d > std::f64::consts::PI {
            d -= std::f64::consts::TAU;
        }
        while d < -std::f64::consts::PI {
            d += std::f64::consts::TAU;
        }
        turned += d.abs();
    }
    let worst = pass.loads.iter().copied().fold(0.0, f64::max);
    println!("first at 0.9 of the target: {first:?} of {}, turned {:.1} deg before it, worst {worst:.4}, end {:?}", pass.loads.len(), turned.to_degrees(), pass.end);
    assert!(first.is_some(), "the pass never reads 0.9 of the target (worst {worst:.4}, end {:?})", pass.end);
    assert!(turned.to_degrees() < 360.0, "turned {:.1} deg before the target", turned.to_degrees());
    assert!(worst <= 1.05 * target, "over the limit: {worst}");
}
