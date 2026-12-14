//! Law (a) on the steered plans: the cut walks never cross each other or
//! themselves (`guard::crossing_pairs`, the verifier's crossing reading),
//! on ACC-2, S, T and Q at no radius and at 2 mm. Ours.

use super::super::guard::{crosses, crossing_pairs};
use super::plan::{Caps, Plan, plan};
use super::plan_tests::{ask, shapes};
use crate::geo2d::Point2;
use crate::load::DEFAULT_OPTIMAL_LOAD as LOAD;

/// Every crossing as (walk a, seg a, walk b, seg b, point), brute force on
/// 2 mm buckets (a test reading, apart from the guard's scan).
fn crossings(walks: &[Vec<Point2>]) -> Vec<(usize, usize, usize, usize, Point2)> {
    use std::collections::HashMap;
    let mut buckets: HashMap<(i64, i64), Vec<(usize, usize)>> = HashMap::new();
    for (w, pts) in walks.iter().enumerate() {
        for (i, s) in pts.windows(2).enumerate() {
            let (lx, hx) = (s[0].x.min(s[1].x), s[0].x.max(s[1].x));
            let (ly, hy) = (s[0].y.min(s[1].y), s[0].y.max(s[1].y));
            for ix in (lx / 2.0).floor() as i64..=(hx / 2.0).floor() as i64 {
                for iy in (ly / 2.0).floor() as i64..=(hy / 2.0).floor() as i64 {
                    buckets.entry((ix, iy)).or_default().push((w, i));
                }
            }
        }
    }
    let mut out = Vec::new();
    for b in buckets.values() {
        for (u, &(wa, ia)) in b.iter().enumerate() {
            for &(wb, ib) in &b[u + 1..] {
                if wa == wb && ia.abs_diff(ib) <= 1 {
                    continue;
                }
                let (a0, a1) = (walks[wa][ia], walks[wa][ia + 1]);
                let (b0, b1) = (walks[wb][ib], walks[wb][ib + 1]);
                if crosses(a0, a1, b0, b1) {
                    out.push((wa, ia, wb, ib, a1));
                }
            }
        }
    }
    out.sort_by(|x, y| (x.0, x.1, x.2, x.3).cmp(&(y.0, y.1, y.2, y.3)));
    out.dedup_by(|x, y| (x.0, x.1, x.2, x.3) == (y.0, y.1, y.2, y.3));
    out
}

fn kind(p: &Plan, w: usize) -> String {
    let wk = &p.walks[w];
    if wk.loops > 0 {
        format!("loop{}", wk.loops)
    } else if wk.against {
        "lap".into()
    } else {
        "pass".into()
    }
}

/// The crossing pairs of a plan, less a loop walk's own pairs (its way-backs
/// against its cutting halves: split out and lifted elsewhere).
pub(super) fn bad_pairs(p: &Plan) -> Vec<(usize, usize)> {
    let walks: Vec<Vec<Point2>> = p.walks.iter().map(|w| w.pts.clone()).collect();
    crossing_pairs(&walks).into_iter().filter(|&(a, b)| !(a == b && p.walks[a].loops > 0)).collect()
}

/// The diagnostic: each crossing pair with where it sits on each walk.
#[test]
#[ignore]
fn list_crossings() {
    let only = std::env::var("CROSS_ONLY").ok();
    for rho in [None, Some(2.0)] {
        for (id, _, area, stock) in shapes() {
            if only.as_ref().is_some_and(|o| !o.split(',').any(|s| s == id)) {
                continue;
            }
            let t = std::time::Instant::now();
            let p = match plan(&area, &stock, &ask(rho), LOAD, true, Caps::default()) {
                Ok(p) => p,
                Err(e) => {
                    println!("{id} {rho:?}: refused {e}");
                    continue;
                }
            };
            let walks: Vec<Vec<Point2>> = p.walks.iter().map(|w| w.pts.clone()).collect();
            let all = crossings(&walks);
            println!("== {id} r{:?}: {} walks, {} crossings, {:.1} s, pairs {:?}", rho, p.walks.len(), all.len(), t.elapsed().as_secs_f64(), crossing_pairs(&walks));
            let mut last = (usize::MAX, usize::MAX);
            let mut n = 0;
            for &(wa, ia, wb, ib, q) in &all {
                if (wa, wb) != last {
                    last = (wa, wb);
                    n = 0;
                }
                n += 1;
                if n <= 4 {
                    println!(
                        "  {wa}({}) seg {ia}/{} x {wb}({}) seg {ib}/{} at ({:.3}, {:.3})",
                        kind(&p, wa), walks[wa].len() - 1, kind(&p, wb), walks[wb].len() - 1, q.x, q.y
                    );
                }
            }
        }
    }
}
