//! Law (a) on the steered plans: the cut walks never cross each other or
//! themselves (`guard::crossing_pairs`, the verifier's crossing reading),
//! on ACC-2, S, T and Q at no radius and at 2 mm. Ours.

use super::super::guard::{crosses, crossing_pairs};
use super::plan::{Caps, Plan, cut_spans, plan};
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
    out.sort_by_key(|x| (x.0, x.1, x.2, x.3));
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

/// The cuts of a plan as (walk, cut, points): a plain walk is one cut, a
/// loop walk one for each loop (its way back is a lifted link, no cut).
fn cuts(p: &Plan) -> Vec<(usize, usize, Vec<Point2>)> {
    p.walks.iter().enumerate().flat_map(|(w, wk)| cut_spans(&wk.pts, &wk.spans).into_iter().enumerate().map(move |(k, c)| (w, k, c))).collect()
}

/// The crossing pairs of a plan's cuts, as ((walk, cut), (walk, cut)).
fn pairs(p: &Plan) -> Vec<((usize, usize), (usize, usize))> {
    let cs = cuts(p);
    let pts: Vec<Vec<Point2>> = cs.iter().map(|c| c.2.clone()).collect();
    crossing_pairs(&pts).into_iter().map(|(a, b)| ((cs[a].0, cs[a].1), (cs[b].0, cs[b].1))).collect()
}

/// The pin: the walks of every steered plan of ACC-2, S, T and Q, at no
/// minimum radius and at 2 mm, never cross each other or themselves. Read
/// on the cuts: a loop's way back is posted as a lifted link.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn steered_walks_never_cross() {
    let cases: Vec<_> = [None, Some(2.0)].into_iter().flat_map(|rho| shapes().into_iter().map(move |(id, _, area, stock)| (id, rho, area, stock))).collect();
    let results: Vec<String> = std::thread::scope(|sc| {
        let hs: Vec<_> = cases
            .iter()
            .map(|(id, rho, area, stock)| {
                sc.spawn(move || match plan(area, stock, &ask(*rho), LOAD, true, Caps::default()) {
                    Err(e) => format!("{id} {rho:?}: refused: {e}"),
                    Ok(p) => {
                        let bad = pairs(&p);
                        println!("{id} {rho:?}: {} walks, {} loops", p.walks.len(), p.walks.iter().map(|w| w.loops).sum::<usize>());
                        if bad.is_empty() { String::new() } else { format!("{id} {rho:?}: walks cross: {bad:?}") }
                    }
                })
            })
            .collect();
        hs.into_iter().map(|h| h.join().unwrap_or_else(|_| "a plan panicked".into())).collect()
    });
    let bad: Vec<&String> = results.iter().filter(|s| !s.is_empty()).collect();
    assert!(bad.is_empty(), "{bad:?}");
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
            let cs = cuts(&p);
            let walks: Vec<Vec<Point2>> = cs.iter().map(|c| c.2.clone()).collect();
            let all = crossings(&walks);
            if std::env::var_os("CROSS_NOTES").is_some() {
                println!("{:#?}", p.notes);
            }
            println!("== {id} r{:?}: {} walks, {} loops, {} crossings, {:.1} s, pairs (walk, cut) {:?}", rho, p.walks.len(), p.walks.iter().map(|w| w.loops).sum::<usize>(), all.len(), t.elapsed().as_secs_f64(), pairs(&p));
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
                        "  {:?}({}) seg {ia}/{} x {:?}({}) seg {ib}/{} at ({:.3}, {:.3})",
                        (cs[wa].0, cs[wa].1), kind(&p, cs[wa].0), walks[wa].len() - 1, (cs[wb].0, cs[wb].1), kind(&p, cs[wb].0), walks[wb].len() - 1, q.x, q.y
                    );
                }
            }
        }
    }
}
