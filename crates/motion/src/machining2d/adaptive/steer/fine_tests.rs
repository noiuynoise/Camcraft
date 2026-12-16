//! The steered plans replayed on a fine grid (0.0025 mm): no place reads
//! over the load limit, also where the planner's own grid (0.02 mm) cannot
//! see a sliver thinner than its cell; and the gate-3 re-read, on the
//! planner's own reach and cell, tells the planner's worst. Ours.

use super::gate3_tests::{region_of, steer_reading};
use super::grid::Grid;
use super::stock::Stock;
use super::overlap::Cutter;
use super::plan::{Caps, Plan, plan};
use super::plan_tests::{ask, geo, shapes};
use crate::geo2d::Point2;
use crate::load::DEFAULT_OPTIMAL_LOAD as LOAD;

const R: f64 = 5.0;
/// The fine replay's cell (mm), 8 times finer than the planner's.
const FINE: f64 = 0.0025;
/// Cells the fine grid may hold: ACC-2's reach needs about 1.3 G.
const FINE_CELLS: f64 = 2.0e9;

/// The worst overlap (and where) of `walks` replayed on `g` with `c`, read
/// every 0.1 mm along each segment, cutting as it goes.
fn replay(g: &mut Grid, c: &Cutter, walks: &[Vec<Point2>]) -> (f64, Point2) {
    let (mut worst, mut at) = (0.0f64, Point2::new(0.0, 0.0));
    for w in walks {
        for s in w.windows(2) {
            let (a, b) = (s[0], s[1]);
            let l = (b.x - a.x).hypot(b.y - a.y);
            if l <= 1e-12 {
                continue;
            }
            let u = Point2::new((b.x - a.x) / l, (b.y - a.y) / l);
            let n = (l / 0.1).ceil().max(1.0) as usize;
            let mut prev = a;
            for k in 1..=n {
                let t = l * k as f64 / n as f64;
                let q = Point2::new(a.x + t * u.x, a.y + t * u.y);
                let o = c.overlap(g, q, u);
                if o > worst {
                    (worst, at) = (o, q);
                }
                g.cut(prev, q, R);
                prev = q;
            }
        }
    }
    (worst, at)
}

/// One plan's fine replay: (worst, where).
fn fine(p: &Plan) -> (f64, Point2) {
    let Ok(mut g) = Grid::new_upto(&p.reach, FINE, FINE_CELLS) else { panic!("fine grid") };
    assert!((g.h - FINE).abs() < 1e-12, "the fine grid grew to {}", g.h);
    // The audit's measure: the centre reading, its rim 0.75 cell out.
    let c = Cutter::centre(R, g.h);
    let walks: Vec<Vec<Point2>> = p.walks.iter().map(|w| w.pts.clone()).collect();
    replay(&mut g, &c, &walks)
}

fn planned(id: &str, rho: Option<f64>) -> (Plan, f64) {
    let Some((_, _, area, stock)) = shapes().into_iter().find(|s| s.0 == id) else { panic!("no {id}") };
    let t0 = std::time::Instant::now();
    match plan(&area, &stock, &ask(rho), LOAD, true, Caps::default()) {
        Ok(p) => (p, t0.elapsed().as_secs_f64()),
        Err(e) => panic!("{id}: refused: {e}"),
    }
}

/// Q at no minimum radius: walk 13 of the loops met a sliver about 0.18 mm
/// across and thinner than the planner's cell at the stock end (x 60); the
/// planner read 0.144 there and the fine replay 0.1557 (gate-3 audit). The
/// fine replay must read under the limit everywhere.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn q_replayed_fine_holds_the_limit() {
    let (p, secs) = planned("Q", None);
    let (worst, at) = fine(&p);
    println!("Q r0: planner worst {:.4}, fine worst {worst:.4} at ({:.3}, {:.3}), rest {:.3} %, {} passes, {secs:.1} s", p.worst(), at.x, at.y, p.rest_pct, p.walks.len());
    assert!(worst <= p.limit, "fine replay {worst} at ({:.3}, {:.3}) over the limit {}", at.x, at.y, p.limit);
}

/// Every steered plan (ACC-2, S, T, Q; no minimum radius and 2 mm): the
/// fine replay reads under the limit, and the gate-3 re-read on the
/// planner's reach and cell tells the planner's worst to 0.001.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn every_steered_plan_replayed_fine_and_reread_holds() {
    let jobs: Vec<(&str, Option<f64>)> = ["ACC-2", "S", "T", "Q"].iter().flat_map(|&id| [(id, None), (id, Some(2.0))]).collect();
    let rows: Vec<(String, bool)> = std::thread::scope(|s| {
        let hs: Vec<_> = jobs
            .iter()
            .map(|&(id, rho)| {
                s.spawn(move || {
                    let (p, secs) = planned(id, rho);
                    let walks: Vec<Vec<Point2>> = p.walks.iter().map(|w| w.pts.clone()).collect();
                    // As the gate-3 re-read does it: the reach through the
                    // dump's JSON and back.
                    let Some(reach) = region_of(&geo(&p.reach)) else { panic!("{id}: reach round trip") };
                    let reread = steer_reading(&reach, &reach, R, &walks, LOAD).ok().and_then(|v| v["worst_overlap"].as_f64()).unwrap_or(f64::NAN);
                    let (worst, at) = fine(&p);
                    let ok = worst <= p.limit && (reread - p.worst()).abs() <= 1e-3;
                    let row = format!(
                        "{id} r{}: planner worst {:.4}, re-read {reread:.4}, fine {worst:.4} at ({:.3}, {:.3}), rest {:.3} %, {} passes, {secs:.1} s{}",
                        rho.unwrap_or(0.0), p.worst(), at.x, at.y, p.rest_pct, p.walks.len(), if ok { "" } else { "  <-- FAILS" }
                    );
                    (row, ok)
                })
            })
            .collect();
        hs.into_iter().map(|h| h.join().unwrap_or_else(|_| ("a plan panicked".into(), false))).collect()
    });
    for (r, _) in &rows {
        println!("{r}");
    }
    assert!(rows.iter().all(|r| r.1), "{:#?}", rows.iter().filter(|r| !r.1).map(|r| &r.0).collect::<Vec<_>>());
}
