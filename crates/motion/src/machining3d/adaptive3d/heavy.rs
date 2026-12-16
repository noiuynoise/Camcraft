//! Phase 2 with the real Steered 2D Adaptive planner (heavy lane: ignored,
//! run in release): the stair law on the wedge through the dexel stock
//! simulation, the overhang law on the mushroom, no fine passes on a block,
//! no planner stop on the wedge, and the picture data for
//! `tools/adaptive3d-plots/render_phase2.py`. Provenance: our own tests.
//!
//! `cargo test -p camcraft-motion --release --lib adaptive3d::heavy -- --ignored --test-threads=4`
//! (`ADAPTIVE3D_PLOT_JSON=/tmp/a3d/phase2.json` for the picture data).

use serde_json::{json, Value};

use super::fixtures::{block, mushroom, pyramid, rect, stock_for, wedge};
use super::plots::{loops, mesh};
use super::region::keep_out;
use super::run::{adaptive3d_with, Adaptive3DOut};
use super::run_tests::params;
use crate::cl::{MoveKind, Toolpath};
use crate::geo2d::{Point2, Region};
use crate::geometry::Triangle;
use crate::machining2d::{adaptive_op_steered, GenError, PassStart, PocketParams, StartSide, SteerStop, SteeredOut};
use crate::stock_sim::{Backend, SimOp, Stock};

const CELL: f64 = 0.25;
const FINE: f64 = 2.5;
const COARSE: f64 = 10.0;

/// One planned pass as the planner returned it.
struct Planned {
    z: f64,
    area: Region,
    stock: Region,
    path: Toolpath,
}

fn steered(area: &Region, p: &PocketParams, s: &Region) -> Result<SteeredOut, GenError> {
    let side = StartSide { start: PassStart::Outside, stock: Some(s.clone()), around_part: false };
    adaptive_op_steered(area, p, &side, s, true)
}

/// The real run, with each planned pass kept. `island`: a coarse level at
/// that Z is forced to leave that region uncut (the stop-short case).
fn run(part: &[Triangle], top: f64, fine: f64, island: Option<(f64, Region)>) -> (Result<Adaptive3DOut, GenError>, Vec<Planned>) {
    let stock = stock_for(part);
    let mut kept = Vec::new();
    let mut plan = |area: &Region, p: &PocketParams, s: &Region| -> Result<SteeredOut, GenError> {
        let a = match &island {
            Some((z, isl)) if (p.bottom_z - z).abs() < 1e-9 => area.difference(&isl.offset(3.5)?)?,
            _ => area.clone(),
        };
        let out = steered(&a, p, s)?;
        kept.push(Planned { z: p.bottom_z, area: a, stock: s.clone(), path: out.path.0.clone() });
        Ok(out)
    };
    let out = adaptive3d_with(&[part], &stock, &stock, &params(top, COARSE, fine), &mut plan);
    (out, kept)
}

fn ok<T, E: std::fmt::Display>(r: Result<T, E>) -> T {
    match r {
        Ok(v) => v,
        Err(e) => panic!("{e}"),
    }
}

/// The highest point of the part over (x, y), or `floor` where none is.
fn part_top(part: &[Triangle], q: Point2, floor: f64) -> f64 {
    let mut top = floor;
    for t in part {
        let (a, b, c) = (t.a, t.b, t.c);
        let d = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
        if d.abs() < 1e-12 {
            continue;
        }
        let l1 = ((b.y - c.y) * (q.x - c.x) + (c.x - b.x) * (q.y - c.y)) / d;
        let l2 = ((c.y - a.y) * (q.x - c.x) + (a.x - c.x) * (q.y - c.y)) / d;
        let l3 = 1.0 - l1 - l2;
        if l1 >= -1e-9 && l2 >= -1e-9 && l3 >= -1e-9 {
            top = top.max(l1 * a.z + l2 * b.z + l3 * c.z);
        }
    }
    top
}

/// The simulated stock on its cell grid, read through the `Stock` seam.
struct Sim {
    stock: Stock,
    x0: f64,
    y0: f64,
    cell: f64,
    nx: usize,
    ny: usize,
}

impl Sim {
    fn center(&self, ix: usize, iy: usize) -> Point2 {
        Point2::new(self.x0 + (ix as f64 + 0.5) * self.cell, self.y0 + (iy as f64 + 0.5) * self.cell)
    }
    fn top_at(&self, k: usize) -> f64 {
        let q = self.center(k % self.nx, k / self.nx);
        self.stock.top(q.x, q.y)
    }
}

/// The stock left after `paths`, simulated over the stock outline.
fn simulate<'a>(stock: &Region, top: f64, paths: impl Iterator<Item = &'a Toolpath>) -> Sim {
    let Some((lo, hi)) = stock.bounds() else { panic!("no stock") };
    let mut s = ok(Stock::block(Backend::Column, lo.x, lo.y, hi.x, hi.y, top, CELL));
    for p in paths {
        let op = SimOp { moves: &p.moves, radius: super::run_tests::R, ball: false, cone: None, corner: None };
        ok(s.simulate(&[op]));
    }
    let nx = ((hi.x - lo.x) / CELL).round() as usize;
    let ny = ((hi.y - lo.y) / CELL).round() as usize;
    Sim { stock: s, x0: lo.x, y0: lo.y, cell: CELL, nx, ny }
}

/// (stock left above the part, part top) per column, row by row.
fn left_over(d: &Sim, part: &[Triangle]) -> Vec<Vec<(f64, f64)>> {
    (0..d.ny)
        .map(|iy| {
            (0..d.nx)
                .map(|ix| {
                    let q = d.center(ix, iy);
                    let t = part_top(part, q, 0.0);
                    (d.top_at(iy * d.nx + ix) - t, t)
                })
                .collect()
        })
        .collect()
}

fn worst_in(d: &Sim, part: &[Triangle], x: (f64, f64), y: (f64, f64)) -> (f64, f64) {
    let (mut over, mut under) = (f64::MIN, f64::MAX);
    for (iy, row) in left_over(d, part).iter().enumerate() {
        for (ix, &(l, _)) in row.iter().enumerate() {
            let q = d.center(ix, iy);
            under = under.min(l);
            if q.x > x.0 && q.x < x.1 && q.y > y.0 && q.y < y.1 {
                over = over.max(l);
            }
        }
    }
    (over, under)
}

#[test]
#[ignore = "heavy: the real steered planner, run in release"]
fn wedge_stair_law() {
    let part = wedge();
    let stock = stock_for(&part);
    let (out, kept) = run(&part, 20.0, FINE, None);
    let out = ok(out);
    let full = simulate(&stock, 20.0, kept.iter().map(|k| &k.path));
    // Over the slope, away from the side walls' corner rest.
    let slope = ((40.0 + 1.0), (60.0 - 1.0));
    let (over, under) = worst_in(&full, &part, slope, (1.0, 39.0));
    assert!(under > -0.05, "a column is cut below the part by {under} mm");
    assert!(over <= FINE + 2.0 * CELL, "the stair on the slope is {over} mm, over one fine step");
    let (coarse_only, _) = run(&part, 20.0, 0.0, None);
    let _ = ok(coarse_only);
    let coarse: Vec<&Toolpath> = kept.iter().filter(|k| out.passes.iter().any(|p| !p.fine && p.z == k.z)).map(|k| &k.path).collect();
    let rough = simulate(&stock, 20.0, coarse.into_iter());
    let (over_c, _) = worst_in(&rough, &part, slope, (1.0, 39.0));
    assert!(over_c > FINE + 1.0 && over_c <= COARSE + 2.0 * CELL, "coarse only leaves {over_c} mm: the fines close the gap");
}

/// Known gap (docs/decisions/adaptive3d-motion-core.md): on the wedge the
/// fine passes at Z 15, 17.5 and 5 still stop as Unreached (0.5 % to 2.6 %
/// of their reach, slivers the retry's band test refuses). The stair stays
/// inside its bound ([`wedge_stair_law`]); this strict pin waits for
/// thin-band work in the 2D planner.
#[test]
#[ignore = "known 3D adaptive gap: thin fine bands stop short in the steered planner, see docs/decisions/adaptive3d-motion-core.md"]
fn wedge_passes_do_not_stop_short() {
    let (out, _) = run(&wedge(), 20.0, FINE, None);
    let out = ok(out);
    // A vertical lead posted straight is not a stop short.
    let short: Vec<_> = out
        .passes
        .iter()
        .filter(|p| p.stops.iter().any(|s| !matches!(s, SteerStop::LeadStraight { .. })))
        .map(|p| (p.z, p.stops.clone()))
        .collect();
    assert!(short.is_empty(), "passes that stopped short: {short:?}");
}

#[test]
#[ignore = "heavy: the real steered planner, run in release"]
fn mushroom_never_cuts_under_the_cap() {
    let part = mushroom();
    let (out, _) = run(&part, 22.0, FINE, None);
    let out = ok(out);
    let cap = rect((10.0, 50.0), (10.0, 50.0));
    let shadow = ok(cap.offset(-0.01));
    for m in out.path.moves.iter().filter(|m| m.kind != MoveKind::Rapid && m.to.z < 14.0) {
        for (a, b) in m.chords(0.002) {
            for q in [a, b] {
                // The cutter's edge, not only its centre, stays out of the shadow.
                let near = ok(Region::sweep(&[vec![q]], super::run_tests::R - 0.01));
                assert!(ok(near.intersect(&shadow)).area() < 1e-6, "a cut under the cap at {q:?}, z {}", m.to.z);
            }
        }
    }
}

#[test]
#[ignore = "heavy: the real steered planner, run in release"]
fn block_posts_no_fine_passes() {
    let (out, _) = run(&block(), 20.0, FINE, None);
    let out = ok(out);
    assert!(out.passes.iter().all(|p| !p.fine));
    assert!(out.skipped > 0);
}

fn moves_json(p: &Toolpath) -> Value {
    Value::Array(
        p.moves
            .iter()
            .map(|m| {
                let pts: Vec<Value> = if m.kind == MoveKind::Rapid {
                    vec![json!([m.from.x, m.from.y, m.from.z]), json!([m.to.x, m.to.y, m.to.z])]
                } else {
                    m.segments3(0.01).iter().flat_map(|(a, b)| [json!([a.x, a.y, a.z]), json!([b.x, b.y, b.z])]).collect()
                };
                json!({"k": match m.kind { MoveKind::Rapid => "r", MoveKind::Feed => "f", MoveKind::Plunge => "p" }, "pts": pts})
            })
            .collect(),
    )
}

fn grid_json(d: &Sim, part: &[Triangle]) -> Value {
    let rows = left_over(d, part);
    json!({
        "x0": d.x0, "y0": d.y0, "cell": d.cell, "nx": d.nx, "ny": d.ny,
        "left": rows.iter().map(|r| r.iter().map(|c| (c.0 * 1000.0).round() / 1000.0).collect::<Vec<_>>()).collect::<Vec<_>>(),
        "top": (0..d.ny).map(|iy| (0..d.nx).map(|ix| (d.top_at(iy * d.nx + ix) * 1000.0).round() / 1000.0).collect::<Vec<_>>()).collect::<Vec<_>>(),
    })
}

fn case(name: &str, part: &[Triangle], top: f64, island: Option<(f64, Region)>) -> Value {
    let stock = stock_for(part);
    let started = std::time::Instant::now();
    let (out, kept) = run(part, top, FINE, island.clone());
    let secs = started.elapsed().as_secs_f64();
    let out = match out {
        Ok(o) => o,
        Err(e) => return json!({"name": name, "error": e.to_string(), "mesh": mesh(part), "stock": loops(&stock), "top": top}),
    };
    let passes: Vec<Value> = out
        .passes
        .iter()
        .zip(&kept)
        .map(|(p, k)| {
            let keep = keep_out(&[part], p.z, 0.0).unwrap_or_else(|_| Region::empty());
            json!({
                "z": p.z, "slab_top": p.slab_top, "fine": p.fine,
                "stops": p.stops.iter().map(|s| format!("{s:?}")).collect::<Vec<_>>(),
                "keep": loops(&keep), "area": loops(&k.area), "stock": loops(&k.stock), "moves": moves_json(&k.path),
            })
        })
        .collect();
    let coarse: Vec<&Toolpath> = kept.iter().zip(&out.passes).filter(|(_, p)| !p.fine).map(|(k, _)| &k.path).collect();
    let rough = simulate(&stock, top, coarse.into_iter());
    let full = simulate(&stock, top, kept.iter().map(|k| &k.path));
    json!({
        "name": name, "top": top, "coarse": COARSE, "fine": FINE, "r": super::run_tests::R, "seconds": secs,
        "stock": loops(&stock), "mesh": mesh(part), "passes": passes, "skipped": out.skipped,
        "notes": out.path.notes, "carried": out.carried.iter().map(|c| json!({"left_at_z": c.left_at_z, "x": c.at.x, "y": c.at.y, "hit_z": c.hit_z})).collect::<Vec<_>>(),
        "island": island.map(|(z, r)| json!({"z": z, "loops": loops(&r)})),
        "path": moves_json(&out.path), "rough": grid_json(&rough, part), "full": grid_json(&full, part),
    })
}

/// A picture case: name, part, Top Z, and the forced island (Z, region).
type Case = (&'static str, Vec<Triangle>, f64, Option<(f64, Region)>);

#[test]
#[ignore = "heavy: picture data with the real planner; set ADAPTIVE3D_PLOT_JSON"]
fn dump_phase2() {
    let Ok(out) = std::env::var("ADAPTIVE3D_PLOT_JSON") else { return };
    let only = std::env::var("ADAPTIVE3D_ONLY").unwrap_or_default();
    let all: Vec<Case> = vec![
        ("wedge", wedge(), 20.0, None),
        ("pyramid", pyramid(), 28.0, None),
        ("mushroom", mushroom(), 22.0, None),
        ("wedge_stop_short", wedge(), 20.0, Some((10.0, rect((54.0, 64.0), (14.0, 24.0))))),
    ];
    let cases: Vec<Value> = all
        .into_iter()
        .filter(|(n, ..)| only.is_empty() || only.split(',').any(|o| o == *n))
        .map(|(n, part, top, isl)| case(n, &part, top, isl))
        .collect();
    if let Err(e) = std::fs::write(&out, json!({ "cases": cases }).to_string()) {
        panic!("{out}: {e}");
    }
}

/// A coarse level on a part whose stock is only a thin margin past it
/// (a field report: a block with a tall slanted face, Top Z at the model
/// top, a 3 mm margin of stock round it). Prints what each level did.
#[test]
#[ignore = "heavy: the real steered planner on a thin stock margin"]
fn thin_margin_slanted_block_posts() {
    use super::fixtures::{stacked, Ring};
    for margin in [3.0, 1.0] {
        let part = stacked(&[
            Ring::new(0.0, (0.0, 90.0), (0.0, 60.0)),
            Ring::new(10.0, (0.0, 90.0), (0.0, 60.0)),
            Ring::new(38.1, (30.0, 90.0), (0.0, 60.0)),
        ]);
        let stock = rect((-margin, 90.0 + margin), (-margin, 60.0 + margin));
        let boundary = ok(stock.offset(2.0 * super::run_tests::R));
        let mut plan = |area: &Region, p: &PocketParams, s: &Region| steered(area, p, s);
        let out = adaptive3d_with(&[&part], &boundary, &stock, &params(38.1, 6.35, 1.5875), &mut plan);
        match out {
            Ok(o) => {
                println!("margin {margin}: ok, {} moves", o.path.moves.len());
                for n in o.path.notes.iter().filter(|n| n.starts_with("3D adaptive")) {
                    println!("  {n}");
                }
            }
            Err(e) => panic!("margin {margin}: {e}"),
        }
    }
}
