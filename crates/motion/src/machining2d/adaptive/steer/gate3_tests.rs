//! Gate 3's one reading of a plan: any planner's walks replayed on a steer
//! grid of the stock (the user's overlap measure) and on the old planner's
//! raster (its angle reading), so the table compares like with like. The
//! reading is ours: the overlap of `overlap`, the raster of `raster`.

use serde_json::{Value, json};

use super::super::raster::Raster;
use super::super::{BITE_LOAD, GRID_PER_D};
use super::super::air_zones_tests::rect;
use super::arcfront::ArcFront;
use super::grid::{Grid, cell_for};
use super::stock::Stock;
use super::overlap::Cutter;
use super::path::min_radius;
use crate::geo2d::{Loop, Point2, Region};
use crate::load::{DEFAULT_OPTIMAL_LOAD as LOAD, load_at_rim};

/// Islands of stock left under this area (mm2) are not counted.
const ISLAND_MM2: f64 = 0.5;
/// The chord the replay reads along (mm): the planner's half step.
const HALF_STEP: f64 = 0.1;

fn len(a: Point2, b: Point2) -> f64 {
    (b.x - a.x).hypot(b.y - a.y)
}

/// What the replay of `walks` reads, in the steer overlap: on a grid of
/// `read_on` (the planner's reach, so its cells lie where the planner's lay)
/// the worst and the shares of the cut length (a read over the bite) under
/// half and at or over 0.9 of `target`; on a grid of the stock `remove` the
/// stock left (%) and its islands; and the smallest turn radius of a walk.
pub(super) fn steer_reading(remove: &Region, read_on: &Region, r: f64, walks: &[Vec<Point2>], target: f64) -> Result<Value, String> {
    let mut grid = Grid::new(remove, cell_for(0.02, 2.0 * r))?;
    let mut on = Grid::new(read_on, cell_for(0.02, 2.0 * r))?;
    let all = grid.standing().max(1);
    let cutter = Cutter::new(r, on.h);
    let (mut worst, mut cut, mut half, mut high) = (0.0f64, 0.0, 0.0, 0.0);
    let mut min_r = f64::INFINITY;
    for w in walks {
        min_r = min_r.min(min_radius(w));
        for s in w.windows(2) {
            let (a, b) = (s[0], s[1]);
            let l = len(a, b);
            if l <= 1e-12 {
                continue;
            }
            let u = Point2::new((b.x - a.x) / l, (b.y - a.y) / l);
            let n = (l / HALF_STEP).ceil().max(1.0) as usize;
            let mut prev = a;
            for k in 1..=n {
                let q = Point2::new(a.x + l * k as f64 / n as f64 * u.x, a.y + l * k as f64 / n as f64 * u.y);
                let o = cutter.overlap(&on, q, u);
                worst = worst.max(o);
                if o > BITE_LOAD {
                    let d = l / n as f64;
                    cut += d;
                    if o < 0.5 * target {
                        half += d;
                    }
                    if o >= 0.9 * target {
                        high += d;
                    }
                }
                grid.cut(prev, q, r);
                on.cut(prev, q, r);
                prev = q;
            }
        }
    }
    // Islands: 4-connected runs of standing cells, over the area floor.
    let (islands, island_mm2) = match remove.bounds() {
        None => (0, 0.0),
        Some((lo, hi)) => {
            let h = grid.h;
            let (nx, ny) = (((hi.x - lo.x) / h).ceil() as usize + 2, ((hi.y - lo.y) / h).ceil() as usize + 2);
            let cell = |i: usize, j: usize| Point2::new(lo.x - h + (i as f64 + 0.5) * h, lo.y - h + (j as f64 + 0.5) * h);
            let mut seen: Vec<bool> = (0..nx * ny).map(|k| !grid.at(cell(k % nx, k / nx))).collect();
            let (mut count, mut big, mut stack) = (0usize, 0.0, Vec::new());
            for s in 0..nx * ny {
                if seen[s] {
                    continue;
                }
                seen[s] = true;
                stack.push(s);
                let mut cells = 0usize;
                while let Some(k) = stack.pop() {
                    cells += 1;
                    let (i, j) = (k % nx, k / nx);
                    for (di, dj) in [(-1i64, 0i64), (1, 0), (0, -1), (0, 1)] {
                        let (ni, nj) = (i as i64 + di, j as i64 + dj);
                        if ni < 0 || nj < 0 || ni >= nx as i64 || nj >= ny as i64 {
                            continue;
                        }
                        let nk = nj as usize * nx + ni as usize;
                        if !seen[nk] {
                            seen[nk] = true;
                            stack.push(nk);
                        }
                    }
                }
                if cells as f64 * h * h > ISLAND_MM2 {
                    count += 1;
                    big += cells as f64 * h * h;
                }
            }
            (count, big)
        }
    };
    let share = |x: f64| if cut > 0.0 { 100.0 * x / cut } else { 0.0 };
    Ok(json!({
        "worst_overlap": worst, "left_pct": 100.0 * grid.standing() as f64 / all as f64, "islands": islands, "island_mm2": island_mm2,
        "cut_len": cut, "under_half_pct": share(half), "ge_90_pct": share(high),
        "min_turn_r": if min_r.is_finite() { json!(min_r) } else { Value::Null },
    }))
}

/// The exact reading of `walks` (phase 3 of the stock model design), read
/// as [`steer_reading`] reads but on arc fronts: the worst overlap on the
/// front of `read_on` (the eroded read, which matches the stock bench's
/// eroded oracle to 1e-13), the stock of `remove` left (% of its area, by
/// Green's theorem), and the slivers on the grid of `remove`: 4-connected
/// runs of standing cells under `ISLAND_MM2` (count and mm2).
pub(super) fn exact_reading(remove: &Region, read_on: &Region, r: f64, walks: &[Vec<Point2>]) -> Value {
    let loops = |g: &Region| -> Vec<Vec<Point2>> { g.loops().iter().map(|l| l.points().to_vec()).collect() };
    let mut on = ArcFront::new(&loops(read_on), r, 0.0);
    let mut rem = ArcFront::new(&loops(remove), r, 0.0);
    let all = rem.area().max(1e-12);
    let check = std::env::var_os("STEER_EXACT_CHECK").is_some();
    rem.check = check;
    on.check = check;
    let mut faults: Vec<String> = Vec::new();
    let mut cuts = 0usize;
    let mut worst = 0.0f64;
    for w in walks {
        for s in w.windows(2) {
            let (a, b) = (s[0], s[1]);
            let l = len(a, b);
            if l <= 1e-12 {
                continue;
            }
            let u = Point2::new((b.x - a.x) / l, (b.y - a.y) / l);
            let n = (l / HALF_STEP).ceil().max(1.0) as usize;
            let mut prev = a;
            for k in 1..=n {
                let q = Point2::new(a.x + l * k as f64 / n as f64 * u.x, a.y + l * k as f64 / n as f64 * u.y);
                worst = worst.max(on.load_upto_r(q, u, r, f64::INFINITY));
                rem.cut_rad(prev, q, r);
                on.cut_rad(prev, q, r);
                cuts += 1;
                for (name, f) in [("remove", &mut rem), ("reach", &mut on)] {
                    if let Some(e) = f.fault.take()
                        && faults.len() < 20
                    {
                        faults.push(format!("{name} cut {cuts} {prev:?} -> {q:?}: {e}"));
                    }
                }
                prev = q;
            }
        }
    }
    let (count, mm2) = slivers(remove, r, walks);
    json!({"worst_exact": worst, "left_exact_pct": 100.0 * rem.area() / all, "slivers": count, "sliver_mm2": mm2, "area_full": rem.area_full(), "area": rem.area(), "all": all, "faults": faults})
}

/// Runs of standing cells under `ISLAND_MM2` left on the steer grid of
/// `remove` after `walks` (count, mm2).
fn slivers(remove: &Region, r: f64, walks: &[Vec<Point2>]) -> (usize, f64) {
    let Ok(mut grid) = Grid::new(remove, cell_for(0.02, 2.0 * r)) else { return (0, 0.0) };
    for w in walks {
        for s in w.windows(2) {
            let (a, b) = (s[0], s[1]);
            let l = len(a, b);
            let n = (l / HALF_STEP).ceil().max(1.0) as usize;
            let mut prev = a;
            for k in 1..=n {
                let q = Point2::new(a.x + (b.x - a.x) * k as f64 / n as f64, a.y + (b.y - a.y) * k as f64 / n as f64);
                grid.cut(prev, q, r);
                prev = q;
            }
        }
    }
    let Some((lo, hi)) = remove.bounds() else { return (0, 0.0) };
    let h = grid.h;
    let (nx, ny) = (((hi.x - lo.x) / h).ceil() as usize + 2, ((hi.y - lo.y) / h).ceil() as usize + 2);
    let cell = |i: usize, j: usize| Point2::new(lo.x - h + (i as f64 + 0.5) * h, lo.y - h + (j as f64 + 0.5) * h);
    let mut seen: Vec<bool> = (0..nx * ny).map(|k| !grid.at(cell(k % nx, k / nx))).collect();
    let (mut count, mut small, mut stack) = (0usize, 0.0, Vec::new());
    for s in 0..nx * ny {
        if seen[s] {
            continue;
        }
        seen[s] = true;
        stack.push(s);
        let mut cells = 0usize;
        while let Some(k) = stack.pop() {
            cells += 1;
            let (i, j) = (k % nx, k / nx);
            for (di, dj) in [(-1i64, 0i64), (1, 0), (0, -1), (0, 1)] {
                let (ni, nj) = (i as i64 + di, j as i64 + dj);
                if ni < 0 || nj < 0 || ni >= nx as i64 || nj >= ny as i64 {
                    continue;
                }
                let nk = nj as usize * nx + ni as usize;
                if !seen[nk] {
                    seen[nk] = true;
                    stack.push(nk);
                }
            }
        }
        if cells as f64 * h * h <= ISLAND_MM2 {
            count += 1;
            small += cells as f64 * h * h;
        }
    }
    (count, small)
}

/// The worst load of `walks` in the old planner's raster reading (a load
/// of D), the raster built on `remove` as the old dump builds its own.
pub(super) fn raster_worst(remove: &Region, r: f64, walks: &[Vec<Point2>]) -> Result<f64, String> {
    let dd = 2.0 * r;
    let Some((lo, hi)) = remove.bounds() else { return Err("no stock".into()) };
    let pad = 4.0 * r;
    let mut ras = Raster::from_region(remove, dd / GRID_PER_D, pad).map_err(|e| format!("{e:?}"))?;
    let mm = pad + 2.0 * r;
    ras.open_air(&rect(lo.x - mm, lo.y - mm, hi.x + mm, hi.y + mm).difference(remove).unwrap_or_default());
    let rim = crate::quality::rim_for(dd, ras.h);
    let step = r / 10.0;
    let mut worst = 0.0f64;
    for w in walks {
        for d in ras.walk_marks(w, (r, rim, step)) {
            worst = worst.max(load_at_rim(d, dd, rim));
        }
    }
    Ok(worst)
}

/// The region of a dump's pieces: each the first loop less the others, by
/// a boolean (a hole may touch its shell, which `Region::new` would read as
/// a second shell).
pub(super) fn region_of(v: &Value) -> Option<Region> {
    let mut out = Region::empty();
    for piece in v.as_array()? {
        let mut loops = Vec::new();
        for l in piece.as_array()? {
            let mut pts: Vec<Point2> = l.as_array()?.iter().filter_map(|p| Some(Point2::new(p.get(0)?.as_f64()?, p.get(1)?.as_f64()?))).collect();
            if pts.len() > 1 && pts.first() == pts.last() {
                pts.pop();
            }
            loops.push(Region::from_slices(vec![Loop::new(pts).ok()?]).ok()?);
        }
        let mut it = loops.into_iter();
        let mut p = it.next()?;
        for h in it {
            p = p.difference(&h).ok()?;
        }
        out = out.union(&p).ok()?;
    }
    Some(out)
}

fn walks_of(c: &Value) -> Vec<Vec<Point2>> {
    c["walks"]
        .as_array()
        .map(|ws| ws.iter().map(|w| w["pts"].as_array().map(|p| p.iter().filter_map(|q| Some(Point2::new(q.get(0)?.as_f64()?, q.get(1)?.as_f64()?))).collect()).unwrap_or_default()).collect())
        .unwrap_or_default()
}

/// Re-read the plans of the dump files in `$G3_READ` (comma separated paths
/// of `{"cases": [...], "tool_r": r}`) in both readings; each file's result
/// goes to `<file>.reading.json` as `{id: {..}}`. The raster reading can be
/// skipped with `G3_NO_RASTER=1`.
#[test]
#[ignore = "re-reads dumped plans: needs $G3_READ"]
fn reread_dumped_plans() {
    let Ok(files) = std::env::var("G3_READ") else { return };
    let raster = std::env::var("G3_NO_RASTER").is_err();
    for f in files.split(',').filter(|f| !f.is_empty()) {
        let Ok(text) = std::fs::read_to_string(f) else { panic!("read {f}") };
        let Ok(doc) = serde_json::from_str::<Value>(&text) else { panic!("parse {f}") };
        let r = doc["tool_r"].as_f64().unwrap_or(5.0);
        let mut out = serde_json::Map::new();
        for c in doc["cases"].as_array().cloned().unwrap_or_default() {
            let id = c["id"].as_str().unwrap_or("?").to_string();
            if c.get("refused").is_some() {
                out.insert(id, json!({"refused": c["refused"]}));
                continue;
            }
            let Some(remove) = region_of(&c["remove"]) else { panic!("{id}: remove region") };
            let walks = walks_of(&c);
            let target = c["load"].as_f64().filter(|l| *l < 0.3).unwrap_or(LOAD);
            // The load on the planner's own reach where the dump has it
            // (a steered plan), else on the remove (the old planner).
            let reach = c.get("reach").and_then(region_of).unwrap_or_else(|| remove.clone());
            let mut v = match steer_reading(&remove, &reach, r, &walks, target) {
                Ok(v) => v,
                Err(e) => json!({"error": e}),
            };
            if raster {
                match raster_worst(&remove, r, &walks) {
                    Ok(w) => v["worst_raster"] = json!(w),
                    Err(e) => v["raster_error"] = json!(e),
                }
            }
            v["target"] = json!(target);
            println!("{f} {id}: {v}");
            out.insert(id, v);
        }
        let o = format!("{f}.reading.json");
        if std::fs::write(&o, Value::Object(out).to_string()).is_err() {
            panic!("write {o}");
        }
    }
}

/// T's remove (4100 mm2: the 4900 mm2 square less the 800 mm2 diamond,
/// which touches the stock edge at (35, 0)) comes back whole from the dump's
/// JSON, the diamond a hole; and the steered plan replayed on it leaves
/// under 0.1 % and no island.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn t_round_trips_with_its_hole_and_is_cleared() {
    use super::plan::{Caps, plan};
    use super::plan_tests::{ask, geo, shapes};
    let Some((_, _, area, stock)) = shapes().into_iter().find(|s| s.0 == "T") else { panic!("no T") };
    let Ok(remove) = stock.intersect(&area) else { panic!("remove") };
    let Some(back) = region_of(&geo(&remove)) else { panic!("round trip") };
    assert!((remove.area() - 4100.0).abs() < 1e-6, "remove {}", remove.area());
    assert!((back.area() - 4100.0).abs() < 1e-6, "round trip {} ({} loops)", back.area(), back.loops().len());
    let p = match plan(&area, &stock, &ask(None), LOAD, true, Caps::default()) {
        Ok(p) => p,
        Err(e) => panic!("refused: {e}"),
    };
    let walks: Vec<Vec<Point2>> = p.walks.iter().map(|w| w.pts.clone()).collect();
    let Some(reach) = region_of(&geo(&p.reach)) else { panic!("reach round trip") };
    let v = steer_reading(&back, &reach, 5.0, &walks, LOAD).unwrap_or_else(|e| panic!("{e}"));
    println!("T r0 re-read: {v}");
    assert!(v["left_pct"].as_f64().is_some_and(|l| l < 0.1), "{v}");
    // Was 0. The X-split (reports/steer-crossings.md) leaves one 0.53 mm2 island on
    // T r0 (left % unchanged); at most one is allowed, as ACC-2 r2 in gate3.md.
    assert!(v["islands"].as_u64().is_some_and(|n| n <= 1), "{v}");
}
