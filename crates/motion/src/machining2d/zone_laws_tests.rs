//! The verifier's laws V1-V3 on the posted zone plans (2D Adaptive plan 3.7, 3.9). Ours.

use super::adaptive::{air_zones_fixtures::{Fixture, sheet_fixtures}, air_zones_tests::{poly, rect}};
use super::adaptive_troch::AdaptiveTrochParams;
use super::{CornerRelief, PassStart, PocketParams, PocketStrategy, StartSide, adaptive_op_spiral, adaptive_op_trochoidal, zone_verify_region};
use crate::cl::{MoveKind, MoveRole, Toolpath};
use crate::entry::Entry3D;
use crate::geo2d::{Point2, Region};
use crate::verify::{Mode, ToolGeom, VerifyContext, Warning, verify};

const R: f64 = 5.0;
const TOP: f64 = 10.0;

fn params(load: f64) -> PocketParams {
    PocketParams {
        blend_radius: None,
        tool_diameter: 2.0 * R,
        stepover: 3.0,
        stock_to_leave: 0.0,
        clearance_z: 25.0,
        retract_z: None,
        top_z: TOP,
        bottom_z: 0.0,
        stepdown: 2.5,
        feed: 800.0,
        plunge_feed: 200.0,
        climb: true,
        strategy: PocketStrategy::Adaptive,
        entry: Entry3D::Helix,
        helix_radius: 2.0,
        optimal_load: load,
        blend_turns: false,
        links: crate::links::Links::PLANAR,
    }
}

/// The fixture's posted path under `start`, and the region the verdicts read.
fn posted(f: &Fixture, start: PassStart) -> Result<(Toolpath, Region, bool), String> {
    let side = StartSide { start, stock: (start == PassStart::Outside).then(|| f.stock.clone()), around_part: false };
    let air_stock = (start == PassStart::Auto).then_some(&f.stock);
    let p = params(f.load);
    let (path, air) = if f.troch() {
        adaptive_op_trochoidal(&f.area, &p, &AdaptiveTrochParams::default(), &side, air_stock)
    } else {
        adaptive_op_spiral(&f.area, &p, &[], &CornerRelief::default(), &side, air_stock)
    }
    .map_err(|e| e.to_string())?;
    let region = zone_verify_region(f.area.clone(), Some(&f.stock), air, R, 0.0).map_err(|e| e.to_string())?;
    Ok((path, region, air))
}

fn judged(path: &Toolpath, region: &Region, stock: &Region) -> Vec<Warning> {
    let tool = ToolGeom { radius: R, nose_radius: 0.0, flute_len: 30.0, shank_radius: R, shank_len: 40.0, holder_radius: 20.0, holder_len: 60.0 };
    let cx = VerifyContext {
        region,
        stock: Some(stock),
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: TOP,
        clearance_z: 25.0,
        gouge_tol: 0.01,
        z_tol: 1e-6,
        center_cutting: Some(false),
        ..Default::default()
    };
    verify(path, &cx)
}

/// The polygon parts in a square stock, the stock outline included.
fn parts() -> Vec<Fixture> {
    let stock = rect(-35.0, -35.0, 35.0, 35.0);
    let ngon = |r: f64, n: usize, a0: f64| -> Region {
        poly(&(0..n).map(|k| a0 + k as f64 * std::f64::consts::TAU / n as f64).map(|a| (r * a.cos(), r * a.sin())).collect::<Vec<_>>())
    };
    let l = poly(&[(-25.0, -25.0), (25.0, -25.0), (25.0, 0.0), (0.0, 0.0), (0.0, 25.0), (-25.0, 25.0)]);
    let mut v = Vec::new();
    for (id, part) in [("oct", ngon(24.0, 8, 0.3926990816987241)), ("hex", ngon(25.0, 6, 0.1)), ("pent", ngon(22.0, 5, 0.0)), ("ell", l), ("round", ngon(22.0, 72, 0.0))] {
        let Ok(area) = stock.difference(&part) else { panic!("area") };
        for load in [crate::load::DEFAULT_OPTIMAL_LOAD, 0.3] {
            v.push(Fixture { id: format!("{id}@{load:.2}"), name: id.into(), area: area.clone(), stock: stock.clone(), load });
        }
    }
    v
}

/// The stock left at the height of move `i`, under its disc of radius `r`.
fn under(path: &Toolpath, i: usize, stock: &Region, r: f64) -> Region {
    let m = &path.moves[i];
    let z = m.from.z.min(m.to.z);
    let cuts: Vec<Vec<Point2>> = path.moves[..i].iter().filter(|c| c.kind != MoveKind::Rapid).flat_map(|c| {
        let low = c.to.z.max(c.from.z) <= z + 1e-9;
        let mut v: Vec<Vec<Point2>> = if low { c.chords(0.001).into_iter().map(|(a, b)| vec![a, b]).collect() } else { Vec::new() };
        if c.to.z <= z + 1e-9 { v.push(vec![Point2::new(c.to.x, c.to.y)]); }
        v
    }).collect();
    let me: Vec<Vec<Point2>> = m.chords(0.001).into_iter().map(|(a, b)| vec![a, b]).collect();
    let Ok(sw) = Region::sweep(&me, r) else { panic!("sweep") };
    let Ok(own) = sw.intersect(stock) else { panic!("own") };
    if cuts.is_empty() { return own; }
    let Ok(cut) = Region::sweep(&cuts, R) else { panic!("cut") };
    own.difference(&cut).unwrap_or_else(|e| panic!("{e}"))
}

fn seg_dist(p: Point2, a: Point2, b: Point2) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((p.x - a.x) * dx + (p.y - a.y) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (p.x - a.x - t * dx).hypot(p.y - a.y - t * dy)
}

/// The width of the widest piece of `g` (mm, twice its largest erosion).
fn width(g: &Region) -> f64 {
    let (mut lo, mut hi) = (0.0, 10.0);
    for _ in 0..20 {
        let w = 0.5 * (lo + hi);
        if g.offset(-w).is_ok_and(|e| !e.is_empty()) { lo = w } else { hi = w }
    }
    2.0 * lo
}

fn trace(v: Vec<Fixture>) {
    let only = std::env::var("ONLY").unwrap_or_default();
    let verbose = std::env::var("VERB").is_ok();
    let jobs: Vec<(Fixture, PassStart)> = v.into_iter().filter(|f| only.is_empty() || only.split(',').any(|o| o == f.id)).flat_map(|f| [PassStart::Auto, PassStart::Outside].map(|s| (f.clone(), s))).collect();
    std::thread::scope(|sc| {
        for (f, start) in &jobs {
            sc.spawn(move || {
                let (path, region, air) = match posted(f, *start) {
                    Ok(x) => x,
                    Err(e) => { println!("{} {start:?}: REFUSED {e}", f.id); return; }
                };
                let w = judged(&path, &region, &f.stock);
                let mut out = format!("{} {start:?}: air={air} moves={} blocks:", f.id, path.moves.len());
                let mut n: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
                for x in w.iter() { *n.entry(format!("{x:?}").split([' ', '{']).next().unwrap_or("").to_owned() + if x.blocks_post() { "!" } else { "" }).or_default() += 1; }
                out += &format!(" {n:?} in_air={}", (0..path.moves.len()).filter(|&i| path.role_of(i) == Some(MoveRole::Descent { in_air: true })).count());
                let ask = super::LevelAsk { params: params(f.load), limit_deg: f.troch().then_some(crate::machining2d::DEFAULT_MAX_ENGAGEMENT), keep_out: false };
                let t0 = std::time::Instant::now();
                for w in super::adaptive_readings(&path, &region, Some(&f.stock), Some(&ask)) { out += &format!("\n   reads: {w}"); }
                out += &format!(" read in {:.2} s", t0.elapsed().as_secs_f64());
                // Descents: (declared in air, truly clear of the stock).
                let mut ds: std::collections::BTreeMap<(bool, bool), usize> = std::collections::BTreeMap::new();
                for (i, m) in path.moves.iter().enumerate() {
                    if let Some(MoveRole::Descent { in_air }) = path.role_of(i) {
                        let pts: Vec<Vec<Point2>> = m.chords(0.001).into_iter().map(|(a, b)| vec![a, b]).collect();
                        let clear = Region::sweep(&pts, R).and_then(|s| s.intersect(&f.stock)).is_ok_and(|g| g.area() < 1e-6);
                        *ds.entry((in_air, clear)).or_default() += 1;
                    }
                }
                out += &format!(" descents(declared,clear)={ds:?}");
                let mut agg = (0usize, 0.0f64, 0.0f64, 0.0f64);
                for x in &w {
                    let (Warning::FeedLinkInStock { at, mm } | Warning::AirDescentHitsStock { at, mm }) = *x else { continue };
                    let g = under(&path, at, &f.stock, R);
                    let m = &path.moves[at];
                    let (a, b) = (Point2::new(m.from.x, m.from.y), Point2::new(m.to.x, m.to.y));
                    let near = g.loops().iter().flat_map(|l| l.points()).map(|&p| seg_dist(p, a, b)).fold(f64::INFINITY, f64::min);
                    let w = width(&g);
                    agg = (agg.0 + 1, agg.1.max(g.area()), agg.2.max(w), agg.3.max(R - near));
                    if verbose { out += &format!("\n   #{at} {:?} {:?}->{:?} mm {mm:.3}: area {:.5} width {w:.4} rim depth {:.4} bounds {:?}", path.role_of(at), m.from, m.to, g.area(), R - near, g.bounds()); }
                }
                out += &format!("\n   worst: n {} area {:.5} width {:.4} rim {:.4}", agg.0, agg.1, agg.2, agg.3);
                if !air { for n in path.notes.iter().take(3) { out += &format!("\n   note: {n}"); } }
                println!("{out}");
            });
        }
    });
}

#[test]
#[ignore = "trace"]
fn trace_parts() { trace(parts()); }

#[test]
#[ignore = "trace"]
fn trace_sheet() { trace(sheet_fixtures().into_iter().filter(|f| !["R", "Rt"].contains(&f.id.as_str())).collect()); }

/// The acceptance parts ACC-2 to ACC-5 as the zone plan sees them.
fn acc() -> Vec<Fixture> {
    let hept = poly(&[(30.0, 0.0), (18.0, 26.0), (-10.0, 30.0), (-30.0, 12.0), (-28.0, -16.0), (-6.0, -30.0), (20.0, -24.0)]);
    let l = poly(&[(-30.0, -30.0), (30.0, -30.0), (30.0, -5.0), (-5.0, -5.0), (-5.0, 30.0), (-30.0, 30.0)]);
    let arc = |c: (f64, f64), r: f64, a0: f64, a1: f64, n: usize| (0..=n).map(move |k| (a0 + (a1 - a0) * k as f64 / n as f64).to_radians()).map(move |a| (c.0 + r * a.cos(), c.1 + r * a.sin()));
    let mut shelf = vec![(-20.0, -35.0), (45.0, -35.0), (45.0, 12.0)];
    let mut wall: Vec<(f64, f64)> = arc((-8.0, 0.0), 12.0, 180.0, 90.0, 24).chain(arc((20.0, 12.0), 8.0, 180.0, 360.0, 48)).collect();
    wall.reverse();
    shelf.extend(wall);
    let load = crate::load::DEFAULT_OPTIMAL_LOAD;
    let round = |id: &str, part: &Region, h: f64| {
        let stock = rect(-h, -h, h, h);
        let Ok(area) = stock.difference(part) else { panic!("area") };
        Fixture { id: id.into(), name: id.into(), area, stock, load }
    };
    vec![round("ACC-2", &hept, 44.0), round("ACC-3b/2", &hept, 32.0), round("ACC-3b/3", &hept, 33.0), round("ACC-4", &l, 44.0),
        Fixture { id: "ACC-5".into(), name: "shelf".into(), area: poly(&shelf), stock: rect(-45.0, -35.0, 45.0, 35.0), load }]
}

/// How deep the rim of each link move of the first level stands in stock
/// the cuts before it left, exactly: `(index, phase, mm)`.
fn films(path: &Toolpath, stock: &Region) -> Vec<(usize, &'static str, f64)> {
    let z0 = TOP - 2.5;
    let mut out = Vec::new();
    for (i, m) in path.moves.iter().enumerate() {
        if m.from.z.min(m.to.z) < z0 - 1e-6 { break; }
        if m.kind == MoveKind::Rapid || !matches!(path.role_of(i), Some(MoveRole::FloorLink | MoveRole::AwayLink | MoveRole::Lead)) { continue; }
        let z = m.from.z.min(m.to.z);
        if z > TOP { continue; }
        let me: Vec<Vec<Point2>> = m.chords(0.0005).into_iter().map(|(a, b)| vec![a, b]).collect();
        let far = 2.0 * R + 0.5;
        let cuts: Vec<Vec<Point2>> = path.moves[..i].iter().filter(|c| c.kind != MoveKind::Rapid && c.from.z.max(c.to.z) <= z + 1e-9).flat_map(|c| c.chords(0.0005)).map(|(a, b)| vec![a, b])
            .filter(|c| me.iter().any(|s| seg_dist(c[0], s[0], s[1]).min(seg_dist(c[1], s[0], s[1])).min(seg_dist(s[0], c[0], c[1])).min(seg_dist(s[1], c[0], c[1])) <= far)).collect();
        let Ok(g) = Region::sweep(&me, R).and_then(|s| s.intersect(stock)) else { panic!("own") };
        let g = if cuts.is_empty() { g } else { match Region::sweep(&cuts, R).and_then(|c| g.difference(&c)) { Ok(g) => g, Err(e) => panic!("{e}") } };
        let mm = g.loops().iter().flat_map(|l| l.points()).map(|&p| me.iter().map(|s| seg_dist(p, s[0], s[1])).fold(f64::INFINITY, f64::min)).map(|d| R - d).fold(0.0, f64::max);
        let phase = match (m.from.z - z0 > 1e-6, m.to.z - z0 > 1e-6) { (false, false) => "floor", (false, true) => "climb", (true, false) => "ramp", _ if m.to.z < m.from.z - 1e-6 => "ramp", _ if m.to.z > m.from.z + 1e-6 => "climb", _ => "cross" };
        out.push((i, phase, mm));
    }
    out
}

/// The film thickness under the links, binned, before and after a change.
#[test]
#[ignore = "trace"]
fn trace_films() {
    let only = std::env::var("ONLY").unwrap_or_default();
    let bins = [0.0025, 0.005, 0.01, 0.0125, 0.02, 0.03, 0.05, 0.1, f64::INFINITY];
    std::thread::scope(|sc| {
        for f in acc().into_iter().chain(parts()).chain(sheet_fixtures()).filter(|f| if only.is_empty() { !["Et", "Pt", "Q5t"].contains(&f.id.as_str()) } else { only.split(',').any(|o| o == f.id) }) {
            sc.spawn(move || {
                let t0 = std::time::Instant::now();
                let (path, region, air) = match posted(&f, PassStart::Auto) { Ok(x) => x, Err(e) => { println!("FILM {}: REFUSED {e}", f.id); return; } };
                let t1 = t0.elapsed().as_secs_f64();
                if !air { println!("FILM {}: closed plan", f.id); return; }
                let w = judged(&path, &region, &f.stock);
                let v1: Vec<usize> = w.iter().filter_map(|w| if let Warning::FeedLinkInStock { at, .. } = w { Some(*at) } else { None }).collect();
                let fs = films(&path, &f.stock);
                let mut out = format!("FILM {}: plan {t1:.1} s, moves {}, V1 {} ({} on level 1), blocks {}, link moves {}; bins <= {bins:?}", f.id, path.moves.len(), v1.len(), fs.iter().filter(|x| v1.contains(&x.0)).count(), w.iter().filter(|w| w.blocks_post()).count(), fs.len());
                for ph in ["climb", "cross", "ramp", "floor"] {
                    let mut n = [0usize; 9];
                    let mut worst = (0.0, 0);
                    for x in fs.iter().filter(|x| x.1 == ph) { n[bins.iter().position(|b| x.2 <= *b).unwrap_or(8)] += 1; if x.2 > worst.0 { worst = (x.2, x.0); } }
                    out += &format!("\n   {ph}: {n:?} worst {:.4} at #{}", worst.0, worst.1);
                }
                for x in fs.iter().filter(|x| v1.contains(&x.0)).take(6) { let m = path.moves[x.0]; out += &format!("\n   V1 #{} {} {:.4} ({:.3},{:.3},{:.3})->({:.3},{:.3},{:.3})", x.0, x.1, x.2, m.from.x, m.from.y, m.from.z, m.to.x, m.to.y, m.to.z); }
                for n in path.notes.iter().filter(|n| n.contains("no floor link") || n.contains("reads at most")) { out += &format!("\n   note: {n}"); }
                println!("{out}");
            });
        }
    });
}
