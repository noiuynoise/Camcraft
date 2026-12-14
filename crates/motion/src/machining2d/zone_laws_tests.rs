//! The verifier's link law V1 on the posted zone plans (2D Adaptive plan
//! 3.7): no link runs through stock that stands, read exactly, and the plans
//! are still made. Ours.

use super::adaptive::{air_zones_fixtures::{Fixture, sheet_fixtures}, air_zones_tests::{poly, rect}};
use super::adaptive_troch::AdaptiveTrochParams;
use crate::adaptive_tune::WhenBlocked;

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
        links: crate::links::Links { tune: crate::links::AdaptiveTune { blocked: if std::env::var("AROUND").is_ok() { WhenBlocked::Around } else { WhenBlocked::Lift }, ..crate::links::AdaptiveTune::NONE }, ..crate::links::Links::PLANAR },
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

fn seg_dist(p: Point2, a: Point2, b: Point2) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((p.x - a.x) * dx + (p.y - a.y) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (p.x - a.x - t * dx).hypot(p.y - a.y - t * dy)
}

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
    let n = path.moves.iter().position(|m| m.from.z.min(m.to.z) < z0 - 1e-6).unwrap_or(path.moves.len());
    let segs: Vec<(usize, f64, Point2, Point2)> = path.moves[..n].iter().enumerate().filter(|(_, c)| c.kind != MoveKind::Rapid).flat_map(|(k, c)| c.chords(0.0005).into_iter().map(move |(a, b)| (k, c.from.z.max(c.to.z), a, b))).collect();
    let links: Vec<usize> = (0..n).filter(|&i| {
        let m = &path.moves[i];
        m.kind != MoveKind::Rapid && m.from.z.min(m.to.z) <= TOP && matches!(path.role_of(i), Some(MoveRole::FloorLink | MoveRole::AwayLink | MoveRole::Lead))
    }).collect();
    let one = |i: usize| {
        let m = &path.moves[i];
        let z = m.from.z.min(m.to.z);
        let me: Vec<Vec<Point2>> = m.chords(0.0005).into_iter().map(|(a, b)| vec![a, b]).collect();
        let near = |a: Point2, b: Point2| me.iter().any(|s| seg_dist(a, s[0], s[1]).min(seg_dist(b, s[0], s[1])).min(seg_dist(s[0], a, b)).min(seg_dist(s[1], a, b)) <= 2.0 * R + 0.5);
        let cuts: Vec<Vec<Point2>> = segs.iter().take_while(|c| c.0 < i).filter(|c| c.1 <= z + 1e-9 && near(c.2, c.3)).map(|c| vec![c.2, c.3]).collect();
        let Ok(g) = Region::sweep(&me, R).and_then(|s| s.intersect(stock)) else { panic!("own") };
        let g = if cuts.is_empty() { g } else { match Region::sweep(&cuts, R).and_then(|c| g.difference(&c)) { Ok(g) => g, Err(e) => panic!("{e}") } };
        let mm = g.loops().iter().flat_map(|l| l.points()).map(|&p| me.iter().map(|s| seg_dist(p, s[0], s[1])).fold(f64::INFINITY, f64::min)).map(|d| R - d).fold(0.0, f64::max);
        let phase = match (m.from.z - z0 > 1e-6, m.to.z - z0 > 1e-6) { (false, false) => "floor", (false, true) => "climb", (true, false) => "ramp", _ if m.to.z < m.from.z - 1e-6 => "ramp", _ if m.to.z > m.from.z + 1e-6 => "climb", _ => "cross" };
        (i, phase, mm)
    };
    let next = std::sync::atomic::AtomicUsize::new(0);
    let mut out: Vec<(usize, &'static str, f64)> = std::thread::scope(|sc| {
        let runs: Vec<_> = (0..8).map(|_| sc.spawn(|| {
            std::iter::from_fn(|| links.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)).map(|&i| one(i))).collect::<Vec<_>>()
        })).collect();
        runs.into_iter().flat_map(|r| r.join().unwrap_or_else(|_| panic!("a film reading"))).collect()
    });
    out.sort_by_key(|x| x.0);
    out
}

/// The plan is made from the air and the verifier finds each link of it clear.
fn links_run_clear(id: &str) {
    let Some(f) = acc().into_iter().chain(parts()).chain(sheet_fixtures()).find(|f| f.id == id) else { panic!("no {id}") };
    let (path, region, air) = posted(&f, PassStart::Auto).unwrap_or_else(|e| panic!("{id}: {e}"));
    assert!(air, "{id}: no plan from the air: {:?}", path.notes);
    let bad: Vec<Warning> = judged(&path, &region, &f.stock).into_iter().filter(|w| matches!(w, Warning::FeedLinkInStock { .. } | Warning::AirDescentHitsStock { .. })).collect();
    assert!(bad.is_empty(), "{id}: {bad:?}");
    let links = (0..path.moves.len()).filter(|&i| path.role_of(i) == Some(MoveRole::FloorLink)).count();
    assert!(links > 20, "{id}: {links} link moves");
}

/// The notch open on two edges: its returns run along the last pass, where
/// 0.138 mm of stock stood under them, between two rows of the grid's cells.
#[test]
fn the_links_of_a_corner_notch_run_clear() { links_run_clear("C"); }

/// Round a hexagon the crossings ran through up to 0.141 mm.
#[test]
fn the_links_round_a_hexagon_run_clear() { links_run_clear("hex@0.30"); }

/// Round an L: the new pass runs 5 um off the last one, so a film of
/// that stands under each landing; the plan is made all the same.
#[test]
fn the_links_round_an_l_run_clear() { links_run_clear("ACC-4"); }

/// Trochoidal.
#[test]
fn the_links_of_a_trochoidal_plan_run_clear() { links_run_clear("Rt"); }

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
                let start = if std::env::var("OUTSIDE").is_ok() { PassStart::Outside } else { PassStart::Auto };
                let (path, region, air) = match posted(&f, start) { Ok(x) => x, Err(e) => { println!("FILM {}: REFUSED {e}", f.id); return; } };
                let t1 = t0.elapsed().as_secs_f64();
                if !air {
                    let w = judged(&path, &region, &f.stock);
                    let v1 = w.iter().filter(|w| matches!(w, Warning::FeedLinkInStock { .. })).count();
                    println!("FILM {}: closed plan {t1:.1} s, V1 {v1}, blocks {}, moves {} {:?}", f.id, w.iter().filter(|w| w.blocks_post()).count(), path.moves.len(), path.notes);
                    return;
                }
                let w = judged(&path, &region, &f.stock);
                let v1: Vec<usize> = w.iter().filter_map(|w| if let Warning::FeedLinkInStock { at, .. } = w { Some(*at) } else { None }).collect();
                println!("PLAN {}: {t1:.1} s, V1 {}", f.id, v1.len());
                if std::env::var("PLANONLY").is_ok() { return; }
                let fs = films(&path, &f.stock);
                let mut out = format!("FILM {}: plan {t1:.1} s, moves {}, V1 {} ({} on level 1), blocks {}, link moves {}; bins <= {bins:?}", f.id, path.moves.len(), v1.len(), fs.iter().filter(|x| v1.contains(&x.0)).count(), w.iter().filter(|w| w.blocks_post()).count(), fs.len());
                for ph in ["climb", "cross", "ramp", "floor"] {
                    let mut n = [0usize; 9];
                    let mut worst = (0.0, 0);
                    for x in fs.iter().filter(|x| x.1 == ph) { n[bins.iter().position(|b| x.2 <= *b).unwrap_or(8)] += 1; if x.2 > worst.0 { worst = (x.2, x.0); } }
                    out += &format!("\n   {ph}: {n:?} worst {:.4} at #{}", worst.0, worst.1);
                }
                for x in fs.iter().filter(|x| v1.contains(&x.0)).take(6) { let m = path.moves[x.0]; out += &format!("\n   V1 #{} {} {:.4} ({:.3},{:.3},{:.3})->({:.3},{:.3},{:.3})", x.0, x.1, x.2, m.from.x, m.from.y, m.from.z, m.to.x, m.to.y, m.to.z); }
                for n in path.notes.iter().filter(|n| n.contains("no link reaches") || n.contains("reads at most") || n.contains("over the retract plane")) { out += &format!("\n   note: {n}"); }
                println!("{out}");
            });
        }
    });
}

/// The zone plan of `f` from the air, posted as Outside posts it, whatever
/// the plans before it in the operation's order would take.
fn zoned(f: &Fixture) -> Result<(Toolpath, Region), String> {
    zoned_as(f, &params(f.load))
}

/// [`zoned`] with the parameters `p`.
fn zoned_as(f: &Fixture, p: &PocketParams) -> Result<(Toolpath, Region), String> {
    let side = StartSide { start: PassStart::Outside, stock: Some(f.stock.clone()), around_part: false };
    let (planned, open) = super::pocket_air_seat::air_seeded(&f.area, p, &side, super::pocket_air_seat::AIR_SEEDED).map_err(|e| e.to_string())?.ok_or("no air side")??;
    let seam = crate::machining3d::LevelSeam::default();
    let path = super::pocket_over::pocket_over_planned(&f.area, &open, p, Vec::new(), false, &[], &[], &side, &seam, Some((planned, open.clone()))).map_err(|e| e.to_string())?;
    let region = zone_verify_region(f.area.clone(), Some(&f.stock), true, R, 0.0).map_err(|e| e.to_string())?;
    Ok((path, region))
}

/// The links of a posted path by kind (straight low, over the top, routed
/// low) with their lengths in space, and the path's time at the estimate's 6 m/min rapid.
fn links_of(path: &Toolpath) -> ([(usize, f64); 3], f64) {
    let len = |m: &crate::cl::Move| m.chords(1e-3).iter().map(|(a, b)| (b.x - a.x).hypot(b.y - a.y)).sum::<f64>().hypot(m.to.z - m.from.z);
    let secs = path.moves.iter().map(|m| 60.0 * len(m) / if m.kind == MoveKind::Rapid { 6000.0 } else { m.feed.unwrap_or(6000.0) }).sum();
    let cut: Vec<bool> = { let mut c = vec![false; path.moves.len()]; for s in path.roles.iter().filter(|s| matches!(s.role, crate::cl::MoveRole::Cut)) { for x in c.iter_mut().take(s.last + 1).skip(s.first) { *x = true; } } c };
    let mut out = [(0usize, 0.0f64); 3];
    let mut i = 0;
    while i < cut.len() {
        if cut[i] { i += 1; continue; }
        let a = i;
        while i < cut.len() && !cut[i] { i += 1; }
        let run = &path.moves[a..i];
        if a == 0 || i == cut.len() || (run[0].from.z - run[run.len() - 1].to.z).abs() > 1e-6 { continue; }
        let top = run.iter().map(|m| m.to.z).fold(f64::NEG_INFINITY, f64::max);
        let level = run.iter().filter(|m| (m.from.z - top).abs() < 1e-6 && (m.to.z - top).abs() < 1e-6).count();
        let k = if run.iter().any(|m| m.kind == MoveKind::Rapid) { 1 } else if level > 1 { 2 } else { 0 };
        out[k].0 += 1;
        out[k].1 += run.iter().map(len).sum::<f64>();
    }
    (out, secs)
}

/// Stock in the way of a link: by default it lifts to the clearance height,
/// not the retract plane under it, and no way round is searched for; asked to
/// go around, it is routed low, and what finds no way crosses at the retract
/// plane. Both are clean.
#[test]
fn a_blocked_link_lifts_to_the_clearance_height_or_goes_around() {
    let Some(f) = sheet_fixtures().into_iter().find(|f| f.id == "N") else { panic!("no N") };
    let retract = TOP + 2.0;
    let made = |blocked: WhenBlocked| {
        let mut p = PocketParams { retract_z: Some(retract), ..params(f.load) };
        p.links.tune = crate::links::AdaptiveTune { blocked, ..crate::links::AdaptiveTune::NONE };
        let (path, region) = zoned_as(&f, &p).unwrap_or_else(|e| panic!("{blocked:?}: {e}"));
        let bad: Vec<_> = judged(&path, &region, &f.stock).into_iter().filter(Warning::blocks_post).collect();
        assert!(bad.is_empty(), "{blocked:?}: {bad:?}");
        path
    };
    // The rapids across inside the level ladder, by their height.
    let across = |path: &Toolpath, z: f64| path.moves.iter().filter(|m| m.kind == MoveKind::Rapid && m.from.z == m.to.z && (m.from.z - z).abs() < 1e-6 && (m.to.x - m.from.x).hypot(m.to.y - m.from.y) > 1e-6).count();
    let over = made(WhenBlocked::Lift);
    let (kinds, _) = links_of(&over);
    assert!(kinds[1].0 > 0 && kinds[2].0 == 0, "{kinds:?}");
    assert_eq!(across(&over, retract), 0, "a blocked link crosses at the clearance height");
    let around = made(WhenBlocked::Around);
    let (kinds, _) = links_of(&around);
    assert!(kinds[2].0 > 0, "{kinds:?}");
}

/// The operation's stay-down distance bounds each link low over the floor; a
/// longer one lifts over.
#[test]
fn no_low_link_is_longer_than_the_stay_down_distance() {
    let Some(f) = sheet_fixtures().into_iter().find(|f| f.id == "A") else { panic!("no A") };
    let made = |stay_down: f64| {
        let mut p = params(f.load);
        p.links.tune = crate::links::AdaptiveTune { stay_down, ..crate::links::AdaptiveTune::NONE };
        let (path, _) = zoned_as(&f, &p).unwrap_or_else(|e| panic!("{stay_down}: {e}"));
        links_of(&path).0
    };
    let (free, short) = (made(0.0), made(8.0));
    assert!(free[0].0 > 0 && free[0].1 / free[0].0 as f64 > 8.0, "A has long low links: {free:?}");
    assert!(short[0].0 < free[0].0 && short[1].0 > free[1].0, "{free:?} then {short:?}");
    // The lift and the landing add under a millimetre to the length in XY.
    assert!(short[0].1 <= 9.0 * short[0].0 as f64, "{short:?}");
}

/// Per fixture: plan time, links by kind, time, what is left, the verdicts.
#[test]
#[ignore = "readings"]
fn link_table() {
    let only = std::env::var("ONLY").unwrap_or_default();
    for f in acc().into_iter().chain(parts()).chain(sheet_fixtures()).filter(|f| only.split(',').any(|o| o == f.id)) {
        let t0 = std::time::Instant::now();
        let (kind, made) = match zoned(&f) {
            Ok(x) => ("zones", Ok(x)),
            Err(why) => { println!("LINKS {}: no zone plan: {why}", f.id); ("operation", posted(&f, PassStart::Auto).map(|(p, r, _)| (p, r))) }
        };
        let t = t0.elapsed().as_secs_f64();
        match made {
            Err(e) => println!("LINKS {}: REFUSED {e}", f.id),
            Ok((path, region)) => {
                let w = judged(&path, &region, &f.stock);
                let v1 = w.iter().filter(|w| matches!(w, Warning::FeedLinkInStock { .. })).count();
                let (k, secs) = links_of(&path);
                let mut z: Vec<i64> = path.moves.iter().filter(|m| m.kind == MoveKind::Feed && m.from.z == m.to.z).map(|m| (m.to.z * 1e4).round() as i64).collect();
                z.sort_unstable();
                z.dedup();
                println!("LINKS {}|{kind}|plan {t:.1}|low {} {:.0}|over {} {:.0}|routed {} {:.0}|secs {secs:.0}|V1 {v1}|blocks {}|moves {}|planes {}", f.id, k[0].0, k[0].1, k[1].0, k[1].1, k[2].0, k[2].1, w.iter().filter(|w| w.blocks_post()).count(), path.moves.len(), z.len());
                for x in w.iter().filter(|w| w.blocks_post()).take(3) { println!("   BLOCK {x:?}"); }
                for n in &path.notes { println!("   note {}: {n}", f.id); }
            }
        }
    }
}
