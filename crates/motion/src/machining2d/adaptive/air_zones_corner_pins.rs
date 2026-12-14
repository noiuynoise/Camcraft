//! Pins on the light passes into the inside corners of the zone plan
//! (decision DH): what stays in a corner per angle, with the measured value
//! beside its bound, the load of each pass on the exact stock, the minimum
//! cutting radius, and the bound on the passes. Ours.

use super::super::air_zones;
use super::super::air_zones::AirZones;
use super::super::air_zones_fixtures::{Fixture, sheet_fixtures, walk_kinds};
use super::super::air_zones_tests::{ask_at, poly, rect};
use super::super::zones::Ask;
use super::bands::link_in_stock;
use super::super::zones::MAX_CORNER_PASSES;
use super::{fixture, flaw_of};
use crate::geo2d::{Point2, Region};
use crate::machining2d::pocket_hsm::components;

fn geo<T, E: std::fmt::Display>(r: Result<T, E>) -> T {
    r.unwrap_or_else(|e| panic!("{e}"))
}

/// The rim (mm) past the cutter the exact reading stands on.
const EDGE: f64 = 0.01;

/// The load (ae/D) of each corner walk of `z` on the exact stock (regions,
/// no cells): the worst over its points 0.05 mm apart, by the planner's
/// contact law with the rim a hair outside the cutter; and where.
fn exact(z: &AirZones, r: f64) -> Vec<(f64, Point2)> {
    let kinds = walk_kinds(z);
    let mut out = Vec::new();
    for (k, w) in z.walks.iter().enumerate().filter(|(k, _)| kinds[*k] == "corner") {
        let near = geo(Region::sweep(std::slice::from_ref(w), r + 0.5));
        let mut stock = geo(geo(z.map.reach.intersect(&near)).difference(&geo(Region::sweep(&z.walks[..k], r))));
        let wall = geo(z.map.keep.intersect(&near));
        let mut worst = (0.0f64, w[0]);
        for s in w.windows(2) {
            let l = (s[1].x - s[0].x).hypot(s[1].y - s[0].y);
            let n = (l / 0.05).ceil().max(1.0) as usize;
            let at = |i: usize| Point2::new(s[0].x + (s[1].x - s[0].x) * i as f64 / n as f64, s[0].y + (s[1].y - s[0].y) * i as f64 / n as f64);
            let dir = (s[1].y - s[0].y).atan2(s[1].x - s[0].x);
            for i in 0..n {
                let p = at(i);
                let (mut best, mut cur, mut hit) = (0usize, 0usize, false);
                for j in 0..360 {
                    let a = dir - std::f64::consts::FRAC_PI_2 + (f64::from(j) + 0.5) * std::f64::consts::PI / 360.0;
                    let q = Point2::new(p.x + (r + EDGE) * a.cos(), p.y + (r + EDGE) * a.sin());
                    let in_stock = stock.contains(q);
                    if in_stock || wall.contains(q) {
                        cur += 1;
                        hit |= in_stock;
                        best = if hit { best.max(cur) } else { best };
                    } else {
                        (cur, hit) = (0, false);
                    }
                }
                let load = crate::load::load_at_rim(best as f64 * 0.5, 2.0 * r, r + EDGE);
                if best > 0 && load > worst.0 {
                    worst = (load, p);
                }
                stock = geo(stock.difference(&geo(Region::sweep(&[vec![p, at(i + 1)]], r))));
            }
        }
        out.push(worst);
    }
    out
}

fn minus(a: &Region, b: &Region) -> Region {
    geo(a.difference(b))
}

/// A block with a notch of `deg` degrees in its +X side, its tip at the
/// origin, under a skin of stock `skin` thick all round.
fn notch(deg: f64, skin: f64) -> Fixture {
    let h = (0.5 * deg).to_radians();
    let tip = poly(&[(0.0, 0.0), (60.0 * h.cos(), -60.0 * h.sin()), (60.0 * h.cos(), 60.0 * h.sin())]);
    part(&format!("notch {deg}"), &minus(&rect(-15.0, -35.0, 20.0, 35.0), &tip), skin)
}

/// [`notch`], smaller, the skin on the notch's own faces only: little to
/// cut beside the corner.
fn faces(deg: f64) -> Fixture {
    let h = (0.5 * deg).to_radians();
    let tip = poly(&[(0.0, 0.0), (60.0 * h.cos(), -60.0 * h.sin()), (60.0 * h.cos(), 60.0 * h.sin())]);
    let block = rect(-10.0, -20.0, 18.0, 20.0);
    let keep = minus(&block, &tip);
    let stock = geo(geo(keep.offset(2.0)).intersect(&block));
    Fixture { stock, ..part(&format!("faces {deg}"), &keep, 0.0) }
}

/// `keep` under a skin of stock, the area all the rest.
fn part(id: &str, keep: &Region, skin: f64) -> Fixture {
    Fixture { id: id.into(), name: id.into(), area: minus(&rect(-70.0, -70.0, 70.0, 70.0), keep), stock: geo(keep.offset(skin)), load: crate::load::DEFAULT_OPTIMAL_LOAD }
}

/// A block with a square pocket 34 wide open at +X, under a skin.
fn pocket(skin: f64) -> Fixture {
    part("pocket", &minus(&rect(-15.0, -30.0, 25.0, 30.0), &rect(0.0, -17.0, 40.0, 17.0)), skin)
}

fn any(id: &str) -> (Fixture, Ask) {
    let f = match id.strip_prefix('N').and_then(|d| d.parse().ok()) {
        Some(deg) => notch(deg, 2.0),
        None if id.starts_with('S') && id.len() == 3 => faces(id[1..].parse().unwrap_or(90.0)),
        None if id == "POCKET" => pocket(2.0),
        None => return fixture(id),
    };
    let a = ask_at(f.load);
    (f, a)
}

/// `a` with a minimum cutting radius.
fn turning(a: Ask, rho: f64) -> Ask {
    Ask { tune: crate::adaptive_tune::AdaptiveTune { min_radius: Some(rho), ..a.tune }, ..a }
}

/// The plan of `f` for `a`, whole and safe as every plan's pins ask, each
/// corner pass under the load on the exact stock too; with the corner stock
/// within reach that stands (mm2).
fn cleared(f: &Fixture, a: &Ask) -> (AirZones, f64) {
    let z = air_zones(&f.area, &f.stock, a).unwrap_or_else(|e| panic!("{}: refused: {e}", f.id));
    if let Some(why) = flaw_of(f, a, &z) {
        panic!("{}: {why}", f.id);
    }
    assert_eq!(z.hops(), 0, "{}: hops", f.id);
    assert_eq!(link_in_stock(&z, a.r), None, "{}", f.id);
    let loads = exact(&z, a.r);
    let worst = loads.iter().fold(0.0f64, |w, l| w.max(l.0));
    let left = geo(z.map.reach.difference(&geo(Region::sweep(&z.walks, a.r + 0.02)))).area();
    println!("{}: {} corner passes, worst {:.3} on the exact stock ({:.3} on the plan's), {left:.3} mm2 left {:?}", f.id, loads.len(), worst, z.worst.0, z.notes);
    assert!(worst <= a.limit, "{}: {worst:.4} over {:.4}", f.id, a.limit);
    (z, left)
}

/// [`cleared`] at the default load: the passes it takes and what it leaves
/// are at most these.
fn leaves(f: &Fixture, passes: usize, most: f64) {
    let (z, left) = cleared(f, &ask_at(f.load));
    let n = walk_kinds(&z).iter().filter(|k| **k == "corner").count();
    assert!(n >= 1 && n <= passes, "{}: {n} corner passes", f.id);
    assert!(left <= most, "{}: {left:.3} mm2 left, {most} at most", f.id);
    let said = z.notes.iter().filter(|s| s.contains("inside corner at") && s.contains("mm thick")).count();
    assert!(said >= 1, "{}: what stays is named: {:?}", f.id, z.notes);
}

#[test]
fn the_crescent_of_y_and_an_is_gone() {
    // 4.86 and 4.87 mm2 without the corner passes.
    leaves(&fixture("Y").0, 9, 0.84);
    leaves(&fixture("AN").0, 9, 0.84);
}

#[test]
fn a_120_degree_corner_is_cleared() {
    leaves(&notch(120.0, 2.0), 2, 0.24);
}

#[test]
fn a_90_degree_corner_across_the_grid_keeps_a_thin_rest() {
    leaves(&faces(90.0), 11, 1.08);
}

#[test]
fn a_60_degree_corner_keeps_a_rest_and_says_so() {
    let f = faces(60.0);
    leaves(&f, 18, 2.30);
    let z = air_zones(&f.area, &f.stock, &ask_at(f.load)).unwrap_or_else(|e| panic!("{e}"));
    assert_eq!(z.short.len(), 1, "{:?}", z.notes);
}

#[test]
fn the_corners_of_an_open_pocket_in_thin_stock() {
    leaves(&pocket(2.0), 18, 1.68);
}

/// What a disc of radius `r` in a notch of 60 degrees leaves at its tip:
/// the kite between the tip, the tangent points and the centre, less it.
fn tip_60(r: f64) -> Region {
    let (c, t) = (2.0 * r, 1.5 * r);
    let h = t * 30f64.to_radians().tan();
    let disc: Vec<(f64, f64)> = (0..720).map(|k| f64::from(k) * std::f64::consts::TAU / 720.0).map(|a| (c + r * a.cos(), r * a.sin())).collect();
    minus(&poly(&[(0.0, 0.0), (t, -h), (c, 0.0), (t, h)]), &poly(&disc))
}

/// A minimum cutting radius: the passes go down to it and no further; what
/// it leaves is the stock behind its arc, no more and no less, and no corner
/// falls short (a short one alone is a warning).
#[test]
#[ignore = "slow: a plan under a 1 mm radius takes minutes (its arcs are fine); run in release"]
fn a_minimum_radius_leaves_what_stands_behind_its_arc() {
    let f = notch(60.0, 2.0);
    let a = turning(ask_at(f.load), 1.0);
    let (z, left) = cleared(&f, &a);
    assert!(walk_kinds(&z).contains(&"corner"), "{:?}", z.notes);
    assert_eq!(crate::machining2d::min_turn::too_tight(&z.walks, 1.0), None);
    let want = geo(minus(&tip_60(a.r + 1.0), &tip_60(a.r)).intersect(&f.stock)).area();
    assert!((z.map.corners.area() - want).abs() < 0.15, "{:.3} mm2 kept, {want:.3} expected", z.map.corners.area());
    assert!(left < 0.5 && z.short.is_empty(), "{left:.3} mm2 left within the radius, {:?}", z.notes);
}

/// At a low load a narrow corner ends, within its bound, and says what it
/// keeps and why.
#[test]
fn a_narrow_corner_at_a_low_load_ends_by_name() {
    let f = faces(60.0);
    let (z, left) = cleared(&f, &ask_at(0.1));
    let n = walk_kinds(&z).iter().filter(|k| **k == "corner").count();
    assert!(n <= MAX_CORNER_PASSES, "{n}");
    assert!(left > 1.0 && z.short.len() == 1 && !z.short[0].1.is_empty(), "{left:.3} {:?}", z.notes);
}

/// Every sheet fixture: a digest of its walks, its time and what it leaves.
#[test]
#[ignore = "a probe: prints the digests, times and leftovers"]
fn probe_every_fixture() {
    let one = |id: &str| {
        let (id0, opt) = id.split_once('/').unwrap_or((id, ""));
        let (f, a) = any(id0);
        let a = match (opt.strip_prefix('r').and_then(|v| v.parse().ok()), opt.strip_prefix('l').and_then(|v| v.parse().ok())) {
            (Some(rho), _) => turning(a, rho),
            (_, Some(load)) => ask_at(load),
            _ => a,
        };
        let t = std::time::Instant::now();
        let z = match air_zones(&f.area, &f.stock, &a) {
            Ok(z) => z,
            Err(e) => {
                println!("PROBE {id} {:.2}s refused {e}", t.elapsed().as_secs_f64());
                return;
            }
        };
        let t = t.elapsed().as_secs_f64();
        let mut h = 0xcbf2_9ce4_8422_2325u64;
        for p in z.walks.iter().flatten() {
            for v in [p.x, p.y] {
                h = (h ^ v.to_bits()).wrapping_mul(0x100_0000_01b3).rotate_left(5);
            }
        }
        let left = geo(z.map.reach.difference(&geo(Region::sweep(&z.walks, a.r + 0.02))));
        let mut ps: Vec<String> = Vec::new();
        for p in geo(components(&left)) {
            if let (true, Some((lo, hi))) = (p.area() > 0.1, p.bounds()) {
                let thick = (1..100).take_while(|&k| p.offset(-0.01 * f64::from(k)).is_ok_and(|o| !o.is_empty())).count();
                ps.push(format!("{:.2}mm2 {:.2}thick @({:.1},{:.1})", p.area(), 0.02 * thick as f64, 0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y)));
            }
        }
        println!("PROBE {id} {t:.2}s {h:016x} walks {} worst {:.4} limit {:.4} rest {:.4}% cut {:.0} left {} {ps:?} {:?}", z.walks.len(), z.worst.0, a.limit, z.rest * 100.0, z.travel.cut, ps.len(), z.notes.iter().filter(|n| n.contains("inside corner")).collect::<Vec<_>>());
        println!("EXACT {id} corner kept {:.3} short {:?} {:?}", z.map.corners.area(), z.short.iter().map(|s| (s.0.area(), s.1.clone())).collect::<Vec<_>>(), exact(&z, a.r).iter().map(|w| format!("{:.3}", w.0)).collect::<Vec<_>>());
    };
    let ids: Vec<String> = sheet_fixtures().into_iter().map(|f| f.id).chain(["N60", "N90", "N120", "N30", "N10", "POCKET", "Y/r1", "Y/r0.3", "Y/r2", "N60/r1", "N60/r0.2", "N60/l0.05", "S90/r1", "S60/r1", "S90/r2", "S60/r0.5", "S60/r0.2", "S90/r0.2", "S90/l0.05", "S60/l0.03", "S90/l0.03", "S60", "S90", "S60/l0.1"].map(String::from)).filter(|id| std::env::var("ONLY").map_or(true, |o| o.split(',').any(|x| x == id))).collect();
    std::thread::scope(|s| {
        for id in &ids {
            s.spawn(move || one(id));
        }
    });
}
