//! The lead arcs.
use std::collections::BTreeMap;

use super::air_zones::{AirZones, air_zones};
use super::air_zones_fixtures::sheet_fixtures;
use super::air_zones_tests::{ask_at, poly, rect};
use super::leads::{Led, LeadAsk, LeadSpec, Miss, Plan, led};
use super::raster::Raster;
use super::zones::{Ask, LeadArc, Loops};
use super::{BITE_LOAD, GRID_PER_D};
use crate::load::deg_at_rim;
use crate::geo2d::{Loop, Point2, Region};
use super::guard::crosses;
use super::lift_split::seg_dist;
use super::lift_swept::EDGE;
use crate::load::DEFAULT_OPTIMAL_LOAD;

pub(super) fn fresh(z: &AirZones, stock: &Region, r: f64) -> Raster {
    let m = &z.map;
    let (Some((lo, hi)), Some((rlo, rhi))) = (m.legal.bounds(), m.reach.bounds()) else { panic!("bounds") };
    let pad = (rlo.x - lo.x).max(rlo.y - lo.y).max(hi.x - rhi.x).max(hi.y - rhi.y).max(0.0) + 2.0 * r;
    let Ok(mut ras) = Raster::from_region(&m.reach, 2.0 * r / GRID_PER_D, pad) else { panic!("raster") };
    let mm = pad + 2.0 * r;
    ras.open_air(&rect(rlo.x - mm, rlo.y - mm, rhi.x + mm, rhi.y + mm).difference(stock).unwrap_or_default());
    ras
}

fn acc() -> Vec<(String, Region, Region, f64, bool)> {
    let hept = poly(&[(30.0, 0.0), (18.0, 26.0), (-10.0, 30.0), (-30.0, 12.0), (-28.0, -16.0), (-6.0, -30.0), (20.0, -24.0)]);
    let ell = poly(&[(-30.0, -30.0), (30.0, -30.0), (30.0, -5.0), (-5.0, -5.0), (-5.0, 30.0), (-30.0, 30.0)]);
    let big = rect(-60.0, -60.0, 60.0, 60.0);
    let mut out = Vec::new();
    for (id, part, h) in [("ACC-2", &hept, 44.0), ("ACC-3b/2", &hept, 32.0), ("ACC-3b/3", &hept, 33.0), ("ACC-4", &ell, 44.0)] {
        let Ok(a) = big.difference(part) else { panic!("area") };
        out.push((id.to_string(), a, rect(-h, -h, h, h), DEFAULT_OPTIMAL_LOAD, false));
    }
    let mut w = vec![(-45.0, 35.0), (-45.0, -35.0), (-20.0, -35.0)];
    for k in 0..=24 {
        let a = (180.0 - 90.0 * k as f64 / 24.0f64).to_radians();
        w.push((-8.0 + 12.0 * a.cos(), 12.0 * a.sin()));
    }
    for k in 0..=48 {
        let a = (180.0 + 180.0 * k as f64 / 48.0f64).to_radians();
        w.push((20.0 + 8.0 * a.cos(), 12.0 + 8.0 * a.sin()));
    }
    w.extend([(45.0, 12.0), (45.0, 35.0)]);
    let Ok(a) = big.difference(&poly(&w)) else { panic!("area") };
    let Ok(a) = a.intersect(&rect(-44.0, -60.0, 60.0, 30.0)) else { panic!("area") };
    out.push(("ACC-5".into(), a, rect(-45.0, -35.0, 45.0, 35.0), DEFAULT_OPTIMAL_LOAD, false));
    out
}

/// The ACC-like areas and the plot sheet's fixtures that plan in time: id,
/// area, stock, load, Trochoidal.
pub(super) fn fixtures() -> Vec<(String, Region, Region, f64, bool)> {
    let mut jobs = acc();
    jobs.extend(sheet_fixtures().into_iter().filter(|f| !["J", "K", "O", "R", "Rt", "Jt"].contains(&f.id.as_str())).map(|f| (f.id.clone(), f.area.clone(), f.stock.clone(), f.load, f.troch())));
    jobs
}

/// The zone plan `z` as the leads read it.
pub(super) fn plan_of<'a>(z: &'a AirZones, stock: &'a Region, a: &Ask, ras: &'a Raster, trim: bool) -> Plan<'a> {
    let d = 2.0 * a.r;
    let rim = crate::quality::rim_for(d, ras.h);
    Plan { walks: &z.walks, joins: &z.joins, legal: &z.map.legal, ras, climb: a.climb, r: a.r, rim, step: a.r / 10.0, bound: deg_at_rim(a.limit, d, rim), bite: deg_at_rim(BITE_LOAD, d, rim), over_cut: true, trim, lift: a.tune.lift(), stock: Some(stock), orbit: None, column: None }
}

#[test]
#[ignore = "measures how many lead arcs fit, minutes in release"]
fn measure() {
    let jobs = fixtures();
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|s| {
        for _ in 0..16 {
            s.spawn(|| {
                while let Some((id, area, stock, load, troch)) = jobs.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)) {
                    // Without a minimum radius: the radius and the trim; with
                    // one: the default sizes under it, and the vertical one
                    // at the most that is sure to fit.
                    let sets: [(Option<f64>, &[(f64, f64, bool)]); 3] =
                        [(None, &[(1.0, 1.0, false), (1.0, 1.0, true), (1.8, 1.0, true), (3.0, 1.0, false), (3.0, 1.0, true)]), (Some(1.0), &[(0.9, 0.5, false), (0.9, 0.5, true)]), (Some(2.0), &[(1.8, 1.0, false), (1.8, 1.0, true)])];
                    let mut said = String::new();
                    for (min, sizes) in sets {
                        let mut a = Ask { loops: troch.then_some(Loops { width: None }), ..ask_at(*load) };
                        a.tune.min_radius = min;
                        let z = match air_zones(area, stock, &a) {
                            Ok(z) => z,
                            Err(e) => {
                                println!("FIT|{id}|refused|R {min:?}: {e}");
                                continue;
                            }
                        };
                        let ras = fresh(&z, stock, a.r);
                        let rim = crate::quality::rim_for(2.0 * a.r, ras.h);
                        let mut bare = ras.clone();
                        let planned = z.walks.iter().map(|w| bare.walk(w, a.r, rim, a.r / 10.0).0).fold(0.0, f64::max);
                        for &(rho, rise, trim) in sizes {
                            let s = LeadSpec { arc: Some(LeadArc { radius: rho, sweep: std::f64::consts::FRAC_PI_2 }), rise };
                            let p = plan_of(&z, stock, &a, &ras, trim);
                            let l = led(&p, &LeadAsk { on: Some(s), off: Some(s) });
                            let (cut_off, left) = trimmed(&z.walks, &l, stock, a.r);
                            let mut why: BTreeMap<String, usize> = BTreeMap::new();
                            l.missed.iter().for_each(|m| *why.entry(format!("{}{:?}", if m.onto { "on:" } else { "off:" }, m.why)).or_insert(0) += 1);
                            let n = |on: bool| l.ends.iter().filter(|e| if on { e.on.arc.is_some() } else { e.off.arc.is_some() }).count();
                            let at: Vec<String> = l.missed.iter().take(6).map(|m| format!("{}{}{:?}({:.1},{:.1})", m.walk, if m.onto { "on" } else { "off" }, m.why, m.at.x, m.at.y)).collect();
                            let load = format!("worst {:.2} of {:.2} planned {:.2}|standing {} of {}|cut back {cut_off}, left {left:.5}", l.worst.0, p.bound, planned, l.standing, bare.standing());
                            said += &format!("FIT|{id}|{} walks|R{} r{rho} rz{rise} trim {trim}|on {}/{}|off {}/{}|{why:?}|{at:?}|{load}|{:.5?}|{:?}\n", z.walks.len(), min.unwrap_or(0.0), n(true), z.walks.len(), n(false), z.walks.len(), exact(&l, stock, a.r), roads(&z, &l, &ras, &p));
                        }
                    }
                    print!("{said}");
                }
            });
        }
    });
}

/// How the returns of `l` run, and why one is not lifted over the floor:
/// the planned one went over the retract plane already, or the straight
/// chord between the leads runs over the part, over stock, or is free (the
/// vertical arcs, or an earlier link, stand in the way).
fn roads(z: &AirZones, l: &Led, fresh: &Raster, p: &Plan<'_>) -> (BTreeMap<&'static str, usize>, String) {
    // The returns that only the leads send over the plane: how many, their
    // way across, and the planned links' length.
    let (mut new, mut across, mut plain) = (0usize, 0.0f64, 0.0f64);
    let mut ras = fresh.clone();
    let mut n: BTreeMap<&'static str, usize> = BTreeMap::new();
    for (k, (w, e)) in l.walks.iter().zip(&l.ends).enumerate() {
        let gone = l.missed.iter().any(|m| m.why == Miss::Link && (m.onto && m.walk == k || !m.onto && m.walk + 1 == k));
        let led_high = l.joins[k].as_ref().is_some_and(|j| j.high);
        let was_high = z.joins.get(k).is_some_and(|j| j.as_ref().is_some_and(|j| j.high));
        if let Some(j) = k.checked_sub(1).filter(|_| gone || led_high || was_high) {
            let free = |w: &[Point2], a: Option<Point2>, on: bool| a.or(if on { w.first().copied() } else { w.last().copied() }).unwrap_or_default();
            let a = free(&l.walks[j], l.ends[j].off.arc.as_ref().map(|a| a.free(false)), false);
            let b = free(w, e.on.arc.as_ref().map(|a| a.free(true)), true);
            if led_high && !was_high {
                new += 1;
                across += super::front::dist(a, b);
                if let (Some(Some(ret)), Some(&from)) = (z.joins.get(k), z.walks[j].last()) {
                    plain += super::lift_link::legs(from, ret).iter().map(|l| super::front::dist(l.0, l.1)).sum::<f64>();
                }
            }
            let why = match (was_high, crate::machining2d::slots::chord_clears(p.legal, a, b), ras.capsule_clear(a, b, p.r - super::lift_link::GRAZE)) {
                (true, ..) => ("planned over the plane: led", "planned over the plane: LOST"),
                (_, false, _) => ("part between: over the plane", "part between: LOST"),
                (_, _, false) => ("stock between: over the plane", "stock between: LOST"),
                _ => ("chord free: over the plane", "chord free: LOST"),
            };
            *n.entry(if gone { why.1 } else { why.0 }).or_insert(0) += 1;
        }
        for path in e.on.arc.iter().map(|a| &a.fan[..]).chain([&w[..]]).chain(e.off.arc.iter().map(|a| &a.fan[..])) {
            ras.walk(path, p.r, p.rim, p.step);
        }
    }
    (n, format!("{new} new over the plane, {across:.0} mm across for {plain:.0} mm of link"))
}

/// The walk ends cut back for a lead, and the most stock (mm2) that only
/// one of the pieces cut off would have cut: the final plan's walks and
/// leads against the plan's own walks.
fn trimmed(planned: &[Vec<Point2>], l: &Led, stock: &Region, r: f64) -> (usize, f64) {
    let all: Vec<&[Point2]> = l.walks.iter().map(Vec::as_slice).chain(l.ends.iter().flat_map(|e| [&e.on.arc, &e.off.arc]).flatten().map(|a| &a.fan[..])).collect();
    let (mut n, mut most) = (0, 0.0f64);
    for (w, v) in planned.iter().zip(&l.walks) {
        for onto in [true, false] {
            let at = |w: &[Point2]| if onto { w.first().copied() } else { w.last().copied() };
            let (Some(a), Some(b)) = (at(w), at(v)) else { continue };
            if super::front::dist(a, b) < 1e-9 {
                continue;
            }
            n += 1;
            let mut off: Vec<Point2> = Vec::new();
            let mut seg = w.clone();
            if !onto {
                seg.reverse();
            }
            for s in seg.windows(2) {
                off.push(s[0]);
                if seg_dist(b, s[0], s[1]) < 1e-6 {
                    off.push(b);
                    break;
                }
            }
            let Some(left) = super::leads_trim::left_of(&off, all.iter().copied(), Some(stock), r) else { panic!("left") };
            most = most.max(left.area());
        }
    }
    (n, most)
}

/// The stadium of radius `r` about `a`-`b`, its arcs inscribed (so it is
/// never more than the true sweep; half a micron under it).
fn stadium(a: Point2, b: Point2, r: f64) -> Region {
    let t = (b.y - a.y).atan2(b.x - a.x);
    let n = 128;
    let arc = |c: Point2, from: f64| (0..=n).map(move |k| from + std::f64::consts::PI * k as f64 / n as f64).map(move |w| Point2::new(c.x + r * w.cos(), c.y + r * w.sin())).collect::<Vec<_>>();
    let mut pts = arc(b, t - std::f64::consts::FRAC_PI_2);
    pts.extend(arc(a, t + std::f64::consts::FRAC_PI_2));
    let Ok(l) = Loop::new(pts) else { panic!("stadium") };
    let Ok(reg) = Region::new(vec![l]) else { panic!("stadium") };
    reg
}

/// The stock (mm2) under the tool's disc swept from `a` to `b`, less the
/// verifier's rim tolerance, after `cut` was cut: exact polygons, no grid.
fn exact_left(stock: &Region, cut: &[(Point2, Point2)], (a, b): (Point2, Point2), r: f64) -> f64 {
    let Ok(mut left) = stadium(a, b, r - 2.0 * EDGE).intersect(stock) else { panic!("left") };
    for &(c, d) in cut.iter().filter(|s| seg_gap((a, b), **s) < 2.0 * r) {
        if left.is_empty() {
            return 0.0;
        }
        let Ok(l) = left.difference(&stadium(c, d, r)) else { panic!("left") };
        left = l;
    }
    left.area()
}

fn seg_gap(u: (Point2, Point2), v: (Point2, Point2)) -> f64 {
    let d = seg_dist;
    d(u.0, v.0, v.1).min(d(u.1, v.0, v.1)).min(d(v.0, u.0, u.1)).min(d(v.1, u.0, u.1))
}

/// Where the properly crossing `u` and `v` meet.
fn meet(u: (Point2, Point2), v: (Point2, Point2)) -> Point2 {
    let (dx, dy, ex, ey) = (u.1.x - u.0.x, u.1.y - u.0.y, v.1.x - v.0.x, v.1.y - v.0.y);
    let t = ((v.0.x - u.0.x) * ey - (v.0.y - u.0.y) * ex) / (dx * ey - dy * ex);
    Point2::new(u.0.x + dx * t, u.0.y + dy * t)
}

/// The worst stock left, exactly, under the Z parts of the plan's leads
/// (run `rise` long), and under the tool where a lead crosses an earlier
/// path; and how many of each were read. No lead crosses a later path.
fn exact(l: &Led, stock: &Region, r: f64) -> ((f64, usize), (f64, usize)) {
    let segs = |p: &[Point2]| p.windows(2).map(|w| (w[0], w[1])).collect::<Vec<_>>();
    let (mut z, mut x) = ((0.0f64, 0), (0.0f64, 0));
    let mut cut: Vec<(Point2, Point2)> = Vec::new();
    for (k, (w, e)) in l.walks.iter().zip(&l.ends).enumerate() {
        let walk = segs(w);
        let mut lead = |cut: &[(Point2, Point2)], a: &super::zones::Lead, ahead: &[(Point2, Point2)]| {
            let fan = segs(&a.fan);
            let hit = |v: &(Point2, Point2)| fan.iter().copied().find(|u| crosses(u.0, u.1, v.0, v.1)).map(|u| meet(u, *v));
            for at in cut.iter().filter_map(hit) {
                x = (x.0.max(exact_left(stock, cut, (at, at), r)), x.1 + 1);
            }
            let later = ahead.iter().copied().chain(l.walks[k + 1..].iter().flat_map(|w| segs(w))).any(|v| hit(&v).is_some());
            assert!(!later, "walk {k}: a lead crosses a later path");
        };
        let mut rise = |cut: &[(Point2, Point2)], e: &super::leads::End| {
            if let Some(v) = &e.rise {
                z = (z.0.max(exact_left(stock, cut, (v.at, v.top(v.radius)), r)), z.1 + 1);
            }
        };
        rise(&cut, &e.on);
        if let Some(a) = &e.on.arc {
            lead(&cut, a, &walk);
            cut.extend(segs(&a.fan));
        }
        cut.extend(walk);
        if let Some(a) = &e.off.arc {
            lead(&cut, a, &[]);
            cut.extend(segs(&a.fan));
        }
        rise(&cut, &e.off);
    }
    (z, x)
}
