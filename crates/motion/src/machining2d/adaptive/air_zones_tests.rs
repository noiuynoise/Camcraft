//! The zone plan on the prototype's fixtures (#5568): a 70 x 70 stock,
//! a 10 mm tool at a load of 0.5. Ours.

use super::air_zones::AirZones;
use super::lift_link::legs;
use super::zones::Ask;
use super::{air_zones, boundary_dist, first_crossing};
use crate::machining2d::pocket_hsm::{HSM_REST_MAX, over_budget};
use crate::machining2d::pocket_hsm::PLAN_TOL as PLAN_TOL_ZONES;
use crate::geo2d::{Loop, Point2, Region};

const R: f64 = 5.0;
const LOAD: f64 = 0.5;

fn poly(p: &[(f64, f64)]) -> Region {
    let Ok(l) = Loop::new(p.iter().map(|&(x, y)| Point2::new(x, y)).collect()) else { panic!("loop") };
    let Ok(r) = Region::new(vec![l]) else { panic!("region") };
    r
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    poly(&[(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
}

/// The prototype's fixtures A-G: (name, area, stock).
pub(super) fn fixtures() -> Vec<(&'static str, Region, Region)> {
    let stock = rect(-35.0, -35.0, 35.0, 35.0);
    let k = 30f64.to_radians().tan();
    let oblique = poly(&[(-35.0, -35.0), (35.0 - 35.0 * k, -35.0), (35.0 + 35.0 * k, 35.0), (-35.0, 35.0)]);
    let Ok(narrow) = rect(0.0, -12.0, 24.0, 12.0).union(&rect(23.0, -6.0, 45.0, 6.0)) else { panic!("union") };
    let Ok(g) = rect(-48.0, -48.0, 48.0, 48.0).difference(&rect(-15.0, -10.0, 15.0, 10.0)) else { panic!("difference") };
    vec![
        ("A. slot ending on the stock edge (40 wide)", rect(0.0, -20.0, 35.0, 20.0), stock.clone()),
        ("B. open bay past the stock edge", rect(0.0, -20.0, 48.0, 20.0), stock.clone()),
        ("C. corner notch open on two edges", rect(10.0, 10.0, 35.0, 35.0), stock.clone()),
        ("D. 16 wide slot, stock edge at 30 deg", rect(0.0, -8.0, 42.0, 8.0), oblique),
        ("E. narrow mouth (12 wide) to a 24 bay", narrow, stock.clone()),
        ("F. closed pocket (control)", rect(-15.0, -15.0, 15.0, 15.0), stock.clone()),
        ("G. clear around a boss (open on all sides)", g, stock),
    ]
}

pub(super) fn ask() -> Ask {
    ask_at(LOAD)
}

/// The ask at `load` (ae/D).
pub(super) fn ask_at(load: f64) -> Ask {
    Ask { r: R, leave: 0.0, step: crate::load::load_step(2.0 * R, load), limit: load * (1.0 + PLAN_TOL_ZONES), bite: super::BITE_LOAD, min_cut: 3.0 * R, helix_r: 2.0, gap: 0.005, climb: true }
}

/// The length of the walks outside the legal centres (mm).
pub(super) fn off_legal(z: &AirZones) -> f64 {
    z.walks.iter().map(|w| outside(&z.map.legal, w)).sum()
}

/// The length of `pts` outside `reg` (mm).
fn outside(reg: &Region, pts: &[Point2]) -> f64 {
    let Ok(out) = reg.clip_polyline(pts, false) else { return f64::INFINITY };
    out.iter().map(|s| s.windows(2).map(|p| (p[1].x - p[0].x).hypot(p[1].y - p[0].y)).sum::<f64>()).sum()
}

/// The zone plan of fixture `tag` (its first letter), held to the
/// pocket's gates and the keep law: every walk and every link leg in the
/// legal centres (out of the keep grown by the tool), the descent in the
/// air clear of the stock.
fn gated(tag: &str) -> AirZones {
    let Some((name, area, stock)) = fixtures().into_iter().find(|f| f.0.starts_with(tag)) else { panic!("no fixture {tag}") };
    let a = ask();
    let z = match air_zones(&area, &stock, &a) {
        Ok(z) => z,
        Err(e) => panic!("{name}: {e}"),
    };
    assert!(z.worst.0 <= a.limit, "{name}: load {:.3} at {:?}", z.worst.0, z.worst.1);
    assert!(z.rest <= HSM_REST_MAX, "{name}: rest {:.4}", z.rest);
    assert_eq!(first_crossing(&z.walks), None, "{name}: a crossing");
    assert_eq!(over_budget(&z.travel, 1), None, "{name}: {:?}", z.travel);
    assert_eq!(z.hops(), 0, "{name}: hops");
    for w in &z.walks {
        assert!(outside(&z.map.legal, w) <= 1e-6, "{name}: a walk leaves the legal centres");
        for &p in w {
            assert!(!z.map.keep.contains(p) && boundary_dist(&z.map.keep, p) >= R - 1e-3, "{name}: a walk in the keep at {p:?}");
        }
    }
    for (k, j) in z.joins.iter().enumerate() {
        let (Some(ret), Some(&from)) = (j, k.checked_sub(1).and_then(|i| z.walks[i].last())) else { continue };
        for (p, q, _, _) in legs(from, ret) {
            assert!(outside(&z.map.legal, &[p, q]) <= 1e-6, "{name}: a link leg leaves the legal centres at {p:?}");
        }
    }
    let s = z.spot;
    assert!(!stock.contains(s) && boundary_dist(&stock, s) >= R + a.helix_r + a.gap, "{name}: the descent at {s:?} is not in the air");
    assert_eq!(z.walks.first().and_then(|w| w.first()).copied(), Some(Point2::new(s.x - a.helix_r, s.y)), "{name}: the first walk leaves the helix");
    z
}

/// Pin of the share of the walks that cuts nothing (ours, measured).
fn air_share_is(z: &AirZones, share: f64) {
    assert!((z.air_share() - share).abs() <= 0.005, "air share {:.4}, pinned {share}", z.air_share());
}

#[test]
fn a_slot_ending_on_the_stock_edge() {
    air_share_is(&gated("A"), 0.094);
}

#[test]
fn an_open_bay_past_the_stock_edge_plans_as_the_slot() {
    let z = gated("B");
    air_share_is(&z, 0.094);
    // The air past the stock is no material: the same plan as A.
    assert_eq!(z.walks, gated("A").walks);
}

#[test]
fn a_corner_notch_open_on_two_edges() {
    air_share_is(&gated("C"), 0.164);
}

#[test]
fn a_slot_whose_stock_edge_runs_at_30_degrees() {
    air_share_is(&gated("D"), 0.200);
}

#[test]
fn a_narrow_mouth_to_a_bay_clears_the_neck_then_the_bay() {
    let z = gated("E");
    air_share_is(&z, 0.264);
    assert!(z.notes.iter().any(|n| n.starts_with("trochoidal zone")), "{:?}", z.notes);
}

#[test]
fn around_a_boss_open_on_all_sides() {
    air_share_is(&gated("G"), 0.085);
}

/// A closed pocket has no air to descend in: the zone plan refuses it
/// by name (the pocket keeps its old plan, `pocket_air_seat`'s pin).
#[test]
fn a_closed_pocket_is_refused() {
    let Some((_, area, stock)) = fixtures().into_iter().find(|f| f.0.starts_with('F')) else { panic!("no F") };
    match air_zones(&area, &stock, &ask()) {
        Err(e) => assert!(e.contains("no room for a descent in the air"), "{e}"),
        Ok(_) => panic!("a closed pocket planned from the air"),
    }
}

#[test]
#[ignore = "scratch readings"]
fn readings() {
    let only = std::env::var("ZONES_ONLY").unwrap_or_default();
    for (name, area, stock) in fixtures() {
        if !only.is_empty() && !only.contains(&name[..1]) {
            continue;
        }
        let t = std::time::Instant::now();
        let load = std::env::var("ZONES_LOAD").ok().and_then(|v| v.parse().ok()).unwrap_or(LOAD);
        match air_zones(&area, &stock, &ask_at(load)) {
            Ok(z) => println!(
                "{name}: worst {:.3} at ({:.2}, {:.2}) rest {:.2}% cut {:.0} air {:.0} lift {:.0} noncut {:.2} air-share {:.3} hops {} walks {} crossings {} first {:?} off-legal {:.4} [{:.1}s] {:?}",
                z.worst.0, z.worst.1.x, z.worst.1.y, z.rest * 100.0, z.travel.cut, z.travel.air, z.travel.lift,
                (z.travel.air + z.travel.lift) / z.travel.cut.max(1e-9), z.air_share(), z.hops(), z.walks.len(), super::guard::crossing_pairs(&z.walks).len(), first_crossing(&z.walks), off_legal(&z), t.elapsed().as_secs_f64(), z.notes
            ),
            Err(e) => println!("{name}: refused: {e} [{:.1}s]", t.elapsed().as_secs_f64()),
        }
    }
}

#[test]
#[ignore = "scratch crossing classes"]
fn crossing_classes() {
    use super::guard::{crossing_pairs, crosses};
    let only = std::env::var("ZONES_ONLY").unwrap_or_default();
    let load = std::env::var("ZONES_LOAD").ok().and_then(|v| v.parse().ok()).unwrap_or(LOAD);
    for (name, area, stock) in fixtures() {
        if !only.is_empty() && !only.contains(&name[..1]) {
            continue;
        }
        let Ok(z) = air_zones(&area, &stock, &ask_at(load)) else { continue };
        if let Ok(path) = std::env::var("ZONES_WALKS") {
            let pts = |v: &[Point2]| v.iter().map(|p| [p.x, p.y]).collect::<Vec<_>>();
            let loops = |r: &Region| r.loops().iter().map(|l| pts(l.points())).collect::<Vec<_>>();
            let j = serde_json::json!({"walks": z.walks.iter().map(|w| pts(w)).collect::<Vec<_>>(), "marks": z.marks, "keep": loops(&z.map.keep), "legal": loops(&z.map.legal)});
            let _ = std::fs::write(format!("{path}{}.json", &name[..1]), j.to_string());
        }
        for (a, b) in crossing_pairs(&z.walks).into_iter().take(12) {
            let (wa, wb) = (&z.walks[a], &z.walks[b]);
            for i in 0..wa.len().saturating_sub(1) {
                for j in 0..wb.len().saturating_sub(1) {
                    if a == b && j <= i + 1 {
                        continue;
                    }
                    let (p, q, r, s) = (wa[i], wa[i + 1], wb[j], wb[j + 1]);
                    if !crosses(p, q, r, s) {
                        continue;
                    }
                    let ang = ((q.y - p.y).atan2(q.x - p.x) - (s.y - r.y).atan2(s.x - r.x)).to_degrees().rem_euclid(180.0);
                    let ma = z.marks[a].get(i).copied().unwrap_or(-1.0);
                    let mb = z.marks[b].get(j).copied().unwrap_or(-1.0);
                    println!(
                        "{} walks {a}/{} seg {i}/{} load {ma:.3} x walk {b} seg {j}/{} load {mb:.3} at ({:.3}, {:.3}) wall {:.3} angle {ang:.1}",
                        &name[..1], z.walks.len(), wa.len() - 1, wb.len() - 1, p.x, p.y, super::boundary_dist(&z.map.legal, p), 
                    );
                }
            }
        }
    }
}
