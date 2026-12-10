//! The zone plan on the prototype's fixtures (#5568): a 70 x 70 stock,
//! a 10 mm tool at a load of 0.5. Ours.

use super::zones::Ask;
use super::air_zones;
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
pub(super) fn off_legal(z: &super::air_zones::AirZones) -> f64 {
    z.walks.iter().map(|w| z.map.legal.clip_polyline(w, false).unwrap_or_default().iter().map(|s| s.windows(2).map(|p| (p[1].x - p[0].x).hypot(p[1].y - p[0].y)).sum::<f64>()).sum::<f64>()).sum()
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
                (z.travel.air + z.travel.lift) / z.travel.cut.max(1e-9), z.air_share(), z.hops(), z.walks.len(), super::guard::crossing_pairs(&z.walks).len(), super::first_crossing(&z.walks), off_legal(&z), t.elapsed().as_secs_f64(), z.notes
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
