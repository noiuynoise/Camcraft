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
                "{name}: worst {:.3} at ({:.2}, {:.2}) rest {:.2}% cut {:.0} air {:.0} lift {:.0} noncut {:.2} air-share {:.3} hops {} walks {} crossings {} first {:?} [{:.1}s] {:?}",
                z.worst.0, z.worst.1.x, z.worst.1.y, z.rest * 100.0, z.travel.cut, z.travel.air, z.travel.lift,
                (z.travel.air + z.travel.lift) / z.travel.cut.max(1e-9), z.air_share(), z.hops(), z.walks.len(), super::guard::crossing_pairs(&z.walks).len(), super::first_crossing(&z.walks), t.elapsed().as_secs_f64(), z.notes
            ),
            Err(e) => println!("{name}: refused: {e} [{:.1}s]", t.elapsed().as_secs_f64()),
        }
    }
}
