//! Pins on the corner passes of the zone plan (plan DH). Ours.

use super::super::air_zones;
use super::super::air_zones_fixtures::sheet_fixtures;
use super::fixture;
use crate::geo2d::Region;
use crate::machining2d::pocket_hsm::components;

fn geo<T, E: std::fmt::Display>(r: Result<T, E>) -> T {
    r.unwrap_or_else(|e| panic!("{e}"))
}

/// Every sheet fixture: a digest of its walks, its time and what it leaves.
#[test]
#[ignore = "a probe: prints the digests, times and leftovers"]
fn probe_every_fixture() {
    let one = |id: &str| {
        let (f, a) = fixture(id);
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
    };
    let ids: Vec<String> = sheet_fixtures().into_iter().map(|f| f.id).collect();
    std::thread::scope(|s| {
        for id in &ids {
            s.spawn(move || one(id));
        }
    });
}
