//! The checker's own tests: a good hand-built path passes, and each check
//! finds the defect planted for it. Provenance: our own tests.

use super::check::{judge, levels, Asked, Check};
use super::fixture::{block, mushroom};
use camcraft_app::cl::{Move, MoveKind, Toolpath};
use camcraft_app::geometry::Point3;

const R: f64 = 3.0;

fn asked(coarse: f64, fine: f64, top: f64) -> Asked {
    Asked { top, bottom: 0.0, coarse, fine, radial: 0.0, axial: 0.0, r: R }
}

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// Square rings round the 30 mm block at each level, from the wall out past
/// the 70 mm stock, each entered by a plunge outside the stock. With
/// `skip_outer_at`, the three outer rings of that level are left out, which
/// leaves a 4 mm strip of stock along the stock edge.
fn rings(levels: &[f64], skip_outer_at: Option<f64>) -> Vec<Move> {
    let mut m = Vec::new();
    let mut at = p(-38.0, 0.0, 40.0);
    for &z in levels {
        for i in 0..8 {
            let h = 18.0 + 2.5 * i as f64;
            if i >= 5 && skip_outer_at == Some(z) {
                continue;
            }
            let start = p(-38.0, -h, 40.0);
            m.push(Move::new(MoveKind::Rapid, at, start, None));
            m.push(Move::new(MoveKind::Plunge, start, p(-38.0, -h, z), Some(300.0)));
            let pts = [p(-38.0, -h, z), p(-h, -h, z), p(h, -h, z), p(h, h, z), p(-h, h, z), p(-h, -h, z), p(-38.0, -h, z)];
            for w in pts.windows(2) {
                m.push(Move::new(MoveKind::Feed, w[0], w[1], Some(1000.0)));
            }
            m.push(Move::new(MoveKind::Rapid, p(-38.0, -h, z), start, None));
            at = start;
        }
    }
    m
}

fn faults(path: &[Move], a: &Asked, f: &super::fixture::Fixture) -> Vec<Check> {
    let (found, _, _) = judge(&Toolpath::new(path.to_vec()), &f.part, f.stock, a);
    for x in &found {
        println!("{:?}: {}", x.check, x.what);
    }
    found.iter().map(|x| x.check).collect()
}

#[test]
fn the_schedule_is_worked_out_on_its_own() {
    let z: Vec<f64> = levels(&asked(10.0, 2.5, 30.0)).iter().map(|l| l.0).collect();
    assert_eq!(z, vec![20.0, 22.5, 25.0, 27.5, 10.0, 12.5, 15.0, 17.5, 0.0, 2.5, 5.0, 7.5]);
}

#[test]
fn a_good_path_passes_every_check() {
    let f = block();
    let got = faults(&rings(&[10.0, 0.0], None), &asked(10.0, 2.5, 20.0), &f);
    assert!(got.is_empty(), "{got:?}");
}

#[test]
fn part_clear_finds_a_cut_into_the_part() {
    let f = block();
    let mut path = rings(&[10.0, 0.0], None);
    path.push(Move::new(MoveKind::Feed, p(20.0, 0.0, 5.0), p(14.0, 0.0, 5.0), Some(1000.0)));
    assert!(faults(&path, &asked(10.0, 2.5, 20.0), &f).contains(&Check::PartClear));
}

#[test]
fn overhang_finds_a_cut_under_the_cap() {
    let f = mushroom();
    let path = vec![Move::new(MoveKind::Feed, p(15.0, -5.0, 5.0), p(15.0, 5.0, 5.0), Some(1000.0))];
    let got = faults(&path, &asked(10.0, 2.5, 22.0), &f);
    assert!(got.contains(&Check::Overhang), "{got:?}");
    assert!(!got.contains(&Check::PartClear), "the stem is 4 mm off the cutter: {got:?}");
}

#[test]
fn link_clear_finds_a_rapid_through_stock() {
    let f = block();
    let mut path = vec![Move::new(MoveKind::Rapid, p(-38.0, -30.0, 5.0), p(38.0, -30.0, 5.0), None)];
    path.extend(rings(&[10.0, 0.0], None));
    assert!(faults(&path, &asked(10.0, 2.5, 20.0), &f).contains(&Check::LinkClear));
}

#[test]
fn order_finds_levels_out_of_order() {
    let f = block();
    assert!(faults(&rings(&[0.0, 10.0], None), &asked(10.0, 2.5, 20.0), &f).contains(&Check::Order));
    assert!(faults(&rings(&[10.0], None), &asked(10.0, 2.5, 20.0), &f).contains(&Check::Order), "a coarse level never cut");
}

#[test]
fn stair_finds_stock_left_over_the_reach() {
    let f = block();
    let got = faults(&rings(&[10.0, 0.0], Some(0.0)), &asked(10.0, 2.5, 20.0), &f);
    assert!(got.contains(&Check::Stair), "{got:?}");
}

#[test]
fn descent_in_air_finds_a_fine_level_entered_through_stock() {
    let f = block();
    let mut path = rings(&[10.0], None);
    path.push(Move::new(MoveKind::Plunge, p(25.0, 0.0, 40.0), p(25.0, 0.0, 2.5), Some(300.0)));
    let got = faults(&path, &asked(10.0, 2.5, 20.0), &f);
    assert!(got.contains(&Check::DescentInAir), "{got:?}");
}
