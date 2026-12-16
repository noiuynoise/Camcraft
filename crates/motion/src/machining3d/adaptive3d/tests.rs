//! Phase 1 laws of 3D Adaptive on hand-built meshes: the schedule's order,
//! nesting of keep-outs, the overhang rule, the axial allowance, the swept
//! area read small, the empty band on a vertical wall and the carry-down.
//! No planner is called (light lane). Provenance: our own tests.

use super::fake::rings;
use super::fixtures::{block, mushroom, pyramid, rect, stock_for, wedge};
use super::levels::{schedule, Pass};
use super::region::{area_at, keep_out, stock_with_part};
use super::stock::{band_worth_cutting, carried, cleared, reachable};
use crate::cl::{Move, MoveKind, Toolpath};
use crate::geo2d::{Point2, Region};
use crate::geometry::{Point3, Triangle};

const R: f64 = 3.0;

fn zs(p: &[Pass]) -> Vec<f64> {
    p.iter().map(|p| (p.z * 1e6).round() / 1e6).collect()
}

fn ok<T, E: std::fmt::Display>(r: Result<T, E>) -> T {
    match r {
        Ok(v) => v,
        Err(e) => panic!("{e}"),
    }
}

/// `a` minus `b` holds no area worth naming.
fn inside(a: &Region, b: &Region) -> bool {
    ok(a.difference(b)).area() < 1e-3
}

#[test]
fn schedule_runs_slab_by_slab_coarse_then_fines_upward() {
    let p = ok(schedule(30.0, 0.0, 10.0, 2.5));
    assert_eq!(zs(&p), vec![20.0, 22.5, 25.0, 27.5, 10.0, 12.5, 15.0, 17.5, 0.0, 2.5, 5.0, 7.5]);
    let fine: Vec<bool> = p.iter().map(|p| p.fine).collect();
    assert_eq!(fine, vec![false, true, true, true, false, true, true, true, false, true, true, true]);
    let tops: Vec<f64> = p.iter().map(|p| p.slab_top).collect();
    assert_eq!(tops, vec![30.0, 30.0, 30.0, 30.0, 20.0, 20.0, 20.0, 20.0, 10.0, 10.0, 10.0, 10.0]);
}

#[test]
fn schedule_keeps_the_remainder_at_the_bottom() {
    let p = ok(schedule(25.0, 0.0, 10.0, 0.0));
    assert_eq!(zs(&p), vec![15.0, 5.0, 0.0]);
    // The short last slab still climbs by the fine step, under its own top.
    let p = ok(schedule(25.0, 0.0, 10.0, 2.0));
    let last: Vec<f64> = p.iter().filter(|p| p.slab_top == 5.0).map(|p| p.z).collect();
    assert_eq!(last, vec![0.0, 2.0, 4.0]);
}

#[test]
fn schedule_without_fine_levels() {
    for fine in [0.0, 10.0, 12.0] {
        let p = ok(schedule(30.0, 0.0, 10.0, fine));
        assert_eq!(zs(&p), vec![20.0, 10.0, 0.0], "fine {fine}");
        assert!(p.iter().all(|p| !p.fine));
    }
}

#[test]
fn schedule_drops_a_fine_level_too_close_to_the_slab_top() {
    let p = ok(schedule(10.0, 0.0, 10.0, 3.3));
    assert_eq!(zs(&p), vec![0.0, 3.3, 6.6]);
    let p = ok(schedule(10.0, 0.0, 10.0, 3.2));
    assert_eq!(zs(&p), vec![0.0, 3.2, 6.4, 9.6]);
}

#[test]
fn schedule_refuses_by_name() {
    let e = schedule(30.0, 0.0, 10.0, 1e-4).err().map(|e| e.to_string()).unwrap_or_default();
    assert!(e.contains("levels"), "{e}");
    let e = schedule(30.0, 0.0, 10.0, -1.0).err().map(|e| e.to_string()).unwrap_or_default();
    assert!(e.contains("fine stepdown"), "{e}");
    assert!(schedule(30.0, 0.0, 0.0, 1.0).is_err());
    assert!(schedule(f64::NAN, 0.0, 10.0, 1.0).is_err());
}

fn parts() -> Vec<(&'static str, Vec<Triangle>, f64)> {
    vec![("wedge", wedge(), 20.0), ("pyramid", pyramid(), 28.0), ("mushroom", mushroom(), 22.0), ("block", block(), 20.0)]
}

#[test]
fn keep_outs_nest_going_down() {
    for (name, part, top) in parts() {
        let bodies: [&[Triangle]; 1] = [&part];
        let levels: Vec<f64> = (0..=((top * 2.0) as usize)).map(|i| 0.25 + 0.5 * i as f64).filter(|z| *z < top).collect();
        let keeps: Vec<Region> = levels.iter().map(|z| ok(keep_out(&bodies, *z, 0.0))).collect();
        for i in 0..keeps.len() {
            assert!(!keeps[i].is_empty(), "{name}: empty keep-out at {}", levels[i]);
            for j in i + 1..keeps.len() {
                assert!(inside(&keeps[j], &keeps[i]), "{name}: keep-out at {} is not inside the one at {}", levels[j], levels[i]);
            }
        }
    }
}

#[test]
fn no_level_under_the_mushroom_cap_enters_its_shadow() {
    let part = mushroom();
    let bodies: [&[Triangle]; 1] = [&part];
    let stock = stock_for(&part);
    let cap = rect((10.0, 50.0), (10.0, 50.0));
    for z in [0.0, 2.0, 7.5, 12.0, 13.9] {
        let area = ok(area_at(&stock, &ok(keep_out(&bodies, z, 0.0))));
        let hit = ok(area.intersect(&cap)).area();
        assert!(hit < 1e-3, "z {z}: the area enters the cap's shadow by {hit} mm2");
        // The plain section there is only the stem: the shadow is what keeps the cap out.
        let stem = ok(crate::geometry::slice::material_above(&part, z));
        assert!(stem.area() < 300.0, "z {z}: the section is the stem only ({})", stem.area());
    }
}

#[test]
fn the_axial_allowance_holds_a_floor_on_the_plane() {
    let part = block();
    let bodies: [&[Triangle]; 1] = [&part];
    let bare = ok(keep_out(&bodies, 20.0, 0.0));
    assert!(bare.area() < 1e-3, "nothing stands above the top face: {}", bare.area());
    let held = ok(keep_out(&bodies, 20.0, 0.5));
    assert!((held.area() - 900.0).abs() < 1.0, "the top face is kept out with an allowance: {}", held.area());
}

#[test]
fn keep_out_unites_every_body_and_refuses_bad_input() {
    let (a, b) = (block(), wedge());
    let both: [&[Triangle]; 2] = [&a, &b];
    let k = ok(keep_out(&both, 5.0, 0.0));
    let ka = ok(keep_out(&[&a], 5.0, 0.0));
    let kb = ok(keep_out(&[&b], 5.0, 0.0));
    assert!(inside(&ka, &k) && inside(&kb, &k));
    assert!(keep_out(&both, f64::NAN, 0.0).is_err());
    assert!(keep_out(&both, 5.0, -0.1).is_err());
}

fn mv(kind: MoveKind, a: (f64, f64, f64), b: (f64, f64, f64)) -> Move {
    let feed = if kind == MoveKind::Rapid { None } else { Some(1000.0) };
    Move::new(kind, Point3::new(a.0, a.1, a.2), Point3::new(b.0, b.1, b.2), feed)
}

#[test]
fn cleared_counts_only_cutting_moves_on_the_plane() {
    let z = 5.0;
    let path = Toolpath::new(vec![
        mv(MoveKind::Rapid, (0.0, 0.0, 20.0), (0.0, 0.0, 6.0)),
        mv(MoveKind::Plunge, (0.0, 0.0, 6.0), (0.0, 0.0, z)),
        mv(MoveKind::Feed, (0.0, 0.0, z), (20.0, 0.0, z)),
        mv(MoveKind::Feed, (20.0, 0.0, z), (20.0, 0.0, 7.0)),
        mv(MoveKind::Feed, (20.0, 0.0, 7.0), (40.0, 0.0, 7.0)),
        mv(MoveKind::Rapid, (40.0, 0.0, 7.0), (60.0, 0.0, z)),
    ]);
    let got = ok(cleared(&path, z, R));
    let truth = ok(Region::sweep(&[vec![Point2::new(0.0, 0.0), Point2::new(20.0, 0.0)]], R));
    assert!(inside(&got, &truth), "never larger than the true sweep");
    assert!(got.area() > 0.97 * truth.area(), "the film only: {} of {}", got.area(), truth.area());
    // Nothing on the plane: nothing cleared.
    assert!(ok(cleared(&path, 9.0, R)).is_empty());
    // Arcs count as their chords.
    let arc = Toolpath::new(vec![Move::new(MoveKind::Feed, Point3::new(10.0, 0.0, z), Point3::new(-10.0, 0.0, z), Some(1.0))
        .with_arc(Point2::new(0.0, 0.0), true)]);
    let half = ok(cleared(&arc, z, R));
    assert!(half.contains(Point2::new(0.0, 10.0)) && !half.contains(Point2::new(0.0, -10.0)));
    assert!(cleared(&path, z, 0.01).is_err());
}

/// One slab's coarse pass at `zk` with the fake planner: its swept area.
fn coarse_swept(part: &[Triangle], stock: &Region, zk: f64) -> (Region, Region) {
    let bodies: [&[Triangle]; 1] = [part];
    let keep = ok(keep_out(&bodies, zk, 0.0));
    let area = ok(area_at(stock, &keep));
    let s = ok(stock_with_part(stock, &keep));
    let path = ok(rings(&area, &s, zk, R, 0.0, 50.0, None));
    (ok(cleared(&path, zk, R)), area)
}

#[test]
fn a_vertical_wall_has_no_band_and_a_45_degree_wall_one_fine_step_wide() {
    let part = block();
    let stock = stock_for(&part);
    let (swept, _) = coarse_swept(&part, &stock, 10.0);
    let bodies: [&[Triangle]; 1] = [&part];
    let keep = ok(keep_out(&bodies, 12.5, 0.0));
    let left = ok(stock_with_part(&ok(stock.difference(&swept)), &keep));
    assert!(!ok(band_worth_cutting(&ok(area_at(&stock, &keep)), &left, R, 0.0)), "vertical wall: no band");

    let part = wedge();
    let stock = stock_for(&part);
    let (swept, _) = coarse_swept(&part, &stock, 10.0);
    let bodies: [&[Triangle]; 1] = [&part];
    let keep = ok(keep_out(&bodies, 12.5, 0.0));
    let left = ok(stock_with_part(&ok(stock.difference(&swept)), &keep));
    let area = ok(area_at(&stock, &keep));
    assert!(ok(band_worth_cutting(&area, &left, R, 0.0)));
    let band = ok(reachable(&area, &left, R, 0.0)).area();
    // 2.5 mm wide along the 40 mm slope, give or take the corners.
    assert!((70.0..140.0).contains(&band), "band {band} mm2");
}

#[test]
fn a_missed_piece_is_carried_down_and_corner_rest_is_not() {
    let part = wedge();
    let stock = stock_for(&part);
    let bodies: [&[Triangle]; 1] = [&part];
    let keep = ok(keep_out(&bodies, 10.0, 0.0));
    let area = ok(area_at(&stock, &keep));
    let s = ok(stock_with_part(&stock, &keep));
    let reach = ok(reachable(&area, &s, R, 0.0));
    let island = rect((55.0, 65.0), (10.0, 20.0));
    let swept = ok(reach.difference(&island));
    let c = ok(carried(&area, &s, &swept, R, 0.0));
    assert!(inside(&island, &c) || ok(island.difference(&c)).area() < 0.5, "the island is carried");
    // It lands in the next level's keep-out.
    let next = ok(ok(keep_out(&bodies, 0.0, 0.0)).union(&c));
    assert!(ok(island.intersect(&next)).area() > 99.0);
    // A strip thinner than a tenth of the diameter is corner rest.
    let strip = rect((55.0, 65.0), (10.0, 10.4));
    let swept = ok(reach.difference(&strip));
    assert!(ok(carried(&area, &s, &swept, R, 0.0)).area() < 1e-3);
    // An ideal pass carries nothing.
    assert!(ok(carried(&area, &s, &reach, R, 0.0)).is_empty());
}
