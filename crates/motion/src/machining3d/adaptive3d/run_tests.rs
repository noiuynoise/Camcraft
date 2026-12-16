//! Phase 2 laws of the 3D Adaptive loop with the ring stand-in planner
//! (light lane): pass order, one-level calls, the stock each fine pass is
//! given, the part inside every stock, refusals, links, determinism and the
//! carry-down. Provenance: our own tests.

use super::fake::rings;
use super::fixtures::{block, mushroom, rect, stock_for, wedge};
use super::region::keep_out;
use super::run::{adaptive3d_with, Adaptive3DOut, Adaptive3DParams};
use super::stock::cleared;
use crate::cl::{MoveKind, Toolpath};
use crate::entry::Entry3D;
use crate::geo2d::Region;
use crate::geometry::Triangle;
use crate::load::DEFAULT_OPTIMAL_LOAD;
use crate::machining2d::{GenError, PocketParams, PocketStrategy, SteeredOut};

pub(super) const R: f64 = 3.0;
pub(super) const CLEAR: f64 = 40.0;

pub(super) fn params(top: f64, coarse: f64, fine: f64) -> Adaptive3DParams {
    let mut links = crate::links::Links::PLANAR;
    links.approach.center_cutting = true;
    Adaptive3DParams {
        level: PocketParams {
            blend_radius: None,
            tool_diameter: 2.0 * R,
            stepover: 2.0,
            stock_to_leave: 0.0,
            clearance_z: CLEAR,
            retract_z: None,
            top_z: top,
            bottom_z: 0.0,
            stepdown: coarse,
            feed: 1000.0,
            plunge_feed: 300.0,
            climb: true,
            strategy: PocketStrategy::Adaptive,
            entry: Entry3D::Helix,
            helix_radius: 1.0,
            optimal_load: DEFAULT_OPTIMAL_LOAD,
            blend_turns: false,
            links,
        },
        fine_stepdown: fine,
        axial_stock_to_leave: 0.0,
    }
}

/// One planner call as the loop made it.
#[derive(Clone)]
struct Call {
    area: Region,
    p: PocketParams,
    stock: Region,
    path: Toolpath,
}

fn run(part: &[Triangle], top: f64, coarse: f64, fine: f64, fail_at: Option<f64>) -> (Result<Adaptive3DOut, GenError>, Vec<Call>) {
    let stock = stock_for(part);
    let bodies: [&[Triangle]; 1] = [part];
    let mut calls = Vec::new();
    let mut plan = |area: &Region, p: &PocketParams, s: &Region| -> Result<SteeredOut, GenError> {
        if fail_at.is_some_and(|z| (z - p.bottom_z).abs() < 1e-9) {
            return Err(GenError::Invalid("the stand-in refuses this level".into()));
        }
        let path = rings(area, s, p.bottom_z, 0.5 * p.tool_diameter, p.stock_to_leave, p.clearance_z, None)?;
        calls.push(Call { area: area.clone(), p: *p, stock: s.clone(), path: path.clone() });
        Ok(SteeredOut { path: (path, true), stops: Vec::new() })
    };
    let mut p = params(top, coarse, fine);
    // A caller's stock top over Top Z must not make a slab top a level.
    p.level.links.approach.stock_top = Some(top + 5.0);
    let out = adaptive3d_with(&bodies, &stock, &stock, &p, &mut plan);
    (out, calls)
}

fn ok<T, E: std::fmt::Display>(r: Result<T, E>) -> T {
    match r {
        Ok(v) => v,
        Err(e) => panic!("{e}"),
    }
}

fn round(z: f64) -> f64 {
    (z * 1e6).round() / 1e6
}

#[test]
fn passes_follow_the_schedule_and_each_call_is_one_level() {
    let (out, calls) = run(&wedge(), 20.0, 10.0, 2.5, None);
    let out = ok(out);
    let zs: Vec<f64> = out.passes.iter().map(|p| round(p.z)).collect();
    assert_eq!(zs, vec![10.0, 12.5, 15.0, 17.5, 0.0, 2.5, 5.0, 7.5]);
    for (c, p) in calls.iter().zip(&out.passes) {
        assert_eq!(c.p.top_z, p.slab_top);
        assert_eq!(c.p.bottom_z, p.z);
        let levels = ok(crate::machining2d::cut_levels(c.p.top_z, c.p.bottom_z, c.p.stepdown));
        assert_eq!(levels, vec![p.z], "one level per call");
        assert_eq!(c.p.links.approach.stock_top, None, "the slab top is the material top");
        // The cutting moves of the pass lie on its plane.
        assert!(c.path.moves.iter().filter(|m| m.kind == MoveKind::Feed).all(|m| (m.to.z - p.z).abs() < 1e-9));
    }
    // In the joined path the Z of the feed moves follows the same order.
    let mut seen: Vec<f64> = Vec::new();
    for m in out.path.moves.iter().filter(|m| m.kind == MoveKind::Feed) {
        if seen.last() != Some(&round(m.to.z)) {
            seen.push(round(m.to.z));
        }
    }
    assert_eq!(seen, zs);
}

#[test]
fn a_fine_pass_gets_the_outline_minus_what_the_slab_swept_below_it_with_the_part() {
    let part = wedge();
    let stock = stock_for(&part);
    let (out, calls) = run(&part, 20.0, 10.0, 2.5, None);
    let out = ok(out);
    let mut below = Region::empty();
    for (c, p) in calls.iter().zip(&out.passes) {
        let keep = ok(keep_out(&[&part], p.z, 0.0));
        let base = if p.fine { ok(stock.difference(&below)) } else { stock.clone() };
        let want = ok(base.union(&keep));
        let diff = ok(want.difference(&c.stock)).area() + ok(c.stock.difference(&want)).area();
        assert!(diff < 1e-3, "z {}: the stock differs by {diff} mm2", p.z);
        // The part is inside every stock region handed over, and outside the area.
        assert!(ok(keep.difference(&c.stock)).area() < 1e-3);
        assert!(ok(c.area.intersect(&keep)).area() < 1e-3);
        assert!(ok(ok(stock.difference(&keep)).difference(&c.area)).area() < 1e-3, "z {}: the area is the boundary minus the keep-out", p.z);
        let swept = ok(cleared(&c.path, p.z, R));
        below = if p.fine { ok(below.union(&swept)) } else { swept };
    }
}

#[test]
fn a_part_past_the_stock_outline_is_inside_every_stock_region() {
    let part = wedge();
    let small = rect((-5.0, 50.0), (-5.0, 45.0));
    let mut stocks = Vec::new();
    let mut plan = |area: &Region, p: &PocketParams, s: &Region| -> Result<SteeredOut, GenError> {
        stocks.push((p.bottom_z, s.clone()));
        Ok(SteeredOut { path: (rings(area, s, p.bottom_z, R, 0.0, CLEAR, None)?, true), stops: Vec::new() })
    };
    let _ = ok(adaptive3d_with(&[&part], &small, &small, &params(20.0, 10.0, 2.5), &mut plan));
    assert!(!stocks.is_empty());
    for (z, s) in stocks {
        let keep = ok(keep_out(&[&part], z, 0.0));
        assert!(ok(keep.difference(&s)).area() < 1e-3, "z {z}");
    }
}

#[test]
fn a_failed_fine_pass_is_dropped_with_a_note_and_a_failed_coarse_pass_fails_with_its_z() {
    let (out, _) = run(&wedge(), 20.0, 10.0, 2.5, Some(12.5));
    let out = ok(out);
    assert!(out.passes.iter().all(|p| round(p.z) != 12.5));
    assert!(out.path.notes.iter().any(|n| n.contains("fine level at Z 12.500 was dropped")), "{:?}", out.path.notes);
    let (out, _) = run(&wedge(), 20.0, 10.0, 2.5, Some(0.0));
    let e = out.err().map(|e| e.to_string()).unwrap_or_default();
    assert!(e.contains("coarse level at Z 0.000"), "{e}");
}

#[test]
fn every_link_between_passes_rises_before_it_moves_in_xy() {
    let (out, _) = run(&wedge(), 20.0, 10.0, 2.5, None);
    let out = ok(out);
    for m in out.path.moves.iter().filter(|m| m.kind == MoveKind::Rapid) {
        let xy = (m.to.x - m.from.x).hypot(m.to.y - m.from.y);
        if xy > 1e-9 {
            assert!(m.from.z >= CLEAR - 1e-9 && m.to.z >= CLEAR - 1e-9, "a rapid crosses in XY under the link plane: {m:?}");
        }
    }
    assert!(out.path.is_chained());
}

#[test]
fn two_runs_give_the_same_path() {
    let (a, _) = run(&mushroom(), 22.0, 10.0, 2.5, None);
    let (b, _) = run(&mushroom(), 22.0, 10.0, 2.5, None);
    let (a, b) = (ok(a), ok(b));
    assert_eq!(format!("{:?}", a.path.moves), format!("{:?}", b.path.moves));
}

#[test]
fn a_prismatic_part_posts_no_fine_passes() {
    let (out, _) = run(&block(), 20.0, 10.0, 2.5, None);
    let out = ok(out);
    assert!(out.passes.iter().all(|p| !p.fine), "{:?}", out.passes);
    assert!(out.skipped > 0);
    assert!(out.path.notes.iter().any(|n| n.contains("skipped")));
}

#[test]
fn cancel_between_passes_returns_the_cancel_error() {
    use std::sync::atomic::AtomicBool;
    use std::sync::Arc;
    let flag = Arc::new(AtomicBool::new(true));
    let _scope = crate::cancel::Scope::install(flag);
    let (out, calls) = run(&wedge(), 20.0, 10.0, 2.5, None);
    assert!(matches!(out, Err(GenError::Cancelled)));
    assert!(calls.is_empty());
}

#[test]
fn a_coarse_level_that_stops_short_holds_the_levels_below_off_the_column() {
    let part = wedge();
    let stock = stock_for(&part);
    let island = rect((52.0, 64.0), (12.0, 24.0));
    let mut plan = |area: &Region, p: &PocketParams, s: &Region| -> Result<SteeredOut, GenError> {
        let short = (p.bottom_z - 10.0).abs() < 1e-9;
        let path = rings(area, s, p.bottom_z, R, 0.0, CLEAR, if short { Some(&island) } else { None })?;
        Ok(SteeredOut { path: (path, true), stops: Vec::new() })
    };
    let out = ok(adaptive3d_with(&[&part], &stock, &stock, &params(20.0, 10.0, 2.5), &mut plan));
    assert!(!out.carried.is_empty(), "the level under the miss is named");
    assert!(out.carried.iter().all(|c| round(c.left_at_z) == 10.0 && c.hit_z < 10.0));
    // No cutting move below 10 enters the island's core.
    let core = ok(island.offset(-(R + 0.5)));
    for m in out.path.moves.iter().filter(|m| m.kind == MoveKind::Feed && m.to.z < 9.0) {
        let q = crate::geo2d::Point2::new(m.to.x, m.to.y);
        assert!(!core.contains(q), "a cut under the missed piece at {q:?}");
    }
    // An ideal run names nothing.
    let (out, _) = run(&part, 20.0, 10.0, 2.5, None);
    assert!(ok(out).carried.is_empty());
}

#[test]
fn refusals_by_name() {
    let part = wedge();
    let stock = stock_for(&part);
    let mut plan = |_: &Region, _: &PocketParams, _: &Region| -> Result<SteeredOut, GenError> { Err(GenError::Invalid("unused".into())) };
    let e = adaptive3d_with(&[&part], &stock, &Region::empty(), &params(20.0, 10.0, 2.5), &mut plan).err().map(|e| e.to_string()).unwrap_or_default();
    assert!(e.contains("no stock outline"), "{e}");
    let mut p = params(20.0, 10.0, 2.5);
    p.fine_stepdown = -1.0;
    assert!(adaptive3d_with(&[&part], &stock, &stock, &p, &mut plan).is_err());
}

#[test]
fn a_fine_pass_that_stops_short_is_planned_again_on_what_it_left() {
    use crate::machining2d::SteerStop;
    let part = wedge();
    let stock = stock_for(&part);
    let half = rect((-20.0, 80.0), (20.0, 60.0));
    let mut calls: Vec<(f64, Region)> = Vec::new();
    let mut plan = |area: &Region, p: &PocketParams, s: &Region| -> Result<SteeredOut, GenError> {
        let first = (p.bottom_z - 12.5).abs() < 1e-9 && !calls.iter().any(|(z, _)| (z - 12.5).abs() < 1e-9);
        calls.push((p.bottom_z, s.clone()));
        let path = rings(area, s, p.bottom_z, R, 0.0, CLEAR, if first { Some(&half) } else { None })?;
        let stops = if first { vec![SteerStop::Barren { rest_pct: 50.0 }] } else { Vec::new() };
        Ok(SteeredOut { path: (path, true), stops })
    };
    let out = ok(adaptive3d_with(&[&part], &stock, &stock, &params(20.0, 10.0, 2.5), &mut plan));
    let at: Vec<&Region> = calls.iter().filter(|(z, _)| (z - 12.5).abs() < 1e-9).map(|(_, s)| s).collect();
    assert_eq!(at.len(), 2, "planned again once");
    assert!(at[1].area() < at[0].area(), "the second plan gets only what the first left");
    let p = out.passes.iter().find(|p| round(p.z) == 12.5);
    assert!(p.is_some_and(|p| p.stops.is_empty()), "{p:?}");
}

/// A bar across the stock splits every level in two pieces. The stand-in
/// refuses an area that holds both and plans one that holds one: the
/// coarse level is planned piece by piece and says so.
#[test]
fn a_coarse_level_refused_whole_is_planned_piece_by_piece() {
    use super::fixtures::{rect, stacked, Ring};
    let bar = stacked(&[Ring::new(0.0, (25.0, 35.0), (-5.0, 65.0)), Ring::new(20.0, (25.0, 35.0), (-5.0, 65.0))]);
    let stock = rect((0.0, 60.0), (0.0, 60.0));
    let bodies: [&[Triangle]; 1] = [&bar];
    let mut calls = 0usize;
    let mut plan = |area: &Region, p: &PocketParams, s: &Region| -> Result<SteeredOut, GenError> {
        let spans = area.bounds().is_some_and(|(lo, hi)| lo.x < 20.0 && hi.x > 40.0);
        if spans && p.bottom_z < 15.0 {
            return Err(GenError::Invalid("the stand-in refuses two pieces at once".into()));
        }
        calls += 1;
        let path = rings(area, s, p.bottom_z, 0.5 * p.tool_diameter, p.stock_to_leave, p.clearance_z, None)?;
        Ok(SteeredOut { path: (path, true), stops: Vec::new() })
    };
    let out = ok(adaptive3d_with(&bodies, &stock, &stock, &params(20.0, 10.0, 0.0), &mut plan));
    assert!(out.path.notes.iter().any(|n| n.contains("coarse level at Z 10.000 was planned piece by piece")), "{:?}", out.path.notes);
    // Levels 10 and 0 each in two pieces.
    assert_eq!(calls, 4, "{:?}", out.path.notes);
    // Both sides are cut at Z 0.
    let at0: Vec<f64> = out.path.moves.iter().filter(|m| m.kind == MoveKind::Feed && m.to.z.abs() < 1e-6).map(|m| m.to.x).collect();
    assert!(at0.iter().any(|x| *x < 25.0) && at0.iter().any(|x| *x > 35.0));
    assert!(out.carried.is_empty(), "{:?}", out.carried);
}
