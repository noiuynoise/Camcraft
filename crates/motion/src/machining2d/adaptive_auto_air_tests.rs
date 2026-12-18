//! Pins of "Pass starts at" Auto on the 2D Adaptive operation (#6102,
//! #5568), on the zone plan's fixtures (a 70 x 70 stock about the origin,
//! R = 5, two levels, the default load): an area open past the stock edge
//! (A-D, G) is Outside's plan move for move, with the Auto notes; the
//! closed pocket (F) is the Auto plan to the byte; the narrow mouth (E),
//! whose plan from the air fails, is the Auto plan move for move, after
//! one note. Every plan is read in one run: no golden of a build
//! profile. Ours.

use super::*;
use crate::cl::Toolpath;
use crate::entry::Entry3D;
use crate::geo2d::{Loop, Point2};
use crate::load::DEFAULT_OPTIMAL_LOAD;
use crate::machining2d::pocket_air_seat::AIR_SEEDED;
use crate::machining2d::pocket_started_on;

fn poly(p: &[(f64, f64)]) -> Region {
    let Ok(l) = Loop::new(p.iter().map(|&(x, y)| Point2::new(x, y)).collect()) else { panic!("loop") };
    let Ok(r) = Region::new(vec![l]) else { panic!("region") };
    r
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    poly(&[(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
}

fn stock() -> Region {
    rect(-35.0, -35.0, 35.0, 35.0)
}

/// The zone plan's fixtures (`adaptive::air_zones_tests`) by tag: the
/// area and the stock.
fn fixture(tag: char) -> (Region, Region) {
    let k = 30f64.to_radians().tan();
    match tag {
        'A' => (rect(0.0, -20.0, 35.0, 20.0), stock()),
        'B' => (rect(0.0, -20.0, 48.0, 20.0), stock()),
        'C' => (rect(10.0, 10.0, 35.0, 35.0), stock()),
        'D' => (rect(0.0, -8.0, 42.0, 8.0), poly(&[(-35.0, -35.0), (35.0 - 35.0 * k, -35.0), (35.0 + 35.0 * k, 35.0), (-35.0, 35.0)])),
        'E' => {
            let Ok(narrow) = rect(0.0, -12.0, 24.0, 12.0).union(&rect(23.0, -6.0, 45.0, 6.0)) else { panic!("union") };
            (narrow, stock())
        }
        'F' => (rect(-15.0, -15.0, 15.0, 15.0), stock()),
        _ => {
            let Ok(g) = rect(-48.0, -48.0, 48.0, 48.0).difference(&rect(-15.0, -10.0, 15.0, 10.0)) else { panic!("difference") };
            (g, stock())
        }
    }
}

/// Two levels: z = 5 and z = 0 under a top at 10.
fn params() -> PocketParams {
    PocketParams {
        blend_radius: None,
        tool_diameter: 10.0,
        stepover: 4.0,
        stock_to_leave: 0.0,
        clearance_z: 40.0,
        retract_z: None,
        top_z: 10.0,
        bottom_z: 0.0,
        stepdown: 5.0,
        feed: 1200.0,
        plunge_feed: 300.0,
        climb: true,
        strategy: PocketStrategy::Adaptive,
        entry: Entry3D::Helix,
        helix_radius: 2.0,
        optimal_load: DEFAULT_OPTIMAL_LOAD,
        blend_turns: false,
        links: crate::links::Links::PLANAR,
    }
}

fn side(start: PassStart) -> StartSide {
    StartSide { start, stock: None, around_part: false }
}

/// The operation's Spiral plan under Auto, with the stock outline.
fn auto(region: &Region, stock: &Region) -> Toolpath {
    match adaptive_op_spiral(region, &params(), &[], &CornerRelief::default(), &side(PassStart::Auto), Some(stock)) {
        Ok((t, _)) => t,
        Err(e) => panic!("Auto: {e}"),
    }
}

/// The old Auto plan: no stock outline read.
fn old_auto(region: &Region) -> Toolpath {
    match pocket_started_on(region, &params(), &[], &CornerRelief::default(), &side(PassStart::Auto)) {
        Ok(t) => t,
        Err(e) => panic!("old Auto: {e}"),
    }
}

fn outside(region: &Region, stock: &Region) -> Toolpath {
    let out = StartSide { start: PassStart::Outside, stock: Some(stock.clone()), around_part: false };
    match pocket_started_on(region, &params(), &[], &CornerRelief::default(), &out) {
        Ok(t) => t,
        Err(e) => panic!("Outside: {e}"),
    }
}

fn same_moves(t: &Toolpath, base: &Toolpath, what: &str) {
    assert_eq!(t.moves.len(), base.moves.len(), "{what}: move count");
    assert!(format!("{:?}", t.moves) == format!("{:?}", base.moves), "{what}: moves");
}

/// Auto on an open area is Outside's plan move for move; its notes are
/// Outside's under Auto's words, after the one that says the entry is
/// from the air.
fn auto_is_outside(tag: char) {
    let (region, stock) = fixture(tag);
    let (t, out) = (auto(&region, &stock), outside(&region, &stock));
    same_moves(&t, &out, &format!("{tag}: Auto against Outside"));
    let mut said = vec![format!("adaptive: {AUTO_FROM_AIR}")];
    said.extend(out.notes.iter().map(|n| n.strip_prefix(AIR_SEEDED).map_or_else(|| n.clone(), |rest| format!("{AUTO_AIR_SEEDED}{rest}"))));
    assert_eq!(t.notes, said, "{tag}: notes");
    assert!(!t.notes.iter().any(|n| n.contains("Pass starts at Outside")), "{tag}: {:?}", t.notes);
}

#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn a_slot_ending_on_the_stock_edge_under_auto_is_the_outside_plan() {
    auto_is_outside('A');
}

#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn the_open_bay_under_auto_is_the_outside_plan() {
    auto_is_outside('B');
}

#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn the_corner_notch_under_auto_is_the_outside_plan() {
    auto_is_outside('C');
}

#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn the_30_degree_slot_under_auto_is_the_outside_plan() {
    auto_is_outside('D');
}

#[test]
fn the_area_around_a_boss_under_auto_is_the_outside_plan() {
    auto_is_outside('G');
}

/// A closed pocket has no air side: Auto with the stock outline is the
/// old Auto plan to the byte, notes and all.
#[test]
fn a_closed_pocket_under_auto_is_the_old_auto_plan() {
    let (region, stock) = fixture('F');
    let (t, base) = (auto(&region, &stock), old_auto(&region));
    same_moves(&t, &base, "F");
    assert_eq!(t.notes, base.notes, "F: notes");
}

/// The narrow mouth at the default load has an air side, but no plan
/// from the air holds: the old Auto plan, move for move, after one note
/// that says why (never the rings of Outside).
#[test]
fn the_narrow_mouth_under_auto_keeps_the_old_auto_plan_by_name() {
    let (region, stock) = fixture('E');
    let (t, base) = (auto(&region, &stock), old_auto(&region));
    same_moves(&t, &base, "E");
    let Some((first, rest)) = t.notes.split_first() else { panic!("no note") };
    assert!(first.starts_with(&format!("adaptive: {AUTO_AIR_NOT_USED}")) && first.ends_with("; the Auto order stands"), "{first}");
    assert_eq!(rest, base.notes.as_slice(), "E: the Auto notes after the one");
}

/// Off Auto, round a part's band, or with no stock outline the entry is
/// [`pocket_started_on`], byte for byte.
#[test]
fn every_other_start_is_the_plain_call() {
    let (region, stock) = fixture('F');
    let p = params();
    let plain = |s: &StartSide| match pocket_started_on(&region, &p, &[], &CornerRelief::default(), s) {
        Ok(t) => t,
        Err(e) => panic!("plain: {e}"),
    };
    let band = StartSide { start: PassStart::Auto, stock: None, around_part: true };
    for (s, air) in [(side(PassStart::Inside), Some(&stock)), (band, Some(&stock)), (side(PassStart::Auto), None)] {
        let Ok((t, swept)) = adaptive_op_spiral(&region, &p, &[], &CornerRelief::default(), &s, air) else { panic!("{s:?}") };
        assert_eq!(t, plain(&s), "{s:?}");
        assert!(!swept, "{s:?}: no plan from the air, no zone plan flag");
    }
}

/// Reading, not a pin: per fixture, what the operation's Auto posts (the
/// plan from the air, or the old Auto plan) and its notes on the plan.
#[test]
#[ignore = "reading for #6102: prints each fixture's Auto plan at the operation (about 1 min in release)"]
fn auto_readings() {
    for tag in ['A', 'B', 'C', 'D', 'E', 'F', 'G'] {
        let (region, stock) = fixture(tag);
        let t = auto(&region, &stock);
        let air = t.notes.iter().any(|n| n.contains(AUTO_FROM_AIR));
        println!("{tag}: {} moves, from the air: {air}", t.moves.len());
        for n in t.notes.iter().filter(|n| n.contains("reads at most") || n.contains(AUTO_AIR_NOT_USED) || n.contains("enters from the air at")) {
            println!("  {n}");
        }
    }
}

/// How far the offsets' chords stand inside a true arc (mm): the old
/// Auto plan of the boss (G) reads the same 5 um at its corners.
const OFFSET_CHORD: f64 = 0.005 + 1e-6;

/// The least distance from the centre of a cutting move below `top` to
/// `part` (negative inside it), and the move.
fn clearance(t: &Toolpath, part: &Region, top: f64) -> (f64, usize) {
    let mut worst = (f64::INFINITY, 0);
    for (i, m) in t.moves.iter().enumerate() {
        if m.kind == crate::cl::MoveKind::Rapid || m.from.z.max(m.to.z) >= top {
            continue;
        }
        // Chords 0.1 um inside the arcs: no reading error to speak of.
        for (a, b) in m.chords(1e-4) {
            for k in 0..=8 {
                let f = f64::from(k) / 8.0;
                let q = Point2::new(a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f);
                let d = crate::machining2d::adaptive::boundary_dist(part, q);
                let d = if part.contains(q) { -d } else { d };
                if d < worst.0 {
                    worst = (d, i);
                }
            }
        }
    }
    worst
}

/// With 0.5 mm to leave, the open fixtures are still planned from the
/// air under Auto, but for the 30 deg slot: its centres narrow to 5 mm
/// and the plan from the air leaves most of its stock, so it keeps the
/// old Auto plan by name. No move of any comes nearer the part (the
/// stock less the area) than the tool radius and the leave, less the
/// offsets' own chord tolerance ([`OFFSET_CHORD`]).
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn at_a_leave_the_plan_from_the_air_keeps_off_the_part_grown_by_it() {
    let p = PocketParams { stock_to_leave: 0.5, ..params() };
    for tag in ['A', 'B', 'C', 'D', 'G'] {
        let (region, stock) = fixture(tag);
        let side = side(PassStart::Auto);
        let Ok((t, air)) = adaptive_op_spiral(&region, &p, &[], &CornerRelief::default(), &side, Some(&stock)) else { panic!("{tag}") };
        let kept = t.notes.first().is_some_and(|n| n.starts_with(&format!("adaptive: {AUTO_AIR_NOT_USED}")));
        let aired = t.notes.iter().any(|n| n.contains(AUTO_FROM_AIR));
        assert!(if tag == 'D' { kept && !aired } else { aired }, "{tag}: {:?}", t.notes);
        let Ok(part) = stock.difference(&region) else { panic!("part") };
        let (d, at) = clearance(&t, &part, p.top_z);
        assert!(d >= 0.5 * p.tool_diameter + p.stock_to_leave - OFFSET_CHORD, "{tag}: move {at} stands {d:.6} mm off the part");
        assert!(!air || aired, "{tag}: a zone plan is a plan from the air");
    }
}

/// The catalog's open U pocket (`examples/catalog/2d/adaptive-pocket`):
/// a 6 mm tool, 0.5 mm to leave, Z12 to Z6.5. Auto plans it by zones from
/// the air, its moves keep r + leave off the part, and it comes with the
/// air it sweeps past the stock.
#[test]
fn the_catalog_u_pocket_keeps_off_the_part_grown_by_the_leave() {
    let region = rect(-10.0, -10.0, 30.0, 10.0);
    let stock = rect(-30.0, -20.0, 30.0, 20.0);
    let Ok(part) = stock.difference(&region) else { panic!("part") };
    let p = PocketParams { tool_diameter: 6.0, stock_to_leave: 0.5, top_z: 12.0, bottom_z: 6.5, stepdown: 3.0, clearance_z: 27.0, helix_radius: 1.0, ..params() };
    let Ok((t, air)) = adaptive_op_spiral(&region, &p, &[], &CornerRelief::default(), &side(PassStart::Auto), Some(&stock)) else { panic!("plan") };
    assert!(t.notes.iter().any(|n| n.starts_with(AUTO_AIR_SEEDED)), "{:?}", t.notes);
    let (d, at) = clearance(&t, &part, p.top_z);
    assert!(d >= 3.5 - OFFSET_CHORD, "move {at} stands {d:.6} mm off the part");
    assert!(air, "a zone plan comes flagged as from the air");
}

#[path = "adaptive_auto_air_margin_tests.rs"]
mod margin;
