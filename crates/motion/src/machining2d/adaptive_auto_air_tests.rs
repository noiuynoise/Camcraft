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
fn a_slot_ending_on_the_stock_edge_under_auto_is_the_outside_plan() {
    auto_is_outside('A');
}

#[test]
fn the_open_bay_under_auto_is_the_outside_plan() {
    auto_is_outside('B');
}

#[test]
fn the_corner_notch_under_auto_is_the_outside_plan() {
    auto_is_outside('C');
}

#[test]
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

/// The margin round a part (#6102): a 95.25 x 63.5 stock about a
/// 88.9 x 50.8 part, so a ring 3.175 mm wide in X and 6.35 mm in Y, open
/// to the air on all four sides, and a 4 mm through hole in the part (a
/// closed piece of the area the tool cannot enter). Every piece of it
/// inside the stock is narrower than the 10 mm tool.
fn margin() -> (Region, Region, Region) {
    let stock = rect(-3.175, -6.35, 92.075, 57.15);
    let part = rect(0.0, 0.0, 88.9, 50.8);
    let hole = rect(40.0, 20.0, 44.0, 24.0);
    let Ok(area) = stock.difference(&part).and_then(|a| a.union(&hole)) else { panic!("area") };
    (area, stock, part)
}

/// The margin planned under `start` (the outline as `generate` hands it:
/// `side.stock` under Outside, `air_stock` under Auto), at Z0 from a top
/// at Z10, by 5 mm.
fn margin_plan(start: PassStart, p: &PocketParams) -> Result<WithAir, GenError> {
    let (area, stock, _) = margin();
    let (side, air) = match start {
        PassStart::Auto => (side(PassStart::Auto), Some(&stock)),
        _ => (StartSide { start, stock: Some(stock.clone()), around_part: false }, None),
    };
    adaptive_op_spiral(&area, p, &[], &CornerRelief::default(), &side, air)
}

/// Pins 1 and 2: the margin, narrower than the tool inside the stock, is
/// planned from the air under Outside and under Auto, with no stock and
/// with 0.5 mm to leave: every cutting move keeps r + leave off the part
/// (measured on the part's own polygon, not on the planner's areas), and
/// the plan is flagged as from the air for the verdicts.
#[test]
fn the_margin_round_a_part_narrower_than_the_tool_is_planned_from_the_air() {
    let (_, _, part) = margin();
    for (start, leave) in [(PassStart::Outside, 0.0), (PassStart::Auto, 0.0), (PassStart::Outside, 0.5), (PassStart::Auto, 0.5)] {
        let p = PocketParams { stock_to_leave: leave, ..params() };
        let (t, air) = match margin_plan(start, &p) {
            Ok(planned) => planned,
            Err(e) => panic!("{start:?} at {leave}: {e}"),
        };
        assert!(air, "{start:?} at {leave}: a zone plan from the air, notes {:?}", t.notes);
        assert!(t.moves.iter().any(|m| m.kind != crate::cl::MoveKind::Rapid && m.to.z < p.top_z), "{start:?} at {leave}: no cut");
        let (d, at) = clearance(&t, &part, p.top_z);
        assert!(d >= 0.5 * p.tool_diameter + p.stock_to_leave - OFFSET_CHORD, "{start:?} at {leave}: move {at} stands {d:.6} mm off the part");
        if start == PassStart::Auto {
            assert!(t.notes.first().is_some_and(|n| n.contains(AUTO_FROM_AIR)), "{:?}", t.notes);
            assert!(t.notes.iter().any(|n| n.starts_with(AUTO_AIR_SEEDED)), "{:?}", t.notes);
        } else {
            assert!(t.notes.iter().any(|n| n.starts_with(AIR_SEEDED)), "{:?}", t.notes);
        }
    }
}

/// Pin 3: a closed pocket narrower than the tool (8 mm in a 70 mm stock)
/// is still refused, under Auto, Outside and Inside, by a message that
/// names the level and the widest piece against the tool.
#[test]
fn a_closed_pocket_narrower_than_the_tool_is_refused_with_its_width() {
    let (stock, area) = (stock(), rect(-4.0, -4.0, 4.0, 4.0));
    let outside = StartSide { start: PassStart::Outside, stock: Some(stock.clone()), around_part: false };
    for (s, air) in [(side(PassStart::Auto), Some(&stock)), (outside, None), (side(PassStart::Inside), Some(&stock))] {
        let e = match adaptive_op_spiral(&area, &params(), &[], &CornerRelief::default(), &s, air) {
            Ok((t, _)) => panic!("{s:?}: planned {} moves", t.moves.len()),
            Err(e) => e.to_string(),
        };
        assert!(e.contains("pocket is narrower than the tool: the widest piece at Z0.000 is 8.000 mm, narrower than the 10.000 mm tool"), "{s:?}: {e}");
    }
    // With stock to leave, the width the tool needs: a 10.5 mm pocket.
    let (wide, p) = (rect(-5.25, -5.25, 5.25, 5.25), PocketParams { stock_to_leave: 0.5, ..params() });
    let e = match adaptive_op_spiral(&wide, &p, &[], &CornerRelief::default(), &side(PassStart::Auto), Some(&stock)) {
        Ok((t, _)) => panic!("planned {} moves", t.moves.len()),
        Err(e) => e.to_string(),
    };
    assert!(e.contains("the widest piece at Z0.000 is 10.500 mm, narrower than the 11.000 mm the 10.000 mm tool needs with 0.500 mm left on each wall"), "{e}");
}

/// The refusal of a margin under Inside (no plan from the air) names the
/// widest piece: the 6.35 mm of its Y sides.
#[test]
fn the_margin_under_inside_is_refused_with_its_widest_piece() {
    let e = match margin_plan(PassStart::Inside, &params()) {
        Ok((t, _)) => panic!("planned {} moves", t.moves.len()),
        Err(e) => e.to_string(),
    };
    assert!(e.contains("the widest piece at Z0.000 is 6.350 mm, narrower than the 10.000 mm tool"), "{e}");
}

/// Pin 4: with the air of the margin's plan read
/// (`zone_verify_region`), the part's walls (inside the stock, beside the
/// open edge) stay walls: a cutter 0.1 mm past one is not inside the
/// region the verdicts read, while the air past the stock edge is.
#[test]
fn a_wall_beside_the_open_edge_stays_a_wall_in_the_verified_region() {
    let (area, stock, _) = margin();
    let r = 5.0;
    let Ok(verified) = crate::machining2d::zone_verify_region(area, Some(&stock), true, r, 0.0) else { panic!("verify region") };
    // The cutter's disc must lie in the verified region (law (b) at the
    // gouge tolerance): its centre at least r from its boundary.
    let room = |c: Point2| if verified.contains(c) { crate::machining2d::adaptive::boundary_dist(&verified, c) } else { -1.0 };
    let tol = 0.01;
    // 0.1 mm past the part's walls: -Y side, +Y side, -X end, +X end,
    // each beside the stock edge 3.175 or 6.35 mm away.
    for (what, c) in [
        ("wall y=0", Point2::new(44.0, -r + 0.1)),
        ("wall y=50.8", Point2::new(44.0, 50.8 + r - 0.1)),
        ("wall x=0", Point2::new(-r + 0.1, 25.0)),
        ("wall x=88.9", Point2::new(88.9 + r - 0.1, 25.0)),
    ] {
        assert!(room(c) < r - tol, "{what}: a cutter 0.1 mm past the wall reads clear ({:.4})", room(c));
    }
    // The same cutters a hair outside r of the wall stand clear in the air.
    for (what, c) in [("wall y=0", Point2::new(44.0, -r - 0.01)), ("wall x=0", Point2::new(-r - 0.01, 25.0))] {
        assert!(room(c) >= r - tol, "{what}: a legal cutter reads as a gouge ({:.4})", room(c));
    }
}


/// A round through hole of `d` mm about (`x`, `y`): 64 chords about the
/// circle, so its inscribed circle is the hole's own.
fn circle(x: f64, y: f64, d: f64) -> Region {
    let rc = 0.5 * d / (std::f64::consts::PI / 64.0).cos();
    let pts: Vec<(f64, f64)> = (0..64)
        .map(|k| {
            let a = f64::from(k) * std::f64::consts::TAU / 64.0;
            (x + rc * a.cos(), y + rc * a.sin())
        })
        .collect();
    poly(&pts)
}

/// The three through holes of the user case (#6102), each (x, y, d).
const THROATS: [(f64, f64, f64); 3] = [(20.0, 25.4, 5.105), (40.0, 25.4, 5.105), (60.0, 25.4, 4.76)];

/// The user case (#6102), synthetic: the 88.9 x 50.8 part, its stock
/// grown 3.175 mm in X and 6.35 mm in Y, cut at Z0 (the part's bottom).
/// The area there is the stock less the part's silhouette (the margin
/// ring, open to the air on all four sides) and the part's three through
/// holes as closed pieces, each narrower than the 10 mm tool. The area,
/// the stock, and the material the cutter must keep off (the stock less
/// the area: the part with its throat walls).
fn user_case() -> (Region, Region, Region) {
    let stock = rect(-3.175, -6.35, 92.075, 57.15);
    let Ok(mut area) = stock.difference(&rect(0.0, 0.0, 88.9, 50.8)) else { panic!("ring") };
    for (x, y, d) in THROATS {
        let Ok(a) = area.union(&circle(x, y, d)) else { panic!("throat") };
        area = a;
    }
    let Ok(keep) = stock.difference(&area) else { panic!("part") };
    (area, stock, keep)
}

/// The user case planned under `start`, at `leave`.
fn user_plan(start: PassStart, leave: f64) -> (Toolpath, bool) {
    let (area, stock, _) = user_case();
    let (side, air) = match start {
        PassStart::Auto => (side(PassStart::Auto), Some(&stock)),
        _ => (StartSide { start, stock: Some(stock.clone()), around_part: false }, None),
    };
    let p = PocketParams { stock_to_leave: leave, ..params() };
    match adaptive_op_spiral(&area, &p, &[], &CornerRelief::default(), &side, air) {
        Ok(planned) => planned,
        Err(e) => panic!("{start:?} at {leave}: {e}"),
    }
}

/// The user case (#6102) under Outside and under Auto: the ring is
/// planned from the air, and the three throats, which no cutter position
/// reaches, are each named as left uncut, with the floor level, the
/// throat's width and the tool's; nothing else is named. No cutting move
/// comes nearer than r + leave to the part polygon or a throat wall.
#[test]
fn the_user_case_plans_the_ring_and_names_each_throat_left_uncut() {
    let (_, _, keep) = user_case();
    for (start, leave) in [(PassStart::Outside, 0.0), (PassStart::Auto, 0.0), (PassStart::Outside, 0.5)] {
        let (t, air) = user_plan(start, leave);
        assert!(air, "{start:?} at {leave}: a zone plan from the air, notes {:?}", t.notes);
        assert!(t.moves.iter().any(|m| m.kind != crate::cl::MoveKind::Rapid && m.to.z < params().top_z), "{start:?}: no cut");
        let left = crate::machining2d::left_uncut_pieces(&t.notes);
        assert_eq!(left.len(), 3, "{start:?} at {leave}: {:?}", t.notes);
        assert_eq!(t.notes.iter().filter(|n| n.contains(crate::machining2d::LEFT_UNCUT)).count(), 3, "{:?}", t.notes);
        let narrower = if leave > 0.0 { "narrower than the 11.000 mm the tool needs with 0.500 mm left on each wall" } else { "narrower than the tool" };
        assert!(t.notes.iter().filter(|n| n.contains(crate::machining2d::LEFT_UNCUT)).all(|n| n.contains(narrower) && n.contains("no legal cutter position of the zone plan reaches it, so the operation is incomplete there")), "{:?}", t.notes);
        for ((x, y, d), piece) in THROATS.iter().zip(&left) {
            assert!((piece.x - x).abs() < 1e-3 && (piece.y - y).abs() < 1e-3 && piece.z == 0.0, "{start:?}: {piece:?}");
            let Some(w) = piece.width else { panic!("{piece:?}: no width") };
            assert!((w - d).abs() < 2e-3, "{piece:?}: width against {d}");
            assert!(piece.tool == 10.0 && piece.leave == leave, "{piece:?}");
        }
        let p = PocketParams { stock_to_leave: leave, ..params() };
        let (dist, at) = clearance(&t, &keep, p.top_z);
        assert!(dist >= 0.5 * p.tool_diameter + leave - OFFSET_CHORD, "{start:?} at {leave}: move {at} stands {dist:.6} mm off the part");
    }
}

/// The margin's 4 mm hole (a closed piece no cutter reaches) is named
/// once; an area whose every piece is cut (the open fixtures) names none.
#[test]
fn only_a_piece_no_cutter_reaches_is_named_left_uncut() {
    let Ok((t, _)) = margin_plan(PassStart::Outside, &params()) else { panic!("margin") };
    let left = crate::machining2d::left_uncut_pieces(&t.notes);
    assert_eq!(left.len(), 1, "{:?}", t.notes);
    let piece = left[0];
    assert!(piece.x == 42.0 && piece.y == 22.0 && piece.z == 0.0 && piece.tool == 10.0, "{piece:?}");
    assert!(piece.width.is_some_and(|w| (w - 4.0).abs() < 1e-3), "{piece:?}");
    for tag in ['A', 'C', 'G'] {
        let (region, stock) = fixture(tag);
        let t = outside(&region, &stock);
        assert!(crate::machining2d::left_uncut_pieces(&t.notes).is_empty(), "{tag}: {:?}", t.notes);
    }
}
