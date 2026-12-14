//! #6102: a 2D Adaptive zone plan from the air leaves the operation's
//! region past its open edge, into the air beyond the stock. Law (b)
//! (Area mode) reads every region edge as a wall, so a zone plan is
//! verified against the region joined with the band it can sweep past the
//! stock (`machining2d::zone_verify_region`: the stock-edge window of the zone plan,
//! less the stock outline; inputs only). These pins hold, on the
//! open U pocket of `examples/catalog/2d/adaptive-pocket` (6 mm tool,
//! 0.5 mm stock to leave):
//!
//! - the added band lies outside the stock only (inside it the region
//!   keeps every wall); with the stock larger than the region on every
//!   side, or with no outline, or with the air off, the region is
//!   unchanged;
//! - under Auto and under Outside the Spiral zone plan verifies clean
//!   against that region, and against the bare region its open edge
//!   convicts it (why the air is read);
//! - a move 0.1 mm past a wall is still a gouge with the air read;
//! - the user case of #6102 (a block part cut at its bottom, three
//!   through holes narrower than the tool) generates the margin ring
//!   from the air and carries one advisory `AreaLeftUncut` warning for
//!   each hole: the warning says no legal cutter position reaches it, so the operation is incomplete there;
//! - a 2 mm band of stock on every side of a part (plan A4), far narrower
//!   than the 10 mm tool, generates from the air and verifies with no
//!   warning that blocks the post.
//!
//! Gate map: covers motion::machining2d (adaptive_auto_air, pocket_air_seat,
//! pocket_over), sim::verify (law (b), Area mode).
//! Provenance: our own regression of the verify finding on the catalog
//! case; no vendor material consulted.

mod area_support;
mod common;

use camcraft_app::cl::{Move, MoveKind, Toolpath};
use camcraft_app::geo2d::{Loop, Point2, Region};
use camcraft_app::geometry::Point3;
use camcraft_app::machining2d::{
    AdaptiveTrochParams, CornerRelief, PassStart, PocketParams, PocketStrategy, StartSide, adaptive_op_spiral, adaptive_op_trochoidal, zone_verify_region,
};
use camcraft_app::machining3d::Entry3D;
use camcraft_app::verify::{Mode, ToolGeom, VerifyContext, Warning, verify};

/// The gouge verdict tolerance (`GOUGE_TOL`).
const TOL: f64 = 0.01;
const R: f64 = 3.0;
const LEAVE: f64 = 0.5;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let pts = vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)];
    Region::new(vec![Loop::new(pts).expect("loop")]).expect("region")
}

/// The catalog case's floor: open at the stock edge X30.
fn pocket() -> Region {
    rect(-10.0, -10.0, 30.0, 10.0)
}

/// Its 60 x 40 stock, centred.
fn stock() -> Region {
    rect(-30.0, -20.0, 30.0, 20.0)
}

/// The catalog case's roughing: Z12 down to Z6.5 by 3 mm, the default load.
fn params() -> PocketParams {
    PocketParams {
        blend_radius: None,
        tool_diameter: 2.0 * R,
        stepover: 3.0,
        stock_to_leave: LEAVE,
        clearance_z: 27.0,
        retract_z: None,
        top_z: 12.0,
        bottom_z: 6.5,
        stepdown: 3.0,
        feed: 800.0,
        plunge_feed: 200.0,
        climb: true,
        strategy: PocketStrategy::Adaptive,
        entry: Entry3D::Helix,
        helix_radius: 1.0,
        optimal_load: camcraft_app::load::DEFAULT_OPTIMAL_LOAD,
        blend_turns: false,
        links: camcraft_app::links::Links::PLANAR,
    }
}

fn tool() -> ToolGeom {
    ToolGeom { radius: R, nose_radius: 0.0, flute_len: 30.0, shank_radius: R, shank_len: 40.0, holder_radius: 20.0, holder_len: 60.0 }
}

/// The context `generate` hands law (b) for the op, with `region` read.
fn gouges(path: &Toolpath, region: &Region) -> Vec<usize> {
    let (tool, stock) = (tool(), stock());
    let cx = VerifyContext {
        region,
        stock: Some(&stock),
        model: None,
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: 12.0,
        clearance_z: 27.0,
        stock_to_leave: LEAVE,
        gouge_tol: TOL,
        z_tol: 1e-6,
        ..Default::default()
    };
    verify(path, &cx).into_iter().filter_map(|w| if let Warning::Gouge { at } = w { Some(at) } else { None }).collect()
}

/// The Spiral plan under `start`, and the region the verdicts read for it,
/// built the way `generate` builds it (the outline is `side.stock` for an
/// explicit start, `air_stock` under Auto).
fn spiral(start: PassStart) -> (Toolpath, Region) {
    let (side, air_stock) = match start {
        PassStart::Auto => (StartSide::from(PassStart::Auto), Some(stock())),
        _ => (StartSide { start, stock: Some(stock()), around_part: false }, None),
    };
    let (path, air) = adaptive_op_spiral(&pocket(), &params(), &[], &CornerRelief::default(), &side, air_stock.as_ref()).expect("plans");
    assert!(air, "{start:?}: a zone plan from the air, notes {:?}", path.notes);
    let outline = side.stock.as_ref().or(air_stock.as_ref());
    (path, zone_verify_region(pocket(), outline, air, R, LEAVE).expect("verify region"))
}

/// The area (mm2) where `a` and `b` differ.
fn differ(a: &Region, b: &Region) -> f64 {
    a.difference(b).expect("difference").area().abs() + b.difference(a).expect("difference").area().abs()
}

#[test]
fn the_band_lies_outside_the_stock_and_every_wall_inside_it_stays() {
    for start in [PassStart::Auto, PassStart::Outside] {
        let (_, verified) = spiral(start);
        // Inside the stock the verified region is the pocket, no more.
        let inside = verified.intersect(&stock()).expect("intersect");
        let pocket_in = pocket().intersect(&stock()).expect("intersect");
        assert!(differ(&inside, &pocket_in) < 1e-6, "{start:?}: the region changes inside the stock");
        // The open edge is opened: the band reaches past the stock edge.
        assert!(verified.area() > pocket().area() + 1.0, "{start:?}: no air band added");
    }
}

#[test]
fn the_zone_plan_verifies_against_the_air_under_auto_and_outside() {
    for start in [PassStart::Auto, PassStart::Outside] {
        let (path, verified) = spiral(start);
        assert_eq!(gouges(&path, &verified), Vec::<usize>::new(), "{start:?}: gouges with the air read");
        assert!(!gouges(&path, &pocket()).is_empty(), "{start:?}: the bare region's open edge reads as a wall");
    }
}

/// With the air read, a move 0.1 mm past a wall is still a gouge: the
/// pocket's side walls and back wall (the stock lies 20 mm and 40 mm out,
/// so the walls are interior), and the wall's end at the stock edge.
#[test]
fn a_move_past_a_wall_is_still_a_gouge_with_the_air_read() {
    let (path, verified) = spiral(PassStart::Auto);
    let cases = [
        ("side wall +y", (0.0, 0.0), (0.0, 10.1)),
        ("side wall -y", (0.0, 0.0), (0.0, -10.1)),
        ("back wall", (0.0, 0.0), (-10.1, 0.0)),
        ("side wall near the stock edge", (20.0, 0.0), (29.0, 10.1)),
    ];
    for (what, a, b) in cases {
        let mut bad = path.clone();
        let (from, to) = (Point3::new(a.0, a.1, 9.0), Point3::new(b.0, b.1, 9.0));
        bad.moves.push(Move::new(MoveKind::Feed, from, to, Some(800.0)));
        let at = bad.moves.len() - 1;
        assert!(gouges(&bad, &verified).contains(&at), "{what}: not convicted");
    }
}

#[test]
fn the_region_is_unchanged_without_air_or_outline_or_with_the_stock_all_round() {
    let region = pocket();
    // Air off, and air on with no outline.
    let off = zone_verify_region(region.clone(), Some(&stock()), false, R, LEAVE).expect("region");
    assert!(differ(&off, &region) < 1e-9, "air off changes the region");
    let none = zone_verify_region(region.clone(), None, true, R, LEAVE).expect("region");
    assert!(differ(&none, &region) < 1e-9, "no outline changes the region");
    // The stock larger than the region on every side, by more than the reach.
    let big = rect(-200.0, -200.0, 200.0, 200.0);
    let all = zone_verify_region(region.clone(), Some(&big), true, R, LEAVE).expect("region");
    assert!(differ(&all, &region) < 1e-9, "a stock all round changes the region");
}

/// The Trochoidal zone plan of the same pocket under Auto comes with its
/// air and verifies against it.
#[test]
#[ignore = "heavy lane: app heavy: adaptive_air_verify (the Trochoidal zone plan of the catalog pocket)"]
fn the_trochoidal_zone_plan_verifies_against_the_air() {
    let auto = StartSide::from(PassStart::Auto);
    let (path, air) = adaptive_op_trochoidal(&pocket(), &params(), &AdaptiveTrochParams::default(), &auto, Some(&stock())).expect("plans");
    assert!(air, "no zone plan from the air: {:?}", path.notes);
    let verified = zone_verify_region(pocket(), Some(&stock()), air, R, LEAVE).expect("region");
    assert_eq!(gouges(&path, &verified), Vec::<usize>::new(), "gouges with the air read");
}

/// The margin round a part (#6102): a 95.25 x 63.5 stock about a
/// 88.9 x 50.8 part, a ring 3.175 mm wide in X and 6.35 mm in Y, open to
/// the air all round, narrower than the 10 mm tool inside the stock.
fn margin() -> (Region, Region) {
    let stock = rect(-3.175, -6.35, 92.075, 57.15);
    let area = stock.difference(&rect(0.0, 0.0, 88.9, 50.8)).expect("area");
    (area, stock)
}

/// Law (b) on the margin's plan: a 10 mm tool, no leave, Z10 to Z0.
fn margin_gouges(path: &Toolpath, region: &Region, stock: &Region) -> Vec<usize> {
    let tool = ToolGeom { radius: 5.0, nose_radius: 0.0, flute_len: 30.0, shank_radius: 5.0, shank_len: 40.0, holder_radius: 20.0, holder_len: 60.0 };
    let cx = VerifyContext {
        region,
        stock: Some(stock),
        model: None,
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: 10.0,
        clearance_z: 40.0,
        stock_to_leave: 0.0,
        gouge_tol: TOL,
        z_tol: 1e-6,
        ..Default::default()
    };
    verify(path, &cx).into_iter().filter_map(|w| if let Warning::Gouge { at } = w { Some(at) } else { None }).collect()
}

/// The margin, refused before as narrower than the tool, is planned from
/// the air under Auto and Outside, and verifies clean against the region
/// joined with its air; a move 0.1 mm past the part's wall (inside the
/// stock, beside the open edge) is still a gouge.
#[test]
fn the_margin_round_a_part_verifies_against_its_air_and_its_walls_stay() {
    let (area, stock) = margin();
    let p = PocketParams {
        tool_diameter: 10.0,
        stock_to_leave: 0.0,
        top_z: 10.0,
        bottom_z: 0.0,
        stepdown: 5.0,
        clearance_z: 40.0,
        helix_radius: 2.0,
        ..params()
    };
    for start in [PassStart::Auto, PassStart::Outside] {
        let (side, air_stock) = match start {
            PassStart::Auto => (StartSide::from(PassStart::Auto), Some(stock.clone())),
            _ => (StartSide { start, stock: Some(stock.clone()), around_part: false }, None),
        };
        let (path, air) = adaptive_op_spiral(&area, &p, &[], &CornerRelief::default(), &side, air_stock.as_ref()).expect("plans");
        assert!(air, "{start:?}: a zone plan from the air, notes {:?}", path.notes);
        let verified = zone_verify_region(area.clone(), Some(&stock), air, 5.0, 0.0).expect("verify region");
        assert_eq!(margin_gouges(&path, &verified, &stock), Vec::<usize>::new(), "{start:?}: gouges with the air read");
        for (what, a, b) in [("wall y=0", (44.0, -10.0), (44.0, -4.9)), ("wall x=88.9", (95.0, 25.0), (93.8, 25.0))] {
            let mut bad = path.clone();
            bad.moves.push(Move::new(MoveKind::Feed, Point3::new(a.0, a.1, 2.0), Point3::new(b.0, b.1, 2.0), Some(800.0)));
            let at = bad.moves.len() - 1;
            assert!(margin_gouges(&bad, &verified, &stock).contains(&at), "{start:?} {what}: a move 0.1 mm past the wall is not convicted");
        }
    }
}

/// The user case (#6102), synthetic: an 88.9 x 50.8 x 10 block part
/// centred on the origin with three through holes (5.105, 5.105 and
/// 4.76 mm) along its middle, one at the centre of each third, in a stock 3.175 mm larger in X and
/// 6.35 mm in Y. Each hole is a 64-gon about its circle, so its inscribed
/// circle is the hole's own. Three plate cells share the block's walls.
const HOLES: [(f64, f64); 3] = [(-88.9 / 3.0, 5.105), (0.0, 5.105), (88.9 / 3.0, 4.76)];

fn holed_block() -> camcraft_app::geometry::Mesh {
    use common::solid_part::{circle, plate_cell, walls};
    let (hx, hy, third) = (44.45, 25.4, 88.9 / 3.0);
    let xs = [-hx, -hx + third, -hx + 2.0 * third, hx];
    let outline = vec![(xs[0], -hy), (xs[1], -hy), (xs[2], -hy), (xs[3], -hy), (xs[3], hy), (xs[2], hy), (xs[1], hy), (xs[0], hy)];
    let mut f = Vec::new();
    walls(&outline, 0.0, 10.0, true, &mut f);
    for (k, (x, d)) in HOLES.iter().enumerate() {
        let cell = common::solid_part::rect(xs[k], -hy, xs[k + 1], hy);
        let hole = circle((*x, 0.0), 0.5 * d / (std::f64::consts::PI / 64.0).cos(), 64);
        plate_cell(&cell, Some((&hole, 0.0)), 0.0, 10.0, &mut f);
    }
    camcraft_app::geometry::Mesh::from_facets(f)
}

/// The block in its stock, with the 10 mm tool; the whole model is the
/// source, so the area at Z0 is the stock less the part: the margin ring
/// and the three holes.
fn holed_world() -> flecs_ecs::prelude::World {
    use area_support::{ImportModel, StockShape};
    let import = ImportModel::from_mesh("part", holed_block());
    let world = area_support::world_with(Some(import), 0.0, 10.0);
    let mut h = area_support::History::default();
    let loc = camcraft_app::schema::Location { pos: Point3::new(0.0, 0.0, 0.0), ..Default::default() };
    h.execute(&world, area_support::SetStock::new(&world, StockShape::Box { dx: 95.25, dy: 63.5, dz: 10.0 }, loc).expect("stock"));
    world
}

/// The user case as an operation: 2D Adaptive Spiral over the whole
/// model, Z10 to Z0 by 5 mm, under `start`: the ring is cut, and each
/// hole is one advisory warning that names its place, Z, width and the
/// tool and says no legal cutter position of the zone plan reaches it, so the operation is incomplete there.
#[test]
fn the_user_case_op_cuts_the_ring_and_warns_of_each_hole_left_uncut() {
    use area_support::{OpParams, OpType, SrcRef, operation};
    let world = holed_world();
    for start in [PassStart::Outside, PassStart::Auto] {
        let mut p = operation::retype_params(&area_support::pocket(10.0, 0.0), OpType::Adaptive2D as usize);
        if let OpParams::Adaptive2D { top_z, bottom_z, stepdown, pass_start, .. } = &mut p {
            *top_z = area_support::Height::fixed(10.0);
            *bottom_z = area_support::Height::fixed(0.0);
            *stepdown = 5.0;
            *pass_start = start;
        }
        let o = area_support::op(SrcRef::Entity("part".into()), p, Default::default());
        let (path, warnings) = operation::generate(&world, &o, "").unwrap_or_else(|e| panic!("{start:?}: {e}"));
        assert!(path.moves.iter().any(|m| m.kind == MoveKind::Feed && m.to.z < 10.0), "{start:?}: the ring is cut");
        let left: Vec<&Warning> = warnings.iter().filter(|w| matches!(w, Warning::AreaLeftUncut { .. })).collect();
        assert_eq!(left.len(), 3, "{start:?}: {warnings:?}\nnotes {:?}", path.notes);
        for (w, (x, d)) in left.iter().zip(HOLES) {
            let Warning::AreaLeftUncut { x_mm, y_mm, z_mm, width_mm, tool_mm, leave_mm, .. } = **w else { unreachable!() };
            assert!((x_mm - x).abs() < 1e-3 && y_mm.abs() < 1e-3 && z_mm.abs() < 1e-9, "{start:?}: {w:?}");
            assert!(width_mm.is_some_and(|got| (got - d).abs() < 2e-3), "{start:?}: {w:?} against {d}");
            assert!((tool_mm - 10.0).abs() < 1e-9 && leave_mm == 0.0, "{w:?}");
            assert!(!w.blocks_post(), "{w:?}: advisory");
            let text = w.to_string();
            assert!(text.contains(&format!("at Z0.000 is {d:.3} mm wide, narrower than the 10.000 mm tool; no legal cutter position of the zone plan reaches it, so the operation is incomplete there")), "{text}");
        }
    }
}

/// Plan A4: a 40 x 30 x 10 block in a stock 2 mm larger on every side, a
/// 10 mm tool: the band, far narrower than the tool, is cut from the air
/// beside it, the cutter keeps its radius off the part, and nothing blocks
/// the post.
#[test]
fn a_2_mm_band_round_a_part_generates_and_verifies_with_nothing_blocking() {
    use area_support::{ImportModel, OpParams, OpType, SrcRef, StockShape, operation};
    use common::solid_part::{plate_cell, walls};
    let (hx, hy) = (20.0, 15.0);
    let mut f = Vec::new();
    let outline = common::solid_part::rect(-hx, -hy, hx, hy);
    walls(&outline, 0.0, 10.0, true, &mut f);
    plate_cell(&outline, None, 0.0, 10.0, &mut f);
    let world = area_support::world_with(Some(ImportModel::from_mesh("part", camcraft_app::geometry::Mesh::from_facets(f))), 0.0, 10.0);
    let mut h = area_support::History::default();
    let loc = camcraft_app::schema::Location { pos: Point3::new(0.0, 0.0, 0.0), ..Default::default() };
    h.execute(&world, area_support::SetStock::new(&world, StockShape::Box { dx: 44.0, dy: 34.0, dz: 10.0 }, loc).expect("stock"));
    for start in [PassStart::Outside, PassStart::Auto] {
        let mut p = operation::retype_params(&area_support::pocket(10.0, 0.0), OpType::Adaptive2D as usize);
        if let OpParams::Adaptive2D { top_z, bottom_z, stepdown, pass_start, .. } = &mut p {
            *top_z = area_support::Height::fixed(10.0);
            *bottom_z = area_support::Height::fixed(0.0);
            *stepdown = 5.0;
            *pass_start = start;
        }
        let o = area_support::op(SrcRef::Entity("part".into()), p, Default::default());
        let (path, warnings) = operation::generate(&world, &o, "").unwrap_or_else(|e| panic!("{start:?}: {e}"));
        let blocking: Vec<&Warning> = warnings.iter().filter(|w| w.blocks_post()).collect();
        assert!(blocking.is_empty(), "{start:?}: {blocking:?}\nnotes {:?}", path.notes);
        assert!(path.notes.iter().any(|n| n.contains("the zone plan enters from the air at")), "{start:?}: {:?}", path.notes);
        // Every move below the top keeps the 5 mm cutter off the part, and
        // each side is cut on its wall.
        let mut near = [f64::INFINITY; 4];
        for m in path.moves.iter().filter(|m| m.kind != MoveKind::Rapid && m.from.z.max(m.to.z) < 10.0 - 1e-6) {
            for (a, b) in m.chords(1e-4) {
                for q in [a, b, Point2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y))] {
                    let d = (q.x.abs() - hx).max(0.0).hypot((q.y.abs() - hy).max(0.0));
                    assert!(d >= 5.0 - 5e-3, "{start:?}: {d:.5} mm off the part at {q:?}");
                    for (n, (off, along)) in near.iter_mut().zip([(-q.x - hx, q.y.abs() < 5.0), (q.x - hx, q.y.abs() < 5.0), (-q.y - hy, q.x.abs() < 5.0), (q.y - hy, q.x.abs() < 5.0)]) {
                        if along && off > 0.0 {
                            *n = n.min(off);
                        }
                    }
                }
            }
        }
        assert!(near.iter().all(|n| *n < 5.03), "{start:?}: a side is not cut to its wall: {near:?}");
    }
}
