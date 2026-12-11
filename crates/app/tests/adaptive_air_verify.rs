//! #6102: a 2D Adaptive zone plan from the air leaves the operation's
//! region past its open edge, into the air beyond the stock. Law (b)
//! (Area mode) reads every region edge as a wall, so the plan is
//! verified against the region joined with the air its moves sweep past
//! the stock (`machining2d::WithAir`). These pins hold, on the open
//! U pocket of `examples/catalog/2d/adaptive-pocket` (6 mm tool,
//! 0.5 mm stock to leave):
//!
//! - the swept air lies outside the stock only (inside it the region
//!   keeps every wall);
//! - under Auto and under Outside the Spiral zone plan verifies clean
//!   against that region, and against the bare region its open edge
//!   convicts it (why the air is read);
//! - a move pushed into a real wall is still a gouge with the air read.
//!
//! Gate map: covers motion::machining2d (adaptive_auto_air, pocket_air_seat,
//! pocket_over), sim::verify (law (b), Area mode).
//! Provenance: our own regression of the verify finding on the catalog
//! case; no vendor material consulted.

use camcraft_app::cl::{Move, MoveKind, Toolpath};
use camcraft_app::geo2d::{Loop, Point2, Region};
use camcraft_app::geometry::Point3;
use camcraft_app::machining2d::{
    AdaptiveTrochParams, CornerRelief, PassStart, PocketParams, PocketStrategy, StartSide, adaptive_op_spiral, adaptive_op_trochoidal,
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

/// The Spiral plan under `side` (Auto reads the stock as `air_stock`).
fn spiral(start: PassStart) -> (Toolpath, Region) {
    let (side, air_stock) = match start {
        PassStart::Auto => (StartSide::from(PassStart::Auto), Some(stock())),
        _ => (StartSide { start, stock: Some(stock()), around_part: false }, None),
    };
    let (path, air) = adaptive_op_spiral(&pocket(), &params(), &[], &CornerRelief::default(), &side, air_stock.as_ref()).expect("plans");
    let air = air.unwrap_or_else(|| panic!("{start:?}: a zone plan from the air, notes {:?}", path.notes));
    (path, air)
}

/// The swept air stands outside the stock, and the joined region holds
/// the pocket with its walls in the stock unchanged.
fn air_is_outside_the_stock(air: &Region) {
    let inside = air.intersect(&stock()).expect("intersect");
    assert!(inside.area().abs() < 1e-6, "swept air inside the stock: {} mm2", inside.area());
    let joined = pocket().union(air).expect("union");
    let kept = joined.intersect(&stock()).expect("intersect").difference(&pocket()).expect("difference");
    assert!(kept.area().abs() < 1e-6, "the joined region gains {} mm2 in the stock", kept.area());
}

#[test]
fn the_zone_plan_verifies_against_the_air_it_sweeps_under_auto_and_outside() {
    for start in [PassStart::Auto, PassStart::Outside] {
        let (path, air) = spiral(start);
        air_is_outside_the_stock(&air);
        let joined = pocket().union(&air).expect("union");
        assert_eq!(gouges(&path, &joined), Vec::<usize>::new(), "{start:?}: gouges with the swept air read");
        assert!(!gouges(&path, &pocket()).is_empty(), "{start:?}: the bare region's open edge reads as a wall");
    }
}

/// With the air read, a move into a real wall is still a gouge: the
/// pocket's side wall, its back wall, and the wall end at the stock edge.
#[test]
fn a_move_into_a_wall_is_still_a_gouge_with_the_air_read() {
    let (path, air) = spiral(PassStart::Auto);
    let joined = pocket().union(&air).expect("union");
    for (what, a, b) in [
        ("side wall", (0.0, 0.0), (0.0, 8.0)),
        ("back wall", (0.0, 0.0), (-8.0, 0.0)),
        ("wall end at the stock edge", (34.0, 0.0), (29.0, 8.5)),
    ] {
        let mut bad = path.clone();
        let (from, to) = (Point3::new(a.0, a.1, 9.0), Point3::new(b.0, b.1, 9.0));
        bad.moves.push(Move::new(MoveKind::Feed, from, to, Some(800.0)));
        let at = bad.moves.len() - 1;
        assert!(gouges(&bad, &joined).contains(&at), "{what}: not convicted");
    }
}

/// The Trochoidal zone plan of the same pocket under Auto comes with its
/// swept air and verifies against it.
#[test]
#[ignore = "heavy lane: app heavy: adaptive_air_verify (the Trochoidal zone plan of the catalog pocket)"]
fn the_trochoidal_zone_plan_verifies_against_the_air_it_sweeps() {
    let auto = StartSide::from(PassStart::Auto);
    let (path, air) = adaptive_op_trochoidal(&pocket(), &params(), &AdaptiveTrochParams::default(), &auto, Some(&stock())).expect("plans");
    let Some(air) = air else { panic!("no zone plan from the air: {:?}", path.notes) };
    air_is_outside_the_stock(&air);
    let joined = pocket().union(&air).expect("union");
    assert_eq!(gouges(&path, &joined), Vec::<usize>::new(), "gouges with the swept air read");
}
