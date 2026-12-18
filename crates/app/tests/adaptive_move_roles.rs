//! 2D Adaptive plan 3.2/3.7: the Spiral ladder states a `MoveRole` on its
//! links, leads and descents, and verify law V1 (`FeedLinkInStock`) then
//! judges those real paths: the catalog pocket's roughing carries roles
//! and no feed link through standing stock.
//!
//! Gate map: covers motion::machining2d (move_role, ladder_links, levels,
//! descent), sim::verify (feed_link, V1).
//! Provenance: our own regression; no vendor material consulted.

mod area_support;
mod common;

use camcraft_app::cl::{MoveKind, MoveRole};
use camcraft_app::geo2d::{Loop, Point2, Region};
use camcraft_app::machining2d::{CornerRelief, PassStart, PocketParams, PocketStrategy, StartSide, adaptive_op_spiral, zone_verify_region};
use camcraft_app::machining3d::Entry3D;
use camcraft_app::verify::{Mode, ToolGeom, VerifyContext, Warning, verify};

const R: f64 = 3.0;
const LEAVE: f64 = 0.5;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let pts = vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)];
    Region::new(vec![Loop::new(pts).expect("loop")]).expect("region")
}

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

#[test]
fn the_spiral_op_states_roles_and_verify_finds_no_feed_link_in_stock() {
    let (pocket, stock) = (rect(-10.0, -10.0, 30.0, 10.0), rect(-30.0, -20.0, 30.0, 20.0));
    let side = StartSide::from(PassStart::Auto);
    let (path, air) = adaptive_op_spiral(&pocket, &params(), &[], &CornerRelief::default(), &side, Some(&stock)).expect("plans");
    assert!(!path.roles.is_empty(), "the op states no roles");
    let role = |f: &dyn Fn(MoveRole) -> bool| (0..path.moves.len()).any(|i| path.role_of(i).is_some_and(f));
    assert!(role(&|r| matches!(r, MoveRole::Cut)), "no Cut span");
    assert!(role(&|r| matches!(r, MoveRole::FloorLink | MoveRole::AwayLink)), "no link span");
    assert!(role(&|r| matches!(r, MoveRole::Descent { .. })), "no Descent span");
    // A FloorLink is a feed that stays inside the cut's Z band (a microlift
    // ride rises a little off the floor, so it need not be flat).
    for i in (0..path.moves.len()).filter(|&i| path.role_of(i) == Some(MoveRole::FloorLink)) {
        let m = &path.moves[i];
        let inside = |z: f64| (6.5 - 1e-6..=12.0 + 1e-6).contains(&z);
        assert!(m.kind == MoveKind::Feed && inside(m.from.z) && inside(m.to.z), "FloorLink #{i} is not a feed inside the cut band: {m:?}");
    }

    let region = zone_verify_region(pocket, Some(&stock), air, R, LEAVE).expect("verify region");
    let tool = ToolGeom { radius: R, nose_radius: 0.0, flute_len: 30.0, shank_radius: R, shank_len: 40.0, holder_radius: 20.0, holder_len: 60.0 };
    let cx = VerifyContext {
        region: &region,
        stock: Some(&stock),
        model: None,
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: 12.0,
        clearance_z: 27.0,
        stock_to_leave: LEAVE,
        gouge_tol: 0.01,
        z_tol: 1e-6,
        ..Default::default()
    };
    let bad: Vec<_> = verify(&path, &cx).into_iter().filter(|w| matches!(w, Warning::FeedLinkInStock { .. })).collect();
    assert!(bad.is_empty(), "feed link through standing stock: {bad:?}");
}
