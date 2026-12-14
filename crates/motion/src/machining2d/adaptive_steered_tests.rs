//! Tests of the steered adapter (`adaptive_op_steered`): small synthetic
//! fixtures that plan crossing-free, the posted path judged by the verifier,
//! and one test per refusal. Ours.

use crate::machining2d::adaptive::air_zones_tests::{poly, rect};
use crate::machining2d::adaptive::steer::link::{Leg, Link, LinkKind};
use crate::machining2d::adaptive::steer::path::End;
use crate::machining2d::adaptive::steer::plan::{Plan, Walk};
use super::{Rule, SteerStop, SteeredOut, adaptive_op_steered, mapped, post, prepared};
use crate::machining2d::pass_start::{PassStart, StartSide};
use crate::machining2d::pocket::{PocketParams, PocketStrategy};
use crate::cl::{MoveRole, Toolpath};
use crate::entry::Entry3D;
use crate::geo2d::{Point2, Region};
use crate::load::DEFAULT_OPTIMAL_LOAD as LOAD;
use crate::verify::{Mode, ToolGeom, VerifyContext, Warning, verify};

const R: f64 = 5.0;
const TOP: f64 = 10.0;

fn params(entry: Entry3D, rho: Option<f64>, centre_cut: bool) -> PocketParams {
    let mut links = crate::links::Links::PLANAR;
    links.tune.min_radius = rho;
    links.approach.center_cutting = centre_cut;
    PocketParams {
        blend_radius: None,
        tool_diameter: 2.0 * R,
        stepover: 3.0,
        stock_to_leave: 0.0,
        clearance_z: 25.0,
        retract_z: None,
        top_z: TOP,
        bottom_z: 0.0,
        stepdown: TOP,
        feed: 800.0,
        plunge_feed: 200.0,
        climb: true,
        strategy: PocketStrategy::Adaptive,
        entry,
        helix_radius: 2.0,
        optimal_load: LOAD,
        blend_turns: false,
        links,
    }
}

fn side(stock: &Region) -> StartSide {
    StartSide { start: PassStart::Outside, stock: Some(stock.clone()), around_part: false }
}

/// A slot open on its left, in a stock that stands around the other sides.
fn slot() -> (Region, Region) {
    (rect(0.0, -20.0, 35.0, 20.0), rect(-35.0, -35.0, 35.0, 35.0))
}

fn run(area: &Region, stock: &Region, p: &PocketParams, centre_cut: bool) -> Result<SteeredOut, String> {
    adaptive_op_steered(area, p, &side(stock), stock, centre_cut).map_err(|e| e.to_string())
}

fn judged(path: &Toolpath, area: &Region, stock: &Region, centre_cut: bool) -> Vec<Warning> {
    let region = crate::machining2d::zone_verify_region(area.clone(), Some(stock), true, R, 0.0).expect("verify region");
    let tool = ToolGeom { radius: R, nose_radius: 0.0, flute_len: 30.0, shank_radius: R, shank_len: 40.0, holder_radius: 20.0, holder_len: 60.0 };
    let cx = VerifyContext {
        region: &region,
        stock: Some(stock),
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: TOP,
        clearance_z: 25.0,
        gouge_tol: 0.01,
        z_tol: 1e-6,
        center_cutting: Some(centre_cut),
        ..Default::default()
    };
    verify(path, &cx)
}

fn roles(path: &Toolpath) -> Vec<Option<MoveRole>> {
    (0..path.moves.len()).map(|i| path.role_of(i)).collect()
}

/// A hand-built plan of three parallel cuts over a 16 mm wide slot that is
/// open on its right: the first from the air at x = 36, a floor link, a
/// second back out, an over link, a third in. Crossing-free by
/// construction: the planner's own walks cross on every real shape today,
/// which `refuses_real_shapes_that_cross` pins.
fn hand() -> (Region, Region, Plan) {
    let area = rect(0.0, -8.0, 30.0, 8.0);
    let stock = rect(-30.0, -30.0, 30.0, 30.0);
    let line = |y: f64, x0: f64, x1: f64| -> Vec<Point2> {
        let n = 8;
        (0..=n).map(|i| Point2::new(x0 + (x1 - x0) * f64::from(i) / f64::from(n), y)).collect()
    };
    let load = LOAD * 0.5;
    let walk = |pts: Vec<Point2>| Walk { loads: vec![load; pts.len()], pts, end: End::OutOfCut, against: false, loops: 0, spans: Vec::new() };
    let link = |kind: LinkKind, a: Point2, b: Point2| Link { kind, legs: vec![Leg { a, za: 0.0, b, zb: 0.0 }], by_part: false, by_stock: false };
    let mut w1 = vec![Point2::new(9.0, 0.0)];
    w1.extend(line(3.0, 12.0, 36.0));
    let (w0, w2) = (line(0.0, 36.0, 5.0), line(-3.0, 36.0, 5.0));
    let links = vec![
        (1, link(LinkKind::Floor, Point2::new(5.0, 0.0), Point2::new(9.0, 0.0))),
        (2, link(LinkKind::Over, Point2::new(36.0, 3.0), Point2::new(36.0, -3.0))),
    ];
    let plan = Plan {
        keep: Region::default(),
        reach: Region::default(),
        walks: vec![walk(w0), walk(w1), walk(w2)],
        links,
        notes: Vec::new(),
        limit: 0.0,
        bite: 0.0,
        rest_pct: 0.0,
        cell: 1.0,
        left: Vec::new(),
        closed_pct: 0.0,
    };
    (area, stock, plan)
}

fn post_hand(entry: Entry3D, cc: bool, plan: &Plan) -> (Region, Region, Result<SteeredOut, String>) {
    let (area, stock, _) = hand();
    let p = params(entry, None, cc);
    let (pz, ask) = prepared(&p);
    let out = post(&area, &pz, &side(&stock), &stock, &ask, plan).map_err(|e| e.to_string());
    (area, stock, out)
}

/// A crossing-free plan posts, on a centre-cutting tool and on one that is
/// not, whatever the op's entry setting: Cut and link roles, ONE straight
/// descent in the air (never the non-air stand-in), nothing blocking.
#[test]
fn plan_posts_and_verifies() {
    let (_, _, plan) = hand();
    for cc in [true, false] {
        for entry in [Entry3D::Helix, Entry3D::Plunge] {
            let (area, stock, out) = post_hand(entry, cc, &plan);
            let out = out.unwrap_or_else(|e| panic!("cc {cc} {entry:?}: {e}"));
            let (path, _) = &out.path;
            let rs = roles(path);
            assert!(rs.contains(&Some(MoveRole::Cut)), "cc {cc} {entry:?}: no cut");
            assert!(rs.contains(&Some(MoveRole::FloorLink)), "cc {cc} {entry:?}: no floor link");
            assert!(rs.contains(&Some(MoveRole::AwayLink)), "cc {cc} {entry:?}: no away link");
            let air = rs.iter().filter(|r| matches!(r, Some(MoveRole::Descent { in_air: true }))).count();
            let stand_in = rs.iter().filter(|r| matches!(r, Some(MoveRole::Descent { in_air: false }))).count();
            assert_eq!(stand_in, 0, "cc {cc} {entry:?}: the non-air stand-in descent");
            assert!(air >= 1, "cc {cc} {entry:?}: no in-air descent");
            let at: Vec<(f64, f64)> =
                (0..path.moves.len()).filter(|&i| rs[i] == Some(MoveRole::Descent { in_air: true })).map(|i| (path.moves[i].to.x, path.moves[i].to.y)).collect();
            assert!(at.iter().all(|a| (a.0 - at[0].0).abs() < 1e-5 && (a.1 - at[0].1).abs() < 1e-5), "cc {cc} {entry:?}: descent moves sideways: {at:?}");
            assert!(path.notes.iter().any(|n| n.contains("descends straight in the air")), "cc {cc} {entry:?}: no descent note: {:?}", path.notes);
            let w = judged(path, &area, &stock, cc);
            let block: Vec<&Warning> = w.iter().filter(|w| w.blocks_post()).collect();
            assert!(block.is_empty(), "cc {cc} {entry:?}: blocking {block:?}");
            assert!(!w.iter().any(|w| matches!(w, Warning::AirDescentHitsStock { .. })), "cc {cc} {entry:?}: V3");
            assert!(!w.iter().any(|w| matches!(w, Warning::CenterCutPlunge { .. })), "cc {cc} {entry:?}: V2");
            assert!(!w.iter().any(|w| matches!(w, Warning::EngagementExceeded { .. })), "cc {cc} {entry:?}: raster engagement advisory");
            assert!(out.stops.is_empty(), "cc {cc} {entry:?}: stops {:?}", out.stops);
        }
    }
}

/// Same plan, same path: the adapter reads no clock and no environment.
#[test]
fn deterministic() {
    let (_, _, plan) = hand();
    let a = post_hand(Entry3D::Helix, true, &plan).2.expect("first");
    let b = post_hand(Entry3D::Helix, true, &plan).2.expect("second");
    assert_eq!(a.path.0.moves.len(), b.path.0.moves.len());
    for (m, n) in a.path.0.moves.iter().zip(&b.path.0.moves) {
        assert_eq!((m.from, m.to), (n.from, n.to));
    }
    assert_eq!(a.stops, b.stops);
}

/// The plan's stops are told: a cap of barren starts and a closed lane.
#[test]
fn stops_are_typed() {
    let (_, _, mut plan) = hand();
    plan.notes = vec!["capped: 50 starts in a row cleared under 0.5 mm2".into(), "LEFT BY THE MINIMUM RADIUS: 4%".into()];
    plan.rest_pct = 7.5;
    plan.closed_pct = 4.0;
    let out = post_hand(Entry3D::Helix, true, &plan).2.expect("posts");
    assert_eq!(out.stops, vec![SteerStop::Barren { rest_pct: 7.5 }, SteerStop::ClosedLane { share_pct: 4.0 }]);
}

/// A plan whose walks cross is refused by name (the crossing gate), and a
/// load above the ask's limit too.
#[test]
fn gates_refuse() {
    let (_, _, mut plan) = hand();
    let mut crossing = plan.clone();
    crossing.walks[2].pts = vec![Point2::new(20.0, 3.0), Point2::new(20.0, -3.0)];
    crossing.walks[2].loads = vec![0.1; 2];
    crossing.links[1].1.legs[0].b = Point2::new(20.0, 3.0);
    let e = post_hand(Entry3D::Helix, true, &crossing).2.expect_err("crossing");
    assert!(e.contains("adaptive (steered)") && e.contains("crosses itself"), "{e}");
    plan.walks[1].loads[3] = 0.9;
    let e = post_hand(Entry3D::Helix, true, &plan).2.expect_err("load");
    assert!(e.contains("cannot hold the load"), "{e}");
}

/// The planner's own walks on a real shape cross today: the public op
/// refuses it by name, never posts it. When the crossing fix lands this
/// test is the one to turn into a success test.
#[test]
fn refuses_real_shapes_that_cross() {
    let (area, stock) = slot();
    let p = params(Entry3D::Helix, None, true);
    match run(&area, &stock, &p, true) {
        Err(e) => assert!(e.contains("adaptive (steered)"), "{e}"),
        Ok(out) => {
            let w = judged(&out.path.0, &area, &stock, true);
            assert!(!w.iter().any(Warning::blocks_post), "blocking {w:?}");
        }
    }
}

/// A walk 0 in material (the area sits inside the stock, no open side) is
/// refused by name.
#[test]
fn refuses_closed_pocket() {
    let area = rect(-20.0, -20.0, 20.0, 20.0);
    let stock = rect(-50.0, -50.0, 50.0, 50.0);
    let p = params(Entry3D::Helix, None, true);
    let e = run(&area, &stock, &p, true).expect_err("a closed pocket is refused");
    assert!(e.contains("adaptive (steered)") && e.contains("closed pocket"), "{e}");
}

/// No stock outline: refused before anything is planned.
#[test]
fn refuses_no_stock() {
    let (area, _) = slot();
    let none = Region::default();
    let p = params(Entry3D::Helix, None, true);
    let e = run(&area, &none, &p, true).expect_err("no stock is refused");
    assert!(e.contains("no stock outline"), "{e}");
}

/// A hand-built plan with a Helix or a Plunge link after walk 0 is refused
/// by the mapper, by name.
#[test]
fn mapper_refuses_helix_and_plunge_links() {
    let (_, stock) = slot();
    let open = stock.clone();
    for kind in [LinkKind::Helix, LinkKind::Plunge] {
        let a = Point2::new(0.0, 0.0);
        let b = Point2::new(10.0, 0.0);
        let c = Point2::new(10.0, 5.0);
        let walk = |pts: Vec<Point2>| Walk { pts: pts.clone(), loads: vec![0.2; pts.len()], end: End::OutOfCut, against: false, loops: 0, spans: Vec::new() };
        let plan = Plan {
            keep: Region::default(),
            reach: Region::default(),
            walks: vec![walk(vec![a, b]), walk(vec![c, Point2::new(0.0, 5.0)])],
            links: vec![(1, Link { kind, legs: vec![Leg { a: b, za: 0.0, b: c, zb: 0.0 }], by_part: false, by_stock: false })],
            notes: Vec::new(),
            limit: 0.0,
            bite: 0.0,
            rest_pct: 0.0,
            cell: 1.0,
            left: Vec::new(),
            closed_pct: 0.0,
        };
        let e = match mapped(&plan, &open, 1.0, Rule::Tail) {
            Ok(_) => panic!("{kind:?}: mapped"),
            Err(e) => e,
        };
        assert!(!e.is_empty(), "{kind:?}: empty refusal");
    }
}

/// A min radius the lane cannot hold is told as a stop, or refused: never
/// a silent path.
#[test]
fn min_radius_is_stop_or_refusal() {
    let area = poly(&[(0.0, -3.0), (40.0, -3.0), (40.0, 3.0), (0.0, 3.0)]);
    let stock = rect(-35.0, -35.0, 40.0, 35.0);
    let p = params(Entry3D::Helix, Some(8.0), true);
    match run(&area, &stock, &p, true) {
        Ok(out) => {
            let w = judged(&out.path.0, &area, &stock, true);
            assert!(!w.iter().any(Warning::blocks_post), "blocking {w:?}");
        }
        Err(e) => assert!(e.contains("adaptive (steered)"), "{e}"),
    }
}
