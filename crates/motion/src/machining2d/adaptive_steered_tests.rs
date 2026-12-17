//! Tests of the steered adapter (`adaptive_op_steered`): small synthetic
//! fixtures that plan crossing-free, the posted path judged by the verifier,
//! and one test per refusal. Ours.

use crate::machining2d::adaptive::air_zones_tests::{poly, rect};
use crate::machining2d::adaptive::steer::link::{Leg, Link, LinkKind};
use crate::machining2d::adaptive::steer::path::End;
use crate::machining2d::adaptive::steer::plan::{Plan, Stop, Walk};
use super::{Rule, SteerStop, SteeredOut, Via, adaptive_op_steered, fallback_note, mapped, mapped_on, post, prepared, ramp_in};
use crate::machining2d::adaptive::steer::grid::Grid;
use crate::machining2d::adaptive::steer::stock::Stock;
use crate::machining2d::pass_start::{PassStart, StartSide};
use crate::machining2d::pocket::{PocketParams, PocketStrategy};
use crate::cl::{MoveRole, Toolpath};
use crate::entry::Entry3D;
use crate::geo2d::{Point2, Region};
use crate::load::DEFAULT_OPTIMAL_LOAD as LOAD;
use crate::pathkernel::load::PLAN_TOL;
use crate::verify::{LeadLaw, Mode, ToolGeom, VerifyContext, Warning, verify};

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
        lead_law: Some(LeadLaw { load: LOAD * (1.0 + PLAN_TOL) }),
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
        reach: stock.clone(),
        walks: vec![walk(w0), walk(w1), walk(w2)],
        links,
        notes: Vec::new(),
        limit: 0.0,
        bite: 0.0,
        rest_pct: 0.0,
        cell: 1.0,
        left: Vec::new(),
        closed_pct: 0.0,
        stop: None,
    };
    (area, stock, plan)
}

fn post_hand(entry: Entry3D, cc: bool, plan: &Plan) -> (Region, Region, Result<SteeredOut, String>) {
    let (area, stock, _) = hand();
    let p = params(entry, None, cc);
    let (pz, ask) = prepared(&p).expect("the hand params prepare");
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
            // Every air descent is a rapid, then a fan of feeds ending level
            // at the cut plane (an arc, or a straight drop when it did not fit).
            let mut k = 0;
            let mut runs = 0;
            while k < path.moves.len() {
                if rs[k] != Some(MoveRole::Descent { in_air: true }) {
                    k += 1;
                    continue;
                }
                let s = k;
                while k < path.moves.len() && rs[k] == Some(MoveRole::Descent { in_air: true }) {
                    k += 1;
                }
                runs += 1;
                let run = &path.moves[s..k];
                let falling = run.iter().all(|m| m.to.z <= m.from.z + 1e-9);
                let rising = run.iter().all(|m| m.to.z >= m.from.z - 1e-9);
                assert!(falling || rising, "cc {cc} {entry:?}: an air run at {s} both falls and rises");
                assert!(run.iter().all(|m| m.kind != crate::cl::MoveKind::Rapid), "cc {cc} {entry:?}: a rapid inside the arc at {s}");
                // The chord at the cut plane (entry: the last; exit: the first)
                // is nearly level: tangent to the pass.
                let at_cut = if falling { &run[run.len() - 1] } else { &run[0] };
                let xy = (at_cut.to.x - at_cut.from.x).hypot(at_cut.to.y - at_cut.from.y);
                if xy > 1e-9 {
                    assert!((at_cut.to.z - at_cut.from.z).abs() <= 0.15 * xy, "cc {cc} {entry:?}: the arc meets the pass steeply at {s}");
                }
            }
            assert!(runs >= 1, "cc {cc} {entry:?}: no air descent run");
            assert!(path.notes.iter().any(|n| n.contains("descends straight in the air")), "cc {cc} {entry:?}: no descent note: {:?}", path.notes);
            let w = judged(path, &area, &stock, cc);
            let block: Vec<&Warning> = w.iter().filter(|w| w.blocks_post()).collect();
            assert!(block.is_empty(), "cc {cc} {entry:?}: blocking {block:?}");
            assert!(!w.iter().any(|w| matches!(w, Warning::AirDescentHitsStock { .. })), "cc {cc} {entry:?}: V3");
            assert!(!w.iter().any(|w| matches!(w, Warning::CenterCutPlunge { .. })), "cc {cc} {entry:?}: V2");
            assert!(!w.iter().any(|w| matches!(w, Warning::EngagementExceeded { .. })), "cc {cc} {entry:?}: raster engagement advisory");
            // The last cut ends at the slot's closed end: no room for its exit
            // arc, so that one lead is straight and has no XY arc, both
            // counted and never smaller.
            assert_eq!(out.stops, vec![SteerStop::LeadStraight { count: 2 }], "cc {cc} {entry:?}");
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
    plan.stop = Some(Stop::Barren);
    let out = post_hand(Entry3D::Helix, true, &plan).2.expect("posts");
    assert_eq!(
        out.stops,
        vec![SteerStop::Barren { rest_pct: 7.5 }, SteerStop::LeadStraight { count: 2 }, SteerStop::ClosedLane { share_pct: 4.0 }]
    );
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

/// Count the helix descents of a path: runs of `Descent { in_air: false }`
/// moves that go down while they move sideways.
fn helix_runs(path: &Toolpath) -> usize {
    let rs = roles(path);
    let mut runs = 0;
    let mut inside = false;
    for (i, r) in rs.iter().enumerate() {
        let m = &path.moves[i];
        let spiral = *r == Some(MoveRole::Descent { in_air: false }) && m.to.z < m.from.z - 1e-9 && ((m.to.x - m.from.x).hypot(m.to.y - m.from.y)) > 1e-6;
        if spiral && !inside {
            runs += 1;
        }
        inside = spiral;
    }
    runs
}

/// Generate `area` in `stock` through the op, judge the posted path, and
/// return it with its helix count. Panics with the refusal or the blocking
/// warnings.
fn helix_case(id: &str, area: &Region, stock: &Region, p: &PocketParams, cc: bool) -> (SteeredOut, usize) {
    let out = run(area, stock, p, cc).unwrap_or_else(|e| panic!("{id}: {e}"));
    let path = &out.path.0;
    let w = judged(path, area, stock, cc);
    let block: Vec<&Warning> = w.iter().filter(|w| w.blocks_post()).collect();
    assert!(block.is_empty(), "{id}: blocking {block:?}");
    assert!(!w.iter().any(|w| matches!(w, Warning::CenterCutPlunge { .. } | Warning::AirDescentHitsStock { .. })), "{id}: V2/V3 {w:?}");
    let rs = roles(path);
    assert!(rs.contains(&Some(MoveRole::Cut)), "{id}: no cut");
    let n = helix_runs(path);
    (out, n)
}

/// The closed pocket (no air side) enters with a helix at walk 0 on each Z
/// level, at no minimum radius and at 2 mm, on a tool that is not
/// centre-cutting: generates, nothing blocking, named in the notes.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn closed_pocket_enters_with_a_helix() {
    let area = rect(-15.0, -15.0, 15.0, 15.0);
    let stock = rect(-30.0, -30.0, 30.0, 30.0);
    for rho in [None, Some(2.0)] {
        let mut p = params(Entry3D::Helix, rho, false);
        p.helix_radius = 3.0;
        p.stepdown = TOP / 3.0;
        let (out, n) = helix_case(&format!("POCKET {rho:?}"), &area, &stock, &p, false);
        let path = &out.path.0;
        assert!(n >= 3, "POCKET {rho:?}: {n} helices for three levels");
        assert!(path.notes.iter().any(|t| t.contains("helix") && t.contains("exempt from the radial load limit")), "POCKET {rho:?}: no helix note {:?}", path.notes);
        let z: Vec<f64> = path.moves.iter().filter(|m| (m.to.z - m.from.z).abs() < 1e-9).map(|m| m.to.z).collect();
        for lv in [TOP * 2.0 / 3.0, TOP / 3.0, 0.0] {
            assert!(z.iter().any(|v| (v - lv).abs() < 1e-6), "POCKET {rho:?}: no level at {lv}");
        }
    }
}

/// The move budget judges the plan's own links, as ever: the vertical leads
/// (ordered, each proven clear) are not priced by it. The closed pocket's
/// plan without leads travels 2364 mm out of cut for 1599 mm in cut (under
/// 1.5x); the same plan as shipped with its leads reads over 1.5x by the
/// same count (its rapid descents to the arc tops, where the ladder's own
/// links plunge uncounted) and is still posted.
#[test]
fn the_budget_judges_the_plan_without_its_leads() {
    let area = rect(-15.0, -15.0, 15.0, 15.0);
    let stock = rect(-30.0, -30.0, 30.0, 30.0);
    let mut p = params(Entry3D::Helix, None, false);
    p.helix_radius = 3.0;
    p.stepdown = TOP / 3.0;
    let out = run(&area, &stock, &p, false).expect("the pocket posts: its leads are not in the budget");
    let t = super::travel(&out.path.0);
    assert!(out.path.0.moves.iter().any(|m| m.to.z != m.from.z && (m.to.x - m.from.x).hypot(m.to.y - m.from.y) > 1e-9 && out.path.0.role_of(out.path.0.moves.iter().position(|q| std::ptr::eq(q, m)).unwrap_or(0)) == Some(MoveRole::Descent { in_air: true })), "the pocket is led");
    assert!(t.air + t.lift > 1.5 * t.cut, "shipped with its leads the pocket reads over 1.5x ({:.0} mm for {:.0})", t.air + t.lift, t.cut);
}

/// E5 and P5 at 2 mm plan a helix for a piece cut off from the air after
/// walk 0 (at no minimum radius they plan none): the adapter maps it, the
/// path judges clean. A piece helix is 3 mm (the planner's floor), and the
/// op flies 3 mm.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn pieces_cut_off_enter_with_a_helix() {
    let all = crate::machining2d::adaptive::air_zones_fixtures::sheet_fixtures();
    for id in ["E5", "P5"] {
        let f = all.iter().find(|f| f.id == id).unwrap_or_else(|| panic!("no fixture {id}"));
        let mut p = params(Entry3D::Helix, Some(2.0), false);
        p.optimal_load = f.load;
        p.helix_radius = 3.0;
        let (out, n) = helix_case(id, &f.area, &f.stock, &p, false);
        assert!(n >= 1, "{id}: no helix");
        assert!(out.path.0.notes.iter().any(|t| t.contains("cut off from the air entered with a helix")), "{id}: {:?}", out.path.0.notes);
    }
}

/// A piece helix the op does not fly at its radius is refused by name, not
/// shrunk: E5's 2 mm plan (a 3 mm piece helix, the op's radius as set)
/// posted with the op's helix radius changed to 2.5 mm.
#[test]
fn piece_helix_radius_mismatch_is_refused_by_name() {
    let all = crate::machining2d::adaptive::air_zones_fixtures::sheet_fixtures();
    let Some(f) = all.iter().find(|f| f.id == "E5") else { panic!("no fixture E5") };
    let mut p = params(Entry3D::Helix, Some(2.0), false);
    p.optimal_load = f.load;
    p.helix_radius = 3.0;
    let (mut pz, ask) = prepared(&p).expect("E5 params prepare");
    let pl = crate::machining2d::adaptive::steer::plan::plan(&f.area, &f.stock, &ask, pz.optimal_load, false, Default::default()).expect("E5 plans");
    assert!(pl.links.iter().any(|(i, l)| *i > 0 && l.kind == LinkKind::Helix), "E5 at 2 mm plans a piece helix");
    pz.helix_radius = 2.5;
    let e = post(&f.area, &pz, &side(&f.stock), &f.stock, &ask, &pl).err().map(|e| e.to_string()).unwrap_or_else(|| panic!("a 2.5 mm op helix is refused"));
    assert!(e.contains("needs a radius of 3.00 mm") && e.contains("set the helix radius to 3.00 mm"), "{e}");
}

/// The entry is the op's, as set, and a missing or unfit parameter is
/// refused by name, never replaced: a helix with no radius, a helix under
/// the minimum cutting radius, a ramp or arc entry into a closed pocket, a
/// plunge by a tool that is not centre-cutting. A plunge by a centre-cutting
/// tool is judged by the planner's load law (the pass after it cannot leave
/// the tool-wide hole under the limit) and that refusal is named.
#[test]
fn entry_is_the_ops_and_refused_by_name() {
    let area = rect(-15.0, -15.0, 15.0, 15.0);
    let stock = rect(-30.0, -30.0, 30.0, 30.0);
    let mut p = params(Entry3D::Helix, None, false);
    for bad in [0.0, -1.0, f64::NAN] {
        p.helix_radius = bad;
        let e = run(&area, &stock, &p, false).expect_err("a helix with no radius is refused");
        assert!(e.contains("helix radius") || (bad.is_nan() && e.contains("must be finite")), "{bad}: {e}");
    }
    let mut p = params(Entry3D::Helix, Some(2.0), false);
    p.helix_radius = 1.0;
    let e = run(&area, &stock, &p, false).expect_err("a helix under the minimum radius is refused");
    assert!(e.contains("under the minimum cutting radius"), "{e}");
    for entry in [Entry3D::Ramp, Entry3D::Arc] {
        let p = params(entry, None, true);
        let e = run(&area, &stock, &p, true).expect_err("a ramp or arc entry into a closed pocket is refused");
        assert!(e.contains("is not implemented in Steered 2D Adaptive") && e.contains("set the entry to Helix or Plunge"), "{entry:?}: {e}");
    }
    let p = params(Entry3D::Plunge, None, false);
    let e = run(&area, &stock, &p, false).expect_err("a plunge by a tool that is not centre-cutting is refused");
    assert!(e.contains(crate::approach::CENTER_CUT_REFUSAL), "{e}");
    let p = params(Entry3D::Plunge, None, true);
    let e = run(&area, &stock, &p, true).expect_err("the pass after a plunge in a closed pocket breaks the load law");
    assert!(e.contains("after the plunge") && e.contains("under the load limit"), "{e}");
}

/// A plunge link onto walk 0 (the op's entry is a plunge) maps as a plunge,
/// not refused and not swapped for a helix; one that is not a straight
/// descent at the walk start is refused.
#[test]
fn mapper_maps_a_walk_zero_plunge() {
    let (_, stock) = slot();
    let a = Point2::new(0.0, 0.0);
    let b = Point2::new(10.0, 0.0);
    let walk = |pts: Vec<Point2>| Walk { pts: pts.clone(), loads: vec![0.2; pts.len()], end: End::OutOfCut, against: false, loops: 0, spans: Vec::new() };
    let plan = |at: Point2| Plan {
        keep: Region::default(),
        reach: Region::default(),
        walks: vec![walk(vec![a, b])],
        links: vec![(0, Link { kind: LinkKind::Plunge, legs: vec![Leg { a: at, za: 15.0, b: at, zb: 0.0 }], by_part: false, by_stock: false })],
        notes: Vec::new(),
        limit: 0.0,
        bite: 0.0,
        rest_pct: 0.0,
        cell: 1.0,
        left: Vec::new(),
        closed_pct: 0.0,
        stop: None,
    };
    let (_, vias, _) = mapped(&plan(a), &stock, 1.0, Rule::Tail).unwrap_or_else(|e| panic!("a walk 0 plunge maps: {e}"));
    assert_eq!(vias.first(), Some(&Via::Plunge), "{vias:?}");
    let e = mapped(&plan(Point2::new(3.0, 0.0)), &stock, 1.0, Rule::Tail).err().unwrap_or_default();
    assert!(e.contains("not a straight descent at its start"), "{e}");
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

/// A hand-built plan with a malformed Helix link (one leg, not a helix the
/// mapper can read) or a Plunge link after walk 0 is refused by the mapper.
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
            stop: None,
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

// ---- the Over link's drop and ramp (d0), proved on the replayed grid ----

/// A grid over a 20 x 20 square (cell 0.05), the tool 2 mm, lift 1 mm, the
/// ramp's end at (10, 10): where does the ramp start?
fn d0_on(cut: impl Fn(&mut Grid)) -> Result<Point2, String> {
    let Ok(mut g) = Grid::new(&rect(0.0, 0.0, 20.0, 20.0), 0.05) else { return Err("grid".into()) };
    cut(&mut g);
    ramp_in(Some((&g, 2.0)), Point2::new(10.0, 10.0), &[Point2::new(1.0, 0.0)], 1.0, &[])
}

#[test]
fn ramp_keeps_three_lifts_when_clear() {
    // Everything round the start is cut away: the full back-off stands.
    let d0 = d0_on(|g| {
        g.cut(Point2::new(5.0, 10.0), Point2::new(15.0, 10.0), 3.0);
    });
    assert!(matches!(d0, Ok(d) if (d.x - 13.0).abs() < 1e-9 && (d.y - 10.0).abs() < 1e-9), "{d0:?}");
}

#[test]
fn ramp_backs_off_shorter_when_stock_stands_at_three_lifts() {
    // Cleared to x = 11.2 only: 3 lifts (x = 13) stands in stock, 1.5 does not.
    let d0 = d0_on(|g| {
        g.cut(Point2::new(5.0, 10.0), Point2::new(11.2, 10.0), 3.0);
    });
    assert!(matches!(d0, Ok(d) if (d.x - 11.5).abs() < 1e-9 && (d.y - 10.0).abs() < 1e-9), "{d0:?}");
}

#[test]
fn ramp_goes_straight_only_where_the_start_disc_is_cleared() {
    // Only the start's own disc is cleared: the 0.05 mm stub is the one fit.
    let d0 = d0_on(|g| {
        g.cut(Point2::new(10.0, 10.0), Point2::new(10.0, 10.0), 2.2);
    });
    assert!(matches!(d0, Ok(d) if (d.x - 10.05).abs() < 1e-9), "{d0:?}");
}

#[test]
fn ramp_refuses_by_name_in_stock() {
    let d0 = d0_on(|_| {});
    assert!(matches!(&d0, Err(e) if e.contains("feed link in stock")), "{d0:?}");
}

/// A plan whose over link lands where the grid still stands: `mapped_on`
/// with the proof refuses by name; without it the same plan maps.
#[test]
fn over_link_in_stock_is_refused_with_the_proof() {
    let (_, stock, plan) = hand();
    let mut stood = plan;
    // Stock stands round the start (36, -3); a hair-thin tool of 0.1 mm
    // cuts almost none of it away on the walks before.
    stood.reach = rect(30.0, -30.0, 60.0, 30.0);
    // The grid samples cell centres: a 0.1 mm tool needs a cell well below it.
    stood.cell = 0.05;
    let open = stock;
    let fine = mapped(&stood, &open, 1.0, Rule::Tail);
    assert!(fine.is_ok(), "{:?}", fine.err());
    let proved = mapped_on(&stood, &open, 1.0, Rule::Tail, Some(0.1));
    assert!(matches!(&proved, Err(e) if e.contains("return onto item") && e.contains("feed link in stock")), "{:?}", proved.err());
}

/// A floor link whose footprint leaves the cut before it and runs into
/// standing stock posts high with the proof, though the plan's 1 mm cells
/// cannot see so thin a stand; one that keeps inside the cut stays at the
/// floor. Walk 0 clears `|y| <= R` and walk 1 is not yet cut: a link that
/// bows `h` off walk 0's line meets `h - SIDE_FILM` of stock.
#[test]
fn floor_link_into_standing_stock_goes_high_with_the_proof() {
    let (_, stock, plan) = hand();
    let leg = |a: Point2, b: Point2| Leg { a, za: 0.0, b, zb: 0.0 };
    let bowed = |h: f64| {
        let mut p = plan.clone();
        let (a, m, b) = (Point2::new(5.0, 0.0), Point2::new(7.0, h), Point2::new(9.0, 0.0));
        p.links[0].1.legs = vec![leg(a, m), leg(m, b)];
        p
    };
    let via = |p: &Plan| match mapped_on(p, &stock, 1.0, Rule::Tail, Some(R)) {
        Ok((_, vias, _)) => vias[1].clone(),
        Err(e) => panic!("maps: {e}"),
    };
    assert!(matches!(via(&plan), Via::Floor(_)), "the hand link runs inside walk 0's cut");
    assert!(matches!(via(&bowed(0.01)), Via::Floor(_)), "10 um off the line is inside the footprint's film");
    assert_eq!(via(&bowed(0.05)), Via::FloorHigh, "50 um off the line runs through 32 um of stock");
    // Without the proof (no tool radius to read by) the plan maps as the
    // planner linked it.
    let plain = mapped(&bowed(0.05), &stock, 1.0, Rule::Tail).map(|m| m.1[1].clone());
    assert!(matches!(plain, Ok(Via::Floor(_))), "{plain:?}");
}

/// A floor link across a piece of stock no walk before it cut (a piece the
/// plan could not enter) posts high with the proof.
#[test]
fn floor_link_over_an_uncut_piece_goes_high_with_the_proof() {
    let (_, stock, mut plan) = hand();
    // Walk 1 is reached the long way round, over stock walk 0 never cut.
    let leg = |a: Point2, b: Point2| Leg { a, za: 0.0, b, zb: 0.0 };
    let way = [Point2::new(5.0, 0.0), Point2::new(5.0, 20.0), Point2::new(9.0, 20.0), Point2::new(9.0, 0.0)];
    plan.links[0].1.legs = way.windows(2).map(|w| leg(w[0], w[1])).collect();
    match mapped_on(&plan, &stock, 1.0, Rule::Tail, Some(R)) {
        Ok((_, vias, _)) => assert_eq!(vias[1], Via::FloorHigh),
        Err(e) => panic!("maps: {e}"),
    }
}

#[test]
fn over_link_in_air_keeps_three_lifts_with_the_proof() {
    let (_, stock, plan) = hand();
    let proved = mapped_on(&plan, &stock, 1.0, Rule::Tail, Some(R));
    let plain = mapped(&plan, &stock, 1.0, Rule::Tail);
    let (Ok((a, _, _)), Ok((b, _, _))) = (proved, plain) else { panic!("both map") };
    let down = |j: &Vec<Option<crate::machining2d::adaptive::Return>>| j.iter().flatten().filter(|r| r.high).map(|r| r.down.clone()).collect::<Vec<_>>();
    assert!(!down(&a.4).is_empty());
    assert_eq!(down(&a.4), down(&b.4));
}

/// A link of two legs (a straight leg out, a polyline back) maps as one run;
/// a leg that does not start where the last ends is refused by name.
#[test]
fn multi_leg_links_map_and_a_broken_one_is_refused() {
    let (_, stock, mut plan) = hand();
    let leg = |a: Point2, b: Point2| Leg { a, za: 0.0, b, zb: 0.0 };
    let (a, m, b) = (Point2::new(36.0, 3.0), Point2::new(40.0, 0.0), Point2::new(36.0, -3.0));
    plan.links[1].1.legs = vec![leg(a, m), leg(m, b)];
    let ok = mapped_on(&plan, &stock, 1.0, Rule::Tail, Some(R));
    assert!(ok.is_ok(), "{:?}", ok.err());
    plan.links[1].1.legs = vec![leg(a, m), leg(Point2::new(41.0, 0.0), b)];
    let bad = mapped(&plan, &stock, 1.0, Rule::Tail);
    assert!(matches!(&bad, Err(e) if e.contains("does not start where")), "{:?}", bad.err());
}


/// A helix of a radius that no centre under the stock has room for is
/// refused by name, never shrunk or posted at another radius.
#[test]
fn helix_with_no_room_is_refused_by_name() {
    let stock = rect(-30.0, -30.0, 30.0, 30.0);
    for h in [6.0, 8.0] {
        let area = rect(-h, -h, h, h);
        let mut p = params(Entry3D::Helix, None, false);
        p.helix_radius = 5.0;
        let e = run(&area, &stock, &p, false).expect_err("no room for the helix");
        assert!(e.contains("no legal centre under the stock has room for a helix of radius 5"), "h={h}: {e}");
    }
}

/// The notes of an entry the ladder flew otherwise than asked are found by
/// name: a shrunk helix, a stand-in tail; the restart helix of a Helix entry
/// is the op's own entry and is not one.
#[test]
fn ladder_fallback_notes_are_found() {
    let shrunk = "entry: the helix fits only under its radius - flown at 0.000 mm, within the minimum radius".to_string();
    let stand_in = "entry: Pass starts at (1.000, 2.000) - ramp along the pass instead".to_string();
    let restart = "entry: Pass starts at (1.000, 2.000) at a pass start inside a level - helix entry instead".to_string();
    let other = "entry: nothing to say".to_string();
    let notes = vec![other.clone(), restart.clone(), shrunk.clone()];
    assert_eq!(fallback_note(Entry3D::Helix, &notes), Some(&shrunk));
    assert_eq!(fallback_note(Entry3D::Helix, &[other.clone(), restart.clone()]), None);
    assert_eq!(fallback_note(Entry3D::Helix, &[stand_in.clone(), restart.clone()]), Some(&stand_in));
    assert_eq!(fallback_note(Entry3D::Plunge, std::slice::from_ref(&restart)), Some(&restart));
    assert_eq!(fallback_note(Entry3D::Helix, &[]), None);
}

/// The hand plan's leads decided with the XY radius `xy` (the vertical ones 1 mm).
fn hand_vleads(xy: f64) -> crate::machining2d::vlead::VLeads {
    use super::mapped_leads;
    let (area, stock, plan) = hand();
    let p = params(Entry3D::Helix, None, true);
    let (pz, ask) = prepared(&p).expect("the hand params prepare");
    let map = crate::machining2d::adaptive::zones::Map::new(&area, &stock, &ask).expect("legal centres");
    let (planned, _, _) = mapped_leads(&plan, &map.legal, pz.links.tune.lift(), Rule::Tail, Some(R), Some((1.0, 1.0, xy, LOAD * (1.0 + PLAN_TOL)))).expect("maps");
    let seat = planned.3.expect("a seat");
    seat.vleads.map(|v| (*v).clone()).expect("leads were decided")
}

/// Each decided arc of the hand plan: (with an XY arc, without one).
fn xy_split(v: &crate::machining2d::vlead::VLeads) -> (usize, usize) {
    use crate::machining2d::vlead::VLead;
    let all = std::iter::once(v.seat).chain(v.joins_in.iter().copied()).chain(v.joins_out.iter().copied()).chain(std::iter::once(v.last_out));
    let arcs: Vec<_> = all.flatten().filter_map(|l| if let VLead::Arc(a) = l { Some(a) } else { None }).collect();
    let fitted = arcs.iter().filter(|a| a.xy.is_some()).count();
    (fitted, arcs.len() - fitted)
}

/// The XY lead count of the hand plan: how many fitted and how many did not.
#[test]
fn xy_leads_are_decided_and_counted_on_the_hand_plan() {
    let v = hand_vleads(2.0);
    let (fitted, plain) = xy_split(&v);
    eprintln!("XY fit on the hand plan: fitted {fitted}, misfit {} (vertical misfit {}, arcs without XY {plain})", v.xy_misfit, v.misfit);
    assert!(fitted >= 1, "the clear leads get their XY arc");
    assert!(v.xy_misfit >= 1, "the last exit at the slot's closed end has no room");
    let none = hand_vleads(0.0);
    assert_eq!((xy_split(&none).0, none.xy_misfit), (0, 0), "radius 0: no XY arcs, none counted");
}

/// The posted path runs Z arc, then XY arc, then the pass: role Lead moves at
/// the cut Z and cut feed, tangent where they meet the vertical arc and the
/// cut; the same plan posts the same path.
#[test]
fn posted_path_runs_z_arc_then_xy_arc_then_the_pass() {
    let (_, _, plan) = hand();
    let (area, stock, out) = post_hand(Entry3D::Helix, true, &plan);
    let out = out.expect("posts");
    let path = &out.path.0;
    let rs = roles(path);
    let leads: Vec<usize> = (0..path.moves.len()).filter(|&i| rs[i] == Some(MoveRole::Lead)).collect();
    assert!(!leads.is_empty(), "XY lead moves are posted");
    let dir = |i: usize| {
        let m = &path.moves[i];
        let (dx, dy) = (m.to.x - m.from.x, m.to.y - m.from.y);
        let l = dx.hypot(dy);
        (l > 1e-9).then(|| (dx / l, dy / l))
    };
    for &i in &leads {
        let m = &path.moves[i];
        assert_eq!(m.kind, crate::cl::MoveKind::Feed, "a lead is a feed move");
        assert!(m.from.z.abs() < 1e-9 && m.to.z.abs() < 1e-9, "at the cut Z: {m:?}");
        assert_eq!(m.feed, Some(800.0), "at the cut feed");
    }
    let mut runs = 0;
    for &i in &leads {
        let (prev_lead, next_lead) = (i > 0 && rs[i - 1] == Some(MoveRole::Lead), rs.get(i + 1) == Some(&Some(MoveRole::Lead)));
        for (edge, j) in [(!prev_lead, i.wrapping_sub(1)), (!next_lead, i + 1)] {
            if !edge || j >= path.moves.len() {
                continue;
            }
            runs += 1;
            let (Some(a), Some(b)) = (dir(i), dir(j)) else { continue };
            // The neighbour is a cut or a vertical arc's last/first chord.
            assert!(matches!(rs[j], Some(MoveRole::Cut | MoveRole::Descent { in_air: true })), "a lead meets a cut or a vertical arc: {:?}", rs[j]);
            assert!(a.0 * b.0 + a.1 * b.1 > 0.98, "tangent where the XY arc meets move {j}: {a:?} {b:?}");
        }
    }
    assert!(runs >= 2, "entry and exit were both checked");
    let w = judged(path, &area, &stock, true);
    assert!(!w.iter().any(Warning::blocks_post), "blocking {w:?}");
    let again = post_hand(Entry3D::Helix, true, &plan).2.expect("posts again");
    assert_eq!(path.moves.len(), again.path.0.moves.len());
    assert!(path.moves.iter().zip(&again.path.0.moves).all(|(m, n)| (m.from, m.to) == (n.from, n.to)), "deterministic");
}

/// A closed pocket no centre of the tool fits in (8 mm wide for a 10 mm
/// tool, the whole area under the stock) is refused by its widest piece
/// against the tool, as every pocket kind names it, never by the planner's
/// own "there is no legal cutter centre".
#[test]
fn a_pocket_narrower_than_the_tool_names_its_widest_piece() {
    let (area, stock) = (rect(-4.0, -20.0, 4.0, 20.0), rect(-100.0, -100.0, 100.0, 100.0));
    let e = run(&area, &stock, &params(Entry3D::Helix, None, true), true).err().unwrap_or_default();
    assert!(e.contains(crate::machining2d::NARROWER_THAN_TOOL), "{e}");
    assert!(e.contains("the widest piece at Z0.000 is 8.000 mm, narrower than the 10.000 mm tool"), "{e}");
    assert!(!e.contains("legal cutter centre"), "{e}");
}
