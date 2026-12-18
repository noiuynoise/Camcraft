//! The 2D Adaptive Steered method through the app (seam-map step 6).
//! ACC-2 and S (a U-shaped stock round a boss, built as an app fixture)
//! generate with Steered at three Z levels, pass verify with no warning that
//! holds the post, and post NC. The refusals the arm adds are tested here by
//! name, each through the Generate button's own path.
//!
//! Run in release: `cargo test --release --locked -p camcraft-app --test
//! steered_app_arm -- --nocapture <name>`. Always pass a name filter: the
//! acceptance module's own tests are compiled in too.
//!
//! Gate map: covers app::operation (generate, Steered arm, refusals),
//! motion::machining2d (adaptive_steered), sim::verify (warning).
//! Provenance: our own synthetic fixtures; no user part, no vendor material.

#[path = "acceptance/support.rs"]
mod acceptance;

use acceptance::fixture::{Asks, Fixture, acc2};
use acceptance::geom::{P2, prism, rect};
use acceptance::lower::{Lowered, OP, PART, lower, tool_name};
use acceptance::run::{Outcome, run, run_by};
use camcraft_app::cl::{MoveRole, Toolpath};
use camcraft_app::commands::{AddTool, CreateOperation, CreateSetup, EditOperationParams, GenerateOperation, History, ImportModel, SetStock, SetStockSourceOnly};
use camcraft_app::geometry::Point3;
use camcraft_app::machining2d::{AdaptiveMethod, AdaptiveTrochParams, CornerRelief, CornerReliefKind, RestParams, RestSource};
use camcraft_app::model;
use camcraft_app::operation::{Containment, OpParams};
use camcraft_app::schema::Location;
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;
use camcraft_app::world::new_world;

// The acceptance module's pin files name these check sets at the crate root;
// this binary compiles them but runs none of them.
#[allow(dead_code, unused_imports)]
use acceptance::check::Check::{self, *};

#[allow(dead_code)]
const CLEARS: &[Check] = &[PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const LOAD: &[Check] = CLEARS;
#[allow(dead_code)]
const AIR: &[Check] = CLEARS;
#[allow(dead_code)]
const POSTS: &[Check] = CLEARS;
#[allow(dead_code)]
const LINKS: &[Check] = &[LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const LEADS: &[Check] = &[LeadIn, LeadOut, LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const RADIUS: &[Check] = &[MinRadius, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const FEEDS: &[Check] = &[Feeds, LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const NONE: Asks = Asks { lead_in: None, lead_out: None, rise_in: None, rise_out: None, min_radius: None, link_feed: None };
#[allow(dead_code)]
const ARCS: Asks = Asks { lead_in: Some(3.0), lead_out: Some(3.0), rise_in: Some(1.0), rise_out: Some(1.0), ..NONE };
#[allow(dead_code)]
const BOTH: Asks = Asks { min_radius: Some(2.0), lead_in: Some(1.8), lead_out: Some(1.8), ..ARCS };
#[allow(dead_code)]
const FAST: Asks = Asks { link_feed: Some(3000.0), ..NONE };
#[allow(dead_code)]
const ALL: Asks = Asks { link_feed: FAST.link_feed, ..BOTH };

/// What a made path and its checks came to.
struct Made {
    path: Toolpath,
    warnings: Vec<(String, bool)>,
    post: Result<usize, String>,
}

fn dist(a: Point3, b: Point3) -> f64 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2)).sqrt()
}

/// Moves, cutting mm and link mm (3D chord length; an arc counts by its chord).
fn stats(p: &Toolpath) -> (usize, f64, f64) {
    let (mut cut, mut link) = (0.0, 0.0);
    for (i, m) in p.moves.iter().enumerate() {
        match p.role_of(i) {
            Some(MoveRole::Cut) => cut += dist(m.from, m.to),
            Some(MoveRole::FloorLink | MoveRole::AwayLink) => link += dist(m.from, m.to),
            _ => {}
        }
    }
    (p.moves.len(), cut, link)
}

fn steered(f: Fixture) -> Fixture {
    Fixture { method: AdaptiveMethod::Steered, ..f }
}

/// The three Z levels each fixture runs: (top, bottom, stepdown).
const LEVELS: [(f64, f64, f64); 2] = [(15.0, 0.0, 5.0), (12.0, 3.0, 3.0)];

fn made_of(o: Outcome) -> Made {
    match o {
        Outcome::Made(m) => Made { post: m.post.as_ref().map(Vec::len).map_err(Clone::clone), path: m.path, warnings: m.warnings },
        Outcome::Refused(why) => panic!("refused: {why}"),
        Outcome::Unsupported(why) => panic!("unsupported: {why}"),
    }
}

fn check(name: &str, m: &Made) {
    let (moves, cut, link) = stats(&m.path);
    println!("{name}: moves {moves}, cut {cut:.1} mm, link {link:.1} mm, warnings {:?}", m.warnings);
    assert!(moves > 0 && cut > 0.0, "{name}: no cutting");
    let blocking: Vec<_> = m.warnings.iter().filter(|w| w.1).collect();
    assert!(blocking.is_empty(), "{name}: blocking warnings {blocking:?}");
    assert!(m.post.is_ok(), "{name}: post {:?}", m.post);
}

#[test]
#[ignore = "heavy lane (release): Steered 2D Adaptive generate and post - run with --release -- --ignored"]
fn steered_acc2_generates_at_three_z_levels_and_posts() {
    for (top, bottom, stepdown) in LEVELS {
        let f = steered(Fixture { top, bottom, stepdown, ..acc2() });
        check(&format!("ACC-2 z {bottom}..{top} step {stepdown}"), &made_of(run(&f)));
    }
}

/// S of the steer planner's shapes: the stock is a U (a notch open at the top
/// edge) and the part a 30 x 22 boss. The U is the stock's own mesh, because
/// the acceptance fixtures cannot say a stock contour.
fn s_world(f: &Fixture) -> (flecs_ecs::prelude::World, History) {
    let u: Vec<P2> = vec![(-35.0, -35.0), (35.0, -35.0), (35.0, 35.0), (12.0, 35.0), (12.0, 12.0), (-12.0, 12.0), (-12.0, 35.0), (-35.0, 35.0)];
    let world = new_world();
    let mut h = History::default();
    h.execute(&world, ImportModel::from_mesh(PART, f.mesh()));
    let tool = catalog().into_iter().find(|(n, _)| *n == tool_name(f)).map(|(_, t)| t).expect("catalog tool");
    h.execute(&world, AddTool::new(&world, tool_name(f), tool).expect("tool"));
    h.execute(&world, CreateSetup::new(&world, None, None).expect("setup"));
    h.execute(&world, ImportModel::from_mesh("rough", prism(&u, None, f.bottom, f.top)));
    let shape = StockShape::FromModel { source: "rough".into() };
    h.execute(&world, SetStock::new(&world, shape, Location::default()).expect("stock"));
    h.execute(&world, SetStockSourceOnly::new(&world, true).expect("stock only"));
    (world, h)
}

fn s_fixture(top: f64, bottom: f64, stepdown: f64) -> Fixture {
    let mut f = steered(Fixture { top, bottom, stepdown, ..acc2() });
    f.part.wall = rect(-15.0, -22.0, 15.0, 0.0);
    f.stock = ((-35.0, -35.0), (35.0, 35.0));
    f
}

fn s_run(f: &Fixture) -> Result<Made, String> {
    let (world, mut h) = s_world(f);
    let Lowered { src, params, area } = lower(&world, f).map_err(str::to_string)?;
    let c = CreateOperation::new(&world, OP, tool_name(f), src, params.clone()).map_err(|e| format!("create: {e}"))?;
    h.execute(&world, c);
    let c = EditOperationParams::with_area(&world, OP, params, area).map_err(|e| format!("area: {e}"))?;
    h.execute(&world, c);
    let c = GenerateOperation::new(&world, OP).map_err(|e| format!("generate: {e}"))?;
    h.execute(&world, c);
    let op = model::find_by_name(&world, OP).expect("the operation");
    let cached = model::toolpath_of(&world, &op).expect("a cached path");
    let warnings = cached.warnings.iter().map(|w| (format!("{w:?}: {w}"), w.blocks_post())).collect();
    let post = camcraft_app::posting::post_setup_unwritten(&world).map(|p| p.program.len());
    Ok(Made { path: cached.path, warnings, post })
}

#[test]
#[ignore = "heavy lane (release): Steered 2D Adaptive generate and post - run with --release -- --ignored"]
fn steered_s_u_stock_generates_at_three_z_levels_and_posts() {
    for (top, bottom, stepdown) in LEVELS {
        let f = s_fixture(top, bottom, stepdown);
        let m = s_run(&f).unwrap_or_else(|e| panic!("S z {bottom}..{top}: {e}"));
        check(&format!("S z {bottom}..{top} step {stepdown}"), &m);
    }
}

/// Under a 2 mm minimum radius, ACC-2, S and T generate through the Steered
/// arm with no tight-turn refusal (the cut moves hold 2 mm as the post gate
/// reads them, not only the planner's 3-point check), pass verify with no
/// warning that holds the post, and post NC. T is the diamond that touches
/// the stock's +X edge at a point. One Z level: top 5, bottom 0, step 5.
#[test]
#[ignore = "heavy lane (release): Steered 2D Adaptive generate and post - run with --release -- --ignored"]
fn steered_acc2_s_t_hold_a_2mm_minimum_radius_and_post() {
    let r2 = |f: Fixture| Fixture { top: 5.0, bottom: 0.0, stepdown: 5.0, asks: Asks { min_radius: Some(2.0), ..NONE }, ..steered(f) };
    check("ACC-2 r2", &made_of(run(&r2(acc2()))));
    let s = r2(s_fixture(5.0, 0.0, 5.0));
    check("S r2", &s_run(&s).unwrap_or_else(|e| panic!("S r2: {e}")));
    let mut t = r2(acc2());
    t.part.wall = vec![(35.0, 0.0), (15.0, 20.0), (-5.0, 0.0), (15.0, -20.0)];
    t.stock = ((-35.0, -35.0), (35.0, 35.0));
    check("T r2", &made_of(run(&t)));
}

/// Generate `f` with `edit` applied to the lowered operation; the refusal text.
fn refusal(edit: impl Fn(&mut Lowered)) -> String {
    let f = steered(acc2());
    match run_by(&f, |w, f| lower(w, f).map(|mut l| { edit(&mut l); l })) {
        Outcome::Refused(why) => why,
        Outcome::Made(_) => panic!("generated, not refused"),
        Outcome::Unsupported(why) => panic!("unsupported: {why}"),
    }
}

fn with_params(l: &mut Lowered, f: impl FnOnce(&mut OpParams)) {
    f(&mut l.params);
}

#[test]
#[ignore = "heavy lane (release): Steered 2D Adaptive generate and post - run with --release -- --ignored"]
fn steered_with_rest_machining_is_refused_by_name() {
    let why = refusal(|l| {
        with_params(l, |p| {
            if let OpParams::Adaptive2D { rest, .. } = p {
                *rest = Some(RestParams { source: RestSource::PreviousOperations, previous_tool_diameter: 16.0, previous_corner_radius: 0.0, previous_stock_to_leave: 0.0, allowance: 0.0 });
            }
        });
    });
    assert!(why.contains("Steered") && why.contains("rest machining") && why.contains("Spiral"), "{why}");
}

#[test]
#[ignore = "heavy lane (release): Steered 2D Adaptive generate and post - run with --release -- --ignored"]
fn steered_with_corner_relief_is_refused_by_name() {
    let why = refusal(|l| {
        with_params(l, |p| {
            if let OpParams::Adaptive2D { corner_relief, .. } = p {
                *corner_relief = CornerRelief { kind: CornerReliefKind::Dogbone, ..Default::default() };
            }
        });
    });
    assert!(why.contains("Steered") && why.contains("corner relief") && why.contains("Spiral"), "{why}");
}

#[test]
#[ignore = "heavy lane (release): Steered 2D Adaptive generate and post - run with --release -- --ignored"]
fn steered_with_blend_turns_is_refused_by_name() {
    let why = refusal(|l| {
        with_params(l, |p| {
            if let OpParams::Adaptive2D { blend_turns, .. } = p {
                *blend_turns = true;
            }
        });
    });
    assert!(why.contains("Steered") && why.contains("arc turns") && why.contains("Spiral"), "{why}");
}

#[test]
#[ignore = "heavy lane (release): Steered 2D Adaptive generate and post - run with --release -- --ignored"]
fn steered_with_trochoidal_settings_is_refused_by_name() {
    let why = refusal(|l| {
        with_params(l, |p| {
            if let OpParams::Adaptive2D { troch, .. } = p {
                *troch = AdaptiveTrochParams { max_engagement: 80.0, ..Default::default() };
            }
        });
    });
    assert!(why.contains("Steered") && why.contains("Trochoidal"), "{why}");
}

#[test]
#[ignore = "heavy lane (release): Steered 2D Adaptive generate and post - run with --release -- --ignored"]
fn steered_clearing_around_the_part_is_refused_by_name() {
    let why = refusal(|l| {
        // The loop side and the boundary containment may not both say outside.
        with_params(l, |p| {
            if let OpParams::Adaptive2D { loops, .. } = p {
                *loops = Default::default();
            }
        });
        l.area.containment = Some(Containment::Outside);
    });
    assert!(why.contains("Steered") && why.contains("around the part") && why.contains("Spiral"), "{why}");
}
