//! Steered 2D Adaptive XY leads through the app path: every vertical lead arc
//! may carry a quarter arc at the cut Z (role `Lead`, the cut feed) that
//! meets the pass tangentially. On by default (0.1 D); `xy_lead = 0` posts
//! none and says so in a note.
//! Shapes: ACC-2 (seven-sided part in a block) and S (boss in a U stock),
//! three Z levels, tool d 10.
//! Gate map: covers app::operation (generate, Steered arm),
//! motion::machining2d (adaptive_steered), sim::verify (warning).
//! Provenance: our own synthetic fixtures; no user part, no vendor material.

#![allow(dead_code)]

#[path = "acceptance/support.rs"]
mod acceptance;
mod viewer_case;

use acceptance::fixture::{Fixture, acc2};
use acceptance::geom::rect;
use acceptance::lower::{Lowered, OP, lower, tool_name};
use camcraft_app::cl::{MoveRole, Toolpath};
use camcraft_app::commands::{CreateOperation, EditOperationParams, GenerateOperation};
use camcraft_app::model;
use camcraft_app::operation::OpParams;
use viewer_case::{Poly, Shape, base, world_for};

#[allow(dead_code, unused_imports)]
use acceptance::check::Check::{self, *};
#[allow(dead_code, unused_imports)]
use acceptance::fixture::Asks;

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

fn levelled(f: Fixture) -> Fixture {
    Fixture { stepdown: 5.0 / 3.0, ..base(f, None) }
}

fn acc() -> Shape {
    let stock = rect(-44.0, -44.0, 44.0, 44.0);
    Shape { id: "ACC-2", name: "Seven-sided part in a square block", fixture: levelled(acc2()), stock_mesh: None, stock, keep: vec![] }
}

fn s() -> Shape {
    let boss = rect(-15.0, -22.0, 15.0, 0.0);
    let mut f = acc2();
    f.part.wall = boss.clone();
    f.stock = ((-35.0, -35.0), (35.0, 35.0));
    let u: Poly = vec![(-35.0, -35.0), (35.0, -35.0), (35.0, 35.0), (12.0, 35.0), (12.0, 12.0), (-12.0, 12.0), (-12.0, 35.0), (-35.0, 35.0)];
    Shape { id: "S", name: "concave (U) stock round a boss", fixture: levelled(f), stock_mesh: Some(u.clone()), stock: u, keep: vec![boss] }
}

type Made = (Toolpath, Vec<(String, bool)>, Result<usize, String>);

/// The path, its warnings (text, blocks the post) and the post's verdict,
/// with the XY lead radius `xy` (None = the default).
fn made(s: &Shape, xy: Option<f64>) -> Made {
    let f = &s.fixture;
    let (world, mut h) = world_for(s);
    let Lowered { src, mut params, area } = lower(&world, f).unwrap_or_else(|e| panic!("{}: unsupported: {e}", s.id));
    if let OpParams::SteeredAdaptive2D { tune, .. } = &mut params {
        tune.xy_lead = xy;
    }
    h.execute(&world, CreateOperation::new(&world, OP, tool_name(f), src, params.clone()).unwrap_or_else(|e| panic!("{}: create: {e}", s.id)));
    h.execute(&world, EditOperationParams::with_area(&world, OP, params, area).unwrap_or_else(|e| panic!("{}: area: {e}", s.id)));
    h.execute(&world, GenerateOperation::new(&world, OP).unwrap_or_else(|e| panic!("{}: refused: {e}", s.id)));
    let op = model::find_by_name(&world, OP).expect("the operation");
    let cached = model::toolpath_of(&world, &op).expect("a cached path");
    let warnings = cached.warnings.iter().map(|w| (format!("{w:?}: {w}"), w.blocks_post())).collect();
    let post = camcraft_app::posting::post_setup_unwritten(&world).map(|p| p.program.lines().count());
    (cached.path, warnings, post)
}

fn lead_idx(p: &Toolpath) -> Vec<usize> {
    (0..p.moves.len()).filter(|&i| p.role_of(i) == Some(MoveRole::Lead)).collect()
}

/// Runs of consecutive Lead moves.
fn lead_runs(p: &Toolpath) -> usize {
    let idx = lead_idx(p);
    idx.iter().enumerate().filter(|&(k, &i)| k == 0 || idx[k - 1] + 1 != i).count()
}

/// The count in the note "N XY leads do not fit: ...", 0 when there is none.
fn xy_misfits(p: &Toolpath) -> usize {
    p.notes.iter().filter(|n| n.contains("XY leads do not fit")).filter_map(|n| n.split("adaptive (steered): ").nth(1)?.split_whitespace().next()?.parse::<usize>().ok()).sum()
}

fn steered_checks(s: &Shape) {
    let id = s.id;
    let (p, warnings, post) = made(s, None);
    let blocking: Vec<_> = warnings.iter().filter(|w| w.1).collect();
    assert!(blocking.is_empty(), "{id}: blocking warnings {blocking:?}");
    assert!(post.is_ok(), "{id}: post {post:?}");

    let idx = lead_idx(&p);
    assert!(!idx.is_empty(), "{id}: no Lead move at all (XY leads are on by default); notes {:?}", p.notes);
    // The cut levels and the cut feed.
    let cuts: Vec<usize> = (0..p.moves.len()).filter(|&i| p.role_of(i) == Some(MoveRole::Cut)).collect();
    let mut levels: Vec<f64> = cuts.iter().map(|&i| p.moves[i].to.z).collect();
    levels.sort_by(f64::total_cmp);
    levels.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    let feed = p.moves[cuts[0]].feed;
    for &i in &idx {
        let m = &p.moves[i];
        assert!((m.from.z - m.to.z).abs() < 1e-6, "{id}: Lead move {i} changes Z");
        assert!(levels.iter().any(|z| (z - m.to.z).abs() < 1e-6), "{id}: Lead move {i} at Z {} is not at a cut level {levels:?}", m.to.z);
        assert_eq!(m.feed, feed, "{id}: Lead move {i} is not at the cut feed");
    }
    println!("{id}: XY fit: {} Lead runs, {} XY misfit(s) noted, {} Lead moves; notes {:?}", lead_runs(&p), xy_misfits(&p), idx.len(), p.notes);

    // Deterministic.
    let (again, _, _) = made(s, None);
    assert_eq!(p.moves.len(), again.moves.len(), "{id}: the path differs between two runs");
    for (i, (a, b)) in p.moves.iter().zip(&again.moves).enumerate() {
        assert!(a == b, "{id}: move {i} differs between two runs");
    }
}

fn zero_checks(s: &Shape) {
    let id = s.id;
    let (p, warnings, post) = made(s, Some(0.0));
    let blocking: Vec<_> = warnings.iter().filter(|w| w.1).collect();
    assert!(blocking.is_empty(), "{id}: blocking warnings {blocking:?}");
    assert!(post.is_ok(), "{id}: post {post:?}");
    assert!(lead_idx(&p).is_empty(), "{id}: Lead moves with an XY lead radius of 0");
    assert!(p.notes.iter().any(|n| n.contains("XY lead radius 0")), "{id}: no 'XY lead radius 0' note: {:?}", p.notes);
}

#[test]
#[ignore = "heavy lane (release): Steered XY leads - run with --release -- --ignored"]
fn steered_acc2_has_xy_leads_at_the_cut_level_and_feed() {
    steered_checks(&acc());
}

#[test]
#[ignore = "heavy lane (release): Steered XY leads - run with --release -- --ignored"]
fn steered_s_has_xy_leads_at_the_cut_level_and_feed() {
    steered_checks(&s());
}

#[test]
#[ignore = "heavy lane (release): Steered XY leads - run with --release -- --ignored"]
fn steered_acc2_xy_lead_radius_zero_posts_no_xy_arcs() {
    zero_checks(&acc());
}

#[test]
#[ignore = "heavy lane (release): Steered XY leads - run with --release -- --ignored"]
fn steered_s_xy_lead_radius_zero_posts_no_xy_arcs() {
    zero_checks(&s());
}
