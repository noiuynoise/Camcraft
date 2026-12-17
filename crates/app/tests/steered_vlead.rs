//! Steered 2D Adaptive vertical leads through the app path: where the tool
//! comes down to the cut (or leaves it) in air it does so by a rapid down to
//! the arc's top and a quarter arc in the vertical plane, ending level at
//! the cut Z, tangent to the pass; the exit is the mirror.
//! - ACC-2: the seven-sided part in a square block, Outside.
//! - S: the same slab-free boss in a concave (U) stock.
//!
//! Each runs at three Z levels (top 5, bottom 0, step 5/3), generates with no
//! blocking verify warning, every in-air descent is a rapid and then an arc
//! in one vertical plane (no helix and no ramp in air), each level is entered
//! by an arc, and the program posts.
//! Tool d 10 (EM-1000-4FL).
//! Gate map: covers app::operation (generate, Steered arm),
//! motion::machining2d (adaptive_steered), sim::verify (warning).
//! Provenance: our own synthetic fixtures; no user part, no vendor material.

// The shared `viewer_case` support has fields (the viewer's) that this suite does not read.
#![allow(dead_code)]

#[path = "acceptance/support.rs"]
mod acceptance;
mod viewer_case;

use acceptance::fixture::{Fixture, acc2};
use acceptance::geom::rect;
use acceptance::lower::{Lowered, OP, lower, tool_name};
use camcraft_app::cl::{MoveKind, MoveRole, Toolpath};
use camcraft_app::commands::{CreateOperation, EditOperationParams, GenerateOperation};
use camcraft_app::model;
use camcraft_app::operation::OpParams;
use viewer_case::{Poly, Shape, base, world_for};

#[allow(dead_code, unused_imports)]
use acceptance::check::Check::{self, *};
#[allow(dead_code, unused_imports)]
use acceptance::fixture::Asks;

// The acceptance pin files name these at the crate root.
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

/// One Z-levelled fixture of `f`: top 5, bottom 0, step 5/3 (three levels).
fn levelled(f: Fixture) -> Fixture {
    Fixture { stepdown: 5.0 / 3.0, ..base(f, None) }
}

fn acc() -> Shape {
    let stock = rect(-44.0, -44.0, 44.0, 44.0);
    Shape { id: "ACC-2", name: "Seven-sided part in a square block", fixture: levelled(acc2()), stock_mesh: None, stock, keep: vec![] }
}

/// A boss in a concave (U) stock, the stock as its own mesh.
fn s() -> Shape {
    let boss = rect(-15.0, -22.0, 15.0, 0.0);
    let mut f = acc2();
    f.part.wall = boss.clone();
    f.stock = ((-35.0, -35.0), (35.0, 35.0));
    let u: Poly = vec![(-35.0, -35.0), (35.0, -35.0), (35.0, 35.0), (12.0, 35.0), (12.0, 12.0), (-12.0, 12.0), (-12.0, 35.0), (-35.0, 35.0)];
    Shape { id: "S", name: "concave (U) stock round a boss", fixture: levelled(f), stock_mesh: Some(u.clone()), stock: u, keep: vec![boss] }
}

/// The path, its warnings (text, blocks the post) and the post's verdict.
fn made(s: &Shape) -> (Toolpath, Vec<(String, bool)>, Result<usize, String>) {
    made_at(s, None)
}

/// As `made`, with both vertical lead radii set to `r` (0 = straight descents).
fn made_at(s: &Shape, r: Option<f64>) -> (Toolpath, Vec<(String, bool)>, Result<usize, String>) {
    let f = &s.fixture;
    let (world, mut h) = world_for(s);
    let Lowered { src, mut params, area } = lower(&world, f).unwrap_or_else(|e| panic!("{}: unsupported: {e}", s.id));
    if let (Some(r), OpParams::SteeredAdaptive2D { tune, .. }) = (r, &mut params) {
        (tune.vlead_in, tune.vlead_out) = (Some(r), Some(r));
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

/// The in-air descent runs of a path: `(first move, last move + 1)`.
fn air_runs(p: &Toolpath) -> Vec<(usize, usize)> {
    let air = |i: usize| p.role_of(i) == Some(MoveRole::Descent { in_air: true });
    let mut runs = Vec::new();
    let mut i = 0;
    while i < p.moves.len() {
        if !air(i) {
            i += 1;
            continue;
        }
        let s = i;
        while i < p.moves.len() && air(i) {
            i += 1;
        }
        runs.push((s, i));
    }
    runs
}

/// How far `p` is from the vertical plane through `a` and `b` (XY line).
fn off_plane(a: (f64, f64), b: (f64, f64), p: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len = dx.hypot(dy);
    if len < 1e-9 { (p.0 - a.0).hypot(p.1 - a.1) } else { ((p.0 - a.0) * dy - (p.1 - a.1) * dx).abs() / len }
}

/// XY heading of a move, `None` when it has no XY length.
fn heading(m: &camcraft_app::cl::Move) -> Option<(f64, f64)> {
    let (dx, dy) = (m.to.x - m.from.x, m.to.y - m.from.y);
    let l = dx.hypot(dy);
    (l > 1e-9).then(|| (dx / l, dy / l))
}

/// The Lead runs of a path: `(first move, last move + 1)`.
fn lead_runs(p: &Toolpath) -> Vec<(usize, usize)> {
    let mut runs: Vec<(usize, usize)> = Vec::new();
    for i in 0..p.moves.len() {
        if p.role_of(i) != Some(MoveRole::Lead) {
            continue;
        }
        match runs.last_mut() {
            Some(r) if r.1 == i => r.1 = i + 1,
            _ => runs.push((i, i + 1)),
        }
    }
    runs
}

/// Where an XY lead run joins its neighbours there is no kink: the move before
/// and the move after (the vertical arc's chord, or the pass's cut move) head
/// the way the XY chord next to them does (the fan's chords differ from the
/// tangent by half their own turn, so a small tolerance).
fn tangent_joins(id: &str, p: &Toolpath) {
    const TOL: f64 = 0.12; // radians; chord of the XY fan vs the tangent
    for (s, e) in lead_runs(p) {
        // (neighbour index, the XY move next to it, which side)
        let mut joins = Vec::new();
        if s > 0 {
            joins.push((s - 1, s, "before"));
        }
        if e < p.moves.len() {
            joins.push((e, e - 1, "after"));
        }
        for (i, j, name) in joins {
            let (outer, inner) = (&p.moves[i], &p.moves[j]);
            let (Some(a), Some(b)) = (heading(outer), heading(inner)) else { continue };
            let dot = a.0 * b.0 + a.1 * b.1;
            let kind = p.role_of(i);
            assert!(dot > TOL.cos(), "{id}: a kink {name} the XY lead run at {s}: move {i} ({kind:?}) turns {:.3} rad onto the lead", dot.clamp(-1.0, 1.0).acos());
            if matches!(kind, Some(MoveRole::Descent { in_air: true })) {
                let xy = (outer.to.x - outer.from.x).hypot(outer.to.y - outer.from.y);
                assert!((outer.to.z - outer.from.z).abs() <= 0.15 * xy, "{id}: the vertical arc at {i} meets the XY lead {name} steeply");
            }
        }
    }
}

fn check(s: &Shape) {
    let id = s.id;
    let (path, warnings, post) = made(s);
    let p = &path;
    let blocking: Vec<_> = warnings.iter().filter(|w| w.1).collect();
    assert!(blocking.is_empty(), "{id}: blocking warnings {blocking:?}");
    assert!(post.is_ok(), "{id}: post {post:?}");

    let runs = air_runs(p);
    assert!(!runs.is_empty(), "{id}: no in-air descent at all");
    let (mut entries, mut exits) = (0usize, 0usize);
    for &(s, e) in &runs {
        let run = &p.moves[s..e];
        assert!(run.iter().all(|mv| mv.kind == MoveKind::Feed), "{id}: a rapid or plunge inside the air run at {s}");
        let (a, b) = (run[0].from, run[run.len() - 1].to);
        // One vertical plane: no helix and no ramp turning sideways in air.
        for mv in run {
            let d = off_plane((a.x, a.y), (b.x, b.y), (mv.to.x, mv.to.y));
            assert!(d < 1e-6, "{id}: the air run at {s} leaves its vertical plane by {d} (a helix or a ramp in air)");
        }
        let falling = b.z < a.z;
        let xy = (b.x - a.x).hypot(b.y - a.y);
        if falling {
            entries += 1;
            // A rapid brings the tool to the arc's start, directly over it.
            let before = &p.moves[s - 1];
            assert!(before.kind == MoveKind::Rapid, "{id}: the entry at {s} is not preceded by a rapid");
            assert!((before.to.x - a.x).abs() < 1e-6 && (before.to.y - a.y).abs() < 1e-6 && (before.to.z - a.z).abs() < 1e-6, "{id}: the rapid does not end at the arc start at {s}");
            // Level and tangent at the cut: the last chord is nearly flat.
            let last = &run[run.len() - 1];
            let lxy = (last.to.x - last.from.x).hypot(last.to.y - last.from.y);
            if xy > 1e-6 {
                assert!((last.to.z - last.from.z).abs() <= 0.15 * lxy, "{id}: the arc at {s} meets the cut steeply");
            }
        } else {
            exits += 1;
            let first = &run[0];
            let fxy = (first.to.x - first.from.x).hypot(first.to.y - first.from.y);
            if xy > 1e-6 {
                assert!((first.to.z - first.from.z).abs() <= 0.15 * fxy, "{id}: the exit arc at {s} leaves the cut steeply");
            }
        }
        // Every chord stays within the arc's own height.
        assert!(run.iter().all(|mv| mv.to.z >= a.z.min(b.z) - 1e-9 && mv.to.z <= a.z.max(b.z) + 1e-9), "{id}: the air run at {s} leaves its height");
    }
    tangent_joins(id, p);
    let arcs = runs.iter().filter(|&&(s, e)| (p.moves[e - 1].to.x - p.moves[s].from.x).hypot(p.moves[e - 1].to.y - p.moves[s].from.y) > 1e-6).count();
    println!("{id}: moves {}, air runs {} (entries {entries}, exits {exits}, arcs {arcs}), notes {:?}", p.moves.len(), runs.len(), p.notes);
    // Three levels, each entered by an arc in air.
    assert!(arcs >= 3, "{id}: fewer than three arcs for three levels: {arcs}");
    assert!(entries >= 3, "{id}: fewer than three air entries for three levels: {entries}");
}

#[test]
#[ignore = "heavy lane (release): Steered vertical-arc leads at three levels - run with --release -- --ignored"]
fn steered_acc2_enters_and_leaves_in_air_by_a_vertical_arc_at_three_levels() {
    check(&acc());
}

#[test]
#[ignore = "heavy lane (release): Steered vertical-arc leads at three levels - run with --release -- --ignored"]
fn steered_s_enters_and_leaves_in_air_by_a_vertical_arc_at_three_levels() {
    check(&s());
}

/// What the plan leaves uncut and the rest it reports, as notes.
fn left_notes(p: &Toolpath) -> Vec<&String> {
    p.notes.iter().filter(|n| ["rest", "left", "unreach", "reach", "load is read"].iter().any(|k| n.contains(k))).collect()
}

/// The length of the cutting moves of `p`: an arc by its own length, not
/// its chord (the smoothing fit posts long arcs, and two postings of one
/// cut split them at different points).
fn cut_len(p: &Toolpath) -> f64 {
    (0..p.moves.len())
        .filter(|&i| p.role_of(i) == Some(MoveRole::Cut))
        .map(|i| {
            let m = &p.moves[i];
            let chord = (m.to.x - m.from.x).hypot(m.to.y - m.from.y);
            m.arc.and_then(|a| a.length(m.from, m.to)).filter(|l| l.is_finite() && *l >= chord).unwrap_or(chord)
        })
        .sum()
}

/// The arcs add no stock: what is left, the rest and the cut are those of
/// the straight descents (radius 0), the same plan.
#[test]
#[ignore = "heavy lane (release): Steered vertical-arc leads at three levels - run with --release -- --ignored"]
fn the_arcs_leave_no_more_stock_than_straight_descents() {
    for s in [acc(), s()] {
        let (on, _, _) = made_at(&s, None);
        let (off, _, _) = made_at(&s, Some(0.0));
        let (a, b) = (left_notes(&on), left_notes(&off));
        println!("{}: left/rest notes on {a:?}\n{}: off {b:?}\ncut length on {:.3}, off {:.3}", s.id, s.id, cut_len(&on), cut_len(&off));
        assert_eq!(a, b, "{}: the left-uncut / rest notes differ with arcs", s.id);
        // With XY leads on (default) the posted cut differs by about 0.01 mm
        // on ACC-2. Traced: not stock the leads cut. The same cut polyline is
        // posted with its vertices merged differently (e.g. 0.2 mm steps where
        // the other posting has 0.4 mm ones), so the chord sum differs; the
        // stock statement above is exact.
        assert!((cut_len(&on) - cut_len(&off)).abs() < 0.05, "{}: the cut differs: {} vs {}", s.id, cut_len(&on), cut_len(&off));
    }
}

