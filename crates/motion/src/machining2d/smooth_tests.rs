//! Tests of the smoothing fit (`smooth`): a straight run posts as one
//! line, a tessellated arc as arcs, a wall refuses what leaves the area,
//! a backstep is never merged over, and a merged line that crosses
//! another feed goes back to its chords. Ours.

use std::f64::consts::TAU;

use super::super::arc_cross::post_crossing_free;
use super::super::arc_proof::tests::{disc, ring};
use super::super::arcs::push_segs;
use super::*;
use crate::cl::{MoveKind, PathBuilder};
use crate::geometry::Point3;

fn p(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

/// The points a walk posts, past its start.
fn ends(segs: &[Seg]) -> Vec<Point2> {
    segs.iter()
        .flat_map(|s| match s {
            Seg::Line(q) => q.clone(),
            Seg::Arc { to, .. } => vec![*to],
        })
        .collect()
}

/// Every vertex of `pass` stands within `tol` of the posted walk.
fn hugs(pass: &[Point2], segs: &[Seg], tol: f64) -> bool {
    let mut b = PathBuilder::new(Point3::new(pass[0].x, pass[0].y, 0.0));
    push_segs(&mut b, segs, 0.0, 100.0);
    let path = b.finish();
    let chords: Vec<(Point2, Point2)> = path.moves.iter().flat_map(|m| m.chords(1e-5)).collect();
    pass.iter().all(|v| chords.iter().any(|(a, c)| super::super::arcs::chord_dev(*v, *a, *c) <= tol + 2e-5))
}

/// The junction turn of the tests' tool: 10 mm, 1 mm load, the default
/// tolerance, a wall cut to size.
fn jt() -> f64 {
    budget(SMOOTH_WIDTH_ERR, 0.0, 5.0, 1.0).1
}

/// The budget holds the cut width to the tolerance: twice the position
/// and the junction's swing together, for a light cut, a heavy cut and a
/// slot. The position stays at the wall's budget unless stock is left.
#[test]
fn the_budget_holds_the_cut_width_to_the_tolerance() {
    for err in [0.001, 0.05, 0.127, SMOOTH_WIDTH_ERR_MAX] {
        for stock in [0.0, 0.05, 0.5] {
            for (r, load) in [(5.0, 0.2), (5.0, 1.0), (5.0, 5.0), (5.0, 8.0), (1.5, 0.3), (10.0, 2.0)] {
                let (tol, t) = budget(err, stock, r, load);
                let w = f64::min(load, r);
                let ahead = (w * (2.0 * r - w)).sqrt();
                // The width cut right after a turn of t into the stock.
                let swing = w * t.cos() + ahead * t.sin() - w;
                assert!(tol > 0.0 && t >= 0.0 && 2.0 * tol + swing <= err + 1e-12, "err {err} stock {stock} r {r} load {load}: {tol} mm, {t} rad");
                assert!(tol <= f64::max(SMOOTH_TOL, stock * 0.25) + 1e-15 && tol <= SMOOTH_TOL_MAX);
            }
        }
    }
    let (tol, t) = budget(0.05, 0.0, 5.0, 1.0);
    assert!((tol - SMOOTH_TOL).abs() < 1e-15 && (t - 0.045 / 3.0).abs() < 1e-12, "{tol} {t}");
    assert_eq!(budget(0.1, 1.0, 5.0, 1.0).0, 0.025);
    // A cut as light as a hair still turns no more than the in-cut law.
    assert!(budget(0.25, 0.0, 5.0, 1e-6).1 <= 5.0f64.to_radians() + 1e-12);
    assert_eq!(budget(0.05, 0.0, 0.0, 1.0).1, 0.0);
    assert_eq!(budget(f64::NAN, 0.0, 5.0, 1.0), budget(SMOOTH_WIDTH_ERR, 0.0, 5.0, 1.0));
}

fn straight(n: usize) -> Vec<Point2> {
    (0..=n).map(|k| p(-4.0 + 0.2 * k as f64, 1.0)).collect()
}

#[test]
fn a_straight_run_posts_as_one_line() {
    let legal = disc(0.0, 0.0, 10.0, 720);
    let pass = straight(40);
    let mut t = ProofTally::default();
    let segs = fit_smooth(&pass, SMOOTH_TOL, jt(), &legal, &mut t);
    assert_eq!(ends(&segs), vec![pass[40]], "{segs:?}");
    assert_eq!((t.merged, t.arcs), (1, 0));
}

#[test]
fn a_ring_posts_as_arcs_inside_the_budget() {
    let legal = disc(0.0, 0.0, 10.0, 720);
    let pass = ring(6.0);
    let mut t = ProofTally::default();
    let segs = fit_smooth(&pass, SMOOTH_TOL, jt(), &legal, &mut t);
    assert!(segs.iter().all(|s| matches!(s, Seg::Arc { .. })), "{segs:?}");
    assert!(segs.len() <= 4 && t.arcs == segs.len(), "{} arcs", segs.len());
    assert!(hugs(&pass, &segs, SMOOTH_TOL));
}

/// A line into an easing curve (the steered pass's shape): few pieces,
/// every vertex inside the budget, every junction inside the law.
#[test]
fn a_line_into_an_easing_curve_posts_as_few_pieces() {
    let legal = disc(0.0, 0.0, 60.0, 720);
    let mut pass = vec![p(-30.0, 0.0)];
    let (mut at, mut heading) = (p(-30.0, 0.0), 0.0f64);
    for k in 0..400 {
        // Straight for 20 mm, then the curvature grows to 1/8 mm.
        let kappa = if k < 100 { 0.0 } else { ((k - 100) as f64 / 300.0) / 8.0 };
        heading += kappa * 0.2;
        at = p(at.x + 0.2 * heading.cos(), at.y + 0.2 * heading.sin());
        pass.push(at);
    }
    let mut t = ProofTally::default();
    let segs = fit_smooth(&pass, SMOOTH_TOL, jt(), &legal, &mut t);
    let n = ends(&segs).len();
    assert!(n <= 40, "{n} pieces for 400 chords");
    assert!(t.merged >= 1 && t.arcs >= 3, "{t:?}");
    assert!(hugs(&pass, &segs, SMOOTH_TOL));
    // The junction law on the posted walk.
    let mut b = PathBuilder::new(Point3::new(pass[0].x, pass[0].y, 0.0));
    push_segs(&mut b, &segs, 0.0, 100.0);
    let path = b.finish();
    let dirs: Vec<(Point2, Point2)> = path
        .moves
        .iter()
        .map(|m| {
            let cs = m.chords(1e-6);
            let (first, last) = (cs[0], cs[cs.len() - 1]);
            (sub(first.1, first.0), sub(last.1, last.0))
        })
        .collect();
    for w in dirs.windows(2) {
        assert!(turn(w[0].1, w[1].0) <= 0.2 / 8.0 + jt(), "junction turns {}", turn(w[0].1, w[1].0));
    }
}

#[test]
fn a_piece_that_leaves_the_area_stays_chords() {
    // A straight run along a wall that bows in between its ends: the
    // line would cut the corner off the area.
    let legal = disc(0.0, 0.0, 10.0, 720);
    let wall: Vec<Point2> = (0..=40).map(|k| {
        let a = -0.2 + 0.01 * k as f64;
        p(10.0 * a.cos(), 10.0 * a.sin())
    }).collect();
    let mut t = ProofTally::default();
    let segs = fit_smooth(&wall, SMOOTH_TOL, jt(), &legal, &mut t);
    assert_eq!(ends(&segs), wall[1..].to_vec(), "on the wall: the plan's own chords");
    assert_eq!((t.merged, t.arcs), (0, 0));
}

#[test]
fn a_backstep_is_never_merged_over() {
    let legal = disc(0.0, 0.0, 10.0, 720);
    let pass = vec![p(0.0, 0.0), p(1.0, 0.0), p(2.0, 0.0), p(1.5, 0.0), p(3.0, 0.0), p(4.0, 0.0)];
    let mut t = ProofTally::default();
    let segs = fit_smooth(&pass, SMOOTH_TOL, jt(), &legal, &mut t);
    let e = ends(&segs);
    assert!(e.contains(&p(2.0, 0.0)) && e.contains(&p(1.5, 0.0)), "{e:?}");
}

#[test]
fn a_corner_is_never_rounded_off() {
    let legal = disc(0.0, 0.0, 10.0, 720);
    let mut pass: Vec<Point2> = (0..=20).map(|k| p(0.2 * k as f64, 0.0)).collect();
    pass.extend((1..=20).map(|k| p(4.0, 0.2 * k as f64)));
    let mut t = ProofTally::default();
    let segs = fit_smooth(&pass, SMOOTH_TOL, jt(), &legal, &mut t);
    assert_eq!(ends(&segs), vec![p(4.0, 0.0), p(4.0, 4.0)]);
}

/// The crossing law: a merged line crossed by a feed at its plane goes
/// back to its chords; the same feed a plane higher leaves it merged.
#[test]
fn a_merged_line_crossed_at_its_plane_is_given_up() {
    let legal = disc(0.0, 0.0, 10.0, 720);
    // A run that sags 1 um in its middle: the line passes over a feed that
    // touches the run's own chords only at their shared vertex.
    let pass: Vec<Point2> = (0..=10).map(|k| p(-1.0 + 0.2 * k as f64, if k == 5 { -0.001 } else { 0.0 })).collect();
    let mut t = ProofTally::default();
    let runs = vec![fit_smooth(&pass, SMOOTH_TOL, jt(), &legal, &mut t)];
    assert_eq!(t.merged, 1, "{runs:?}");
    let post_at = |dz: f64| {
        move |b: &mut PathBuilder, runs: Option<&[Vec<Seg>]>| {
            let Some(segs) = runs.and_then(|r| r.first()) else { return };
            push_segs(b, segs, -1.0, 500.0);
            b.push(MoveKind::Rapid, Point3::new(-0.05, -0.0005, 5.0), None);
            b.push(MoveKind::Feed, Point3::new(-0.05, -0.0005, -1.0 + dz), Some(100.0));
            b.push(MoveKind::Feed, Point3::new(0.05, 0.0005, -1.0 + dz), Some(500.0));
        }
    };
    let start = Point3::new(pass[0].x, pass[0].y, -1.0);
    let mut t2 = t;
    let path = post_crossing_free(PathBuilder::new(start), std::slice::from_ref(&pass), runs.clone(), &mut t2, post_at(0.0));
    assert_eq!((t2.merged, t2.crossed), (0, 1), "{t2:?}");
    assert!(crate::verify::crossed_pairs(&path, 0.01).is_empty());
    let mut t3 = t;
    let path = post_crossing_free(PathBuilder::new(start), &[pass], runs, &mut t3, post_at(1.0));
    assert_eq!((t3.merged, t3.crossed), (1, 0));
    assert_eq!(path.moves.iter().filter(|m| m.kind == MoveKind::Feed && m.to.z == m.from.z).count(), 2);
    let _ = TAU;
}

/// A link's level run posts as one move; its climb and its descent keep
/// every step, so a later landing beside them reads the same depths.
#[test]
fn a_link_profile_thins_its_level_run_only() {
    let mut prof = vec![(p(0.0, 0.0), 0.0), (p(0.0, 0.0), 0.3)];
    prof.extend((1..=20).map(|k| (p(0.5 * k as f64, 0.0), 0.3)));
    prof.extend((1..=5).map(|k| (p(10.0 + 0.2 * k as f64, 0.0), 0.3 - 0.06 * k as f64)));
    let thin = thin_profile(&prof, SMOOTH_TOL);
    // Start, the lift, the far end of the level run, then the five steps down.
    assert_eq!(thin.len(), 8, "{thin:?}");
    assert_eq!(thin[2], (p(10.0, 0.0), 0.3));
    assert_eq!(&thin[3..], &prof[prof.len() - 5..]);
}
