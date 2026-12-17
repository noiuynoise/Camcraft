//! Tests of the replan untangling. Provenance: our own tests.

use super::untangle::{untangle, Untangled};
use crate::cl::{Move, MoveKind, MoveRole, RoleSpan, Toolpath};
use crate::geometry::Point3;

const Z: f64 = 5.0;
const TOP: f64 = 7.5;
const LINK: f64 = 30.0;

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// A run: down at the first point, feeds through the rest at Z, up.
fn run(pts: &[(f64, f64)]) -> Vec<Move> {
    let mut m = Vec::new();
    let (x0, y0) = pts[0];
    m.push(Move::new(MoveKind::Rapid, p(x0, y0, LINK), p(x0, y0, TOP), None));
    m.push(Move::new(MoveKind::Plunge, p(x0, y0, TOP), p(x0, y0, Z), Some(300.0)));
    for w in pts.windows(2) {
        m.push(Move::new(MoveKind::Feed, p(w[0].0, w[0].1, Z), p(w[1].0, w[1].1, Z), Some(1000.0)));
    }
    let (xn, yn) = pts[pts.len() - 1];
    m.push(Move::new(MoveKind::Rapid, p(xn, yn, Z), p(xn, yn, LINK), None));
    m
}

/// The prior walk: a line along X at y = 0.
fn prior() -> Toolpath {
    Toolpath::new(run(&[(-10.0, 0.0), (10.0, 0.0)]))
}

fn crossing_pairs(a: &Toolpath, b: &Toolpath) -> usize {
    let on = |m: &&Move| m.kind == MoveKind::Feed && (m.from.z - Z).abs() < 1e-6 && (m.to.z - Z).abs() < 1e-6;
    let mut n = 0;
    for x in a.moves.iter().filter(on) {
        for y in b.moves.iter().filter(on) {
            let (a0, a1, b0, b1) = (x.from, x.to, y.from, y.to);
            let o = |p: Point3, q: Point3, r: Point3| (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
            if o(a0, a1, b0) * o(a0, a1, b1) < 0.0 && o(b0, b1, a0) * o(b0, b1, a1) < 0.0 {
                n += 1;
            }
        }
    }
    n
}

#[test]
fn a_replan_clear_of_the_walk_comes_back_as_it_was() {
    let more = Toolpath::new(run(&[(-5.0, 4.0), (5.0, 4.0), (5.0, 8.0)]));
    let (out, done) = untangle(&prior(), more.clone(), Z, TOP, LINK, Some(300.0));
    assert_eq!(done, Untangled::default());
    assert_eq!(out.moves, more.moves);
}

#[test]
fn a_run_across_the_walk_is_cut_from_after_its_last_crossing() {
    // Down at (0, -4), up across y = 0 to (0, 4), then along to (6, 4).
    let more = Toolpath::new(run(&[(0.0, -4.0), (0.0, 4.0), (6.0, 4.0), (6.0, 6.0)]));
    let (out, done) = untangle(&prior(), more, Z, TOP, LINK, Some(300.0));
    assert_eq!(done, Untangled { trimmed: 1, dropped: 0 });
    assert_eq!(crossing_pairs(&prior(), &out), 0);
    // The piece is entered by a plunge from the slab top at the crossing
    // move's end, and keeps the feeds after it.
    let plunge = out.moves.iter().find(|m| m.kind == MoveKind::Plunge).map(|m| (m.from, m.to));
    assert_eq!(plunge, Some((p(0.0, 4.0, TOP), p(0.0, 4.0, Z))));
    let feeds: Vec<(Point3, Point3)> = out.moves.iter().filter(|m| m.kind == MoveKind::Feed).map(|m| (m.from, m.to)).collect();
    assert_eq!(feeds, vec![(p(0.0, 4.0, Z), p(6.0, 4.0, Z)), (p(6.0, 4.0, Z), p(6.0, 6.0, Z))]);
}

#[test]
fn a_run_that_ends_on_its_crossing_is_dropped() {
    let more = Toolpath::new(run(&[(0.0, -4.0), (0.0, 4.0)]));
    let (out, done) = untangle(&prior(), more, Z, TOP, LINK, Some(300.0));
    assert_eq!(done, Untangled { trimmed: 0, dropped: 1 });
    assert!(out.moves.iter().all(|m| m.kind != MoveKind::Feed), "{:?}", out.moves);
}

#[test]
fn a_later_run_is_kept_clear_of_an_earlier_kept_run_too() {
    // Run 1 crosses the walk and keeps a piece along y = 4; run 2 crosses
    // that piece (not the walk) and is cut after it.
    let mut moves = run(&[(0.0, -4.0), (0.0, 4.0), (8.0, 4.0)]);
    moves.extend(run(&[(4.0, 2.0), (4.0, 6.0), (4.0, 9.0)]));
    let (out, done) = untangle(&prior(), Toolpath::new(moves), Z, TOP, LINK, Some(300.0));
    assert_eq!(done, Untangled { trimmed: 2, dropped: 0 });
    let feeds: Vec<(Point3, Point3)> = out.moves.iter().filter(|m| m.kind == MoveKind::Feed).map(|m| (m.from, m.to)).collect();
    assert_eq!(feeds, vec![(p(0.0, 4.0, Z), p(8.0, 4.0, Z)), (p(4.0, 6.0, Z), p(4.0, 9.0, Z))]);
}

#[test]
fn role_spans_follow_the_moves_they_tag() {
    let mut more = Toolpath::new(run(&[(0.0, -4.0), (0.0, 4.0), (6.0, 4.0), (6.0, 6.0)]));
    // Moves: 0 rapid, 1 plunge, 2 feed across, 3 feed, 4 feed, 5 rapid.
    more.roles = vec![RoleSpan { first: 2, last: 4, role: MoveRole::Cut }];
    let (out, _) = untangle(&prior(), more, Z, TOP, LINK, Some(300.0));
    let feeds: Vec<usize> = (0..out.moves.len()).filter(|&i| out.moves[i].kind == MoveKind::Feed).collect();
    assert_eq!(out.roles.len(), 1);
    assert_eq!((out.roles[0].first, out.roles[0].last), (feeds[0], feeds[1]));
}
