//! Tests of the trochoidal lanes (`troch.rs`): the medial line and the loops.

use super::shape::{Front, Shape};
use super::*;
use crate::geo2d::Loop;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let Ok(l) = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]) else { panic!("loop") };
    let Ok(r) = Region::new(vec![l]) else { panic!("region") };
    r
}

#[test]
fn a_channel_has_its_centre_line_and_a_square_has_none_long_enough() {
    let Ok(Some((line, c))) = medial(&rect(0.0, -1.0, 16.0, 1.0)) else { panic!("a channel") };
    assert!((c - 1.0).abs() < 1e-3, "{c}");
    assert!(line.iter().all(|p| p.y.abs() < 0.02), "{line:?}");
    assert!(length(&line) > 13.5, "{}", length(&line));
    let Ok(sq) = medial(&rect(0.0, 0.0, 20.0, 20.0)) else { panic!("square") };
    let short = sq.as_ref().is_none_or(|(l, _)| length(l) < 5.0);
    assert!(short, "{sq:?}");
}

/// The walk of `n` loops `adv` apart along a straight lane, run on.
fn walk(sh: &Shape, line: &Line, adv: f64, n: usize) -> Vec<Vec<Point2>> {
    let mut out: Vec<Vec<Point2>> = Vec::new();
    let mut last: Option<Front> = None;
    for k in 0..n {
        let Some(f) = sh.front(line, k as f64 * adv, adv.max(SAMPLE), adv) else { panic!("loop {k}") };
        let mut w = last.as_ref().map(Front::back).unwrap_or_default();
        w.extend(f.pts.iter().copied());
        out.push(w);
        last = Some(f);
    }
    out
}

#[test]
fn the_loops_stay_in_their_band_and_advance_climb() {
    for angle in [0.0f64, 37.0] {
        let (s, c) = angle.to_radians().sin_cos();
        loops_hold(Point2::new(c, s));
    }
}

fn loops_hold(t: Point2) {
    let line = Line::new(vec![Point2::new(0.0, 0.0), Point2::new(10.0 * t.x, 10.0 * t.y)]);
    let ws = walk(&Shape::new(1.0, true), &line, 0.5, 21);
    let along = |p: Point2| p.x * t.x + p.y * t.y;
    let across = |p: Point2| p.y * t.x - p.x * t.y;
    for w in &ws {
        assert!(w.iter().all(|&p| across(p).abs() <= 1.0 + 1e-5), "{w:?}");
    }
    // A front arc runs from the right wall to the left one, ahead.
    let arc = &ws[0];
    assert!(across(arc[0]) < 0.0 && across(arc[arc.len() - 1]) > 0.0 && arc.iter().any(|&p| along(p) > 0.8));
    // Each later piece runs on from the last one's end, back through
    // its cut to its start, and no chord of the lane crosses another.
    assert_eq!(ws[1][0], arc[arc.len() - 1]);
    assert!(ws[1].contains(&arc[0]));
    let all: Vec<Point2> = ws.iter().enumerate().flat_map(|(k, w)| w.iter().skip(usize::from(k > 0)).copied()).collect();
    let cross = |a: Point2, b: Point2, c: Point2, d: Point2| {
        let o = |p: Point2, q: Point2, r: Point2| (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
        let near = |p: Point2, q: Point2| dist(p, q) < 1e-9;
        let s = |p: Point2, q0: Point2, q1: Point2| if near(p, q0) || near(p, q1) { 0.0 } else { o(q0, q1, p) };
        let (oa, ob, oc, od) = (s(c, a, b), s(d, a, b), s(a, c, d), s(b, c, d));
        oa * ob < 0.0 && oc * od < 0.0
    };
    for i in 0..all.len() - 1 {
        for j in i + 2..all.len() - 1 {
            assert!(!cross(all[i], all[i + 1], all[j], all[j + 1]), "chords {i} and {j} cross");
        }
    }
}
