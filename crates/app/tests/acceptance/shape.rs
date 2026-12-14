//! What the moves say by their order and shape, with no stock: the walks
//! (runs of cutting feed), the arcs onto and off them, the tightest turn.
//! Provenance: the circle through three points on a curve (elementary
//! geometry); a tangent arc on and off the cut is handbook practice; ours.

use super::cut::{Bite, Use};
use super::geom::P2;
use camcraft_app::cl::{Move, Toolpath};

/// A lead joins its walk within this angle (degrees).
const TANGENT: f64 = 5.0;

/// The turn is read over this much path on each side of a point (mm).
const SPAN: f64 = 0.25;

/// A run of cutting feed, `first..=last`, its leads not counted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Walk {
    pub first: usize,
    pub last: usize,
}

pub fn walks(uses: &[Use]) -> Vec<Walk> {
    let mut out: Vec<Walk> = Vec::new();
    for (i, _) in uses.iter().enumerate().filter(|(_, u)| **u == Use::Cut) {
        match out.last_mut() {
            Some(w) if w.last + 1 == i => w.last = i,
            _ => out.push(Walk { first: i, last: i }),
        }
    }
    out
}

/// The unit tangent of `m` at its start (`end` false) or its end.
fn tangent(m: &Move, end: bool) -> Option<P2> {
    let d = match m.arc {
        Some(a) => {
            let p = if end { m.to } else { m.from };
            let (x, y) = (p.x - a.center.x, p.y - a.center.y);
            if a.ccw { (-y, x) } else { (y, -x) }
        }
        None => (m.to.x - m.from.x, m.to.y - m.from.y),
    };
    let l = d.0.hypot(d.1);
    (l > 1e-9).then(|| (d.0 / l, d.1 / l))
}

/// Why the lead `lead`, joined to the cut `cut`, is no tangent arc of the
/// asked radius. `onto`: it runs onto the cut, else off it.
fn lead_fault(lead: &Move, cut: &Move, onto: bool, radius: Option<f64>) -> Option<String> {
    let Some(a) = lead.arc else { return Some("a straight lead, not an arc".into()) };
    let (t, u) = if onto { (tangent(lead, true), tangent(cut, false)) } else { (tangent(lead, false), tangent(cut, true)) };
    let turn = match (t, u) {
        (Some(t), Some(u)) => (t.0 * u.0 + t.1 * u.1).clamp(-1.0, 1.0).acos().to_degrees(),
        _ => return Some("a lead with no direction".into()),
    };
    if turn > TANGENT {
        return Some(format!("an arc {turn:.1} deg off the cut's tangent"));
    }
    let r = (lead.from.x - a.center.x).hypot(lead.from.y - a.center.y);
    radius.filter(|want| (r - want).abs() > 0.01).map(|want| format!("an arc of radius {r:.3}, {want:.3} asked"))
}

/// The walks' starts (`onto`) or ends with no good arc where one is owed:
/// (move, why), and how many were owed. After a descent in material no
/// arc is owed (A6); after a link, lifted or not, one is (DB).
pub fn bad_leads(path: &Toolpath, uses: &[Use], descents: &[Bite], onto: bool, radius: Option<f64>) -> (Vec<(usize, String)>, usize) {
    let (mut bad, mut owed) = (Vec::new(), 0);
    for w in walks(uses) {
        let (edge, next) = if onto { (w.first, w.first.checked_sub(1)) } else { (w.last, Some(w.last + 1).filter(|&n| n < uses.len())) };
        let beside = next.map(|n| uses[n]);
        if onto && beside == Some(Use::Descent) && in_material(uses, descents, w.first) {
            continue;
        }
        owed += 1;
        let why = match (beside, next) {
            (Some(Use::Lead), Some(n)) => lead_fault(&path.moves[n], &path.moves[edge], onto, radius),
            _ => Some("no lead".into()),
        };
        bad.extend(why.map(|why| (edge, why)));
    }
    (bad, owed)
}

/// Did the descent that ends at move `at` meet stock on its way down?
fn in_material(uses: &[Use], descents: &[Bite], at: usize) -> bool {
    let from = uses[..at].iter().rposition(|u| *u != Use::Descent).map_or(0, |i| i + 1);
    descents.iter().any(|b| (from..at).contains(&b.at))
}

/// The tightest radius the cutter centre turns in a cut, and where (a lead
/// has a radius of its own, user decision DG): the circle through the points [`SPAN`] before and after. A sharp
/// corner reads under [`SPAN`]. `None` where nothing turns.
pub fn tightest(path: &Toolpath, uses: &[Use]) -> Option<(f64, usize)> {
    let mut best: Option<(f64, usize)> = None;
    let mut i = 0;
    while i < uses.len() {
        let turning = |k: usize| uses[k] == Use::Cut;
        if !turning(i) {
            i += 1;
            continue;
        }
        let end = (i..uses.len()).find(|&k| !turning(k)).unwrap_or(uses.len());
        let mut pts: Vec<(P2, usize, f64)> = Vec::new();
        for (k, m) in path.moves.iter().enumerate().take(end).skip(i) {
            for (a, b) in m.segments3(0.00005) {
                for p in [a, b] {
                    let s = pts.last().map_or(0.0, |(q, _, s)| s + (p.x - q.0).hypot(p.y - q.1));
                    if pts.last().is_none_or(|(_, _, s0)| s - s0 > 1e-9) {
                        pts.push(((p.x, p.y), k, s));
                    }
                }
            }
        }
        for j in 0..pts.len() {
            let (p, at, s) = pts[j];
            let (Some(a), Some(b)) = (along(&pts, j, s - SPAN), along(&pts, j, s + SPAN)) else { continue };
            let r = circumradius(a, p, b);
            if best.is_none_or(|(w, _)| r < w) {
                best = Some((r, at));
            }
        }
        i = end;
    }
    best
}

/// The point of the polyline at arc length `s`, looked for from `j` on.
fn along(pts: &[(P2, usize, f64)], j: usize, s: f64) -> Option<P2> {
    let (a, b) = if s < pts[j].2 {
        let k = (0..j).rev().find(|&k| pts[k].2 <= s)?;
        (pts[k], pts[k + 1])
    } else {
        let k = (j + 1..pts.len()).find(|&k| pts[k].2 >= s)?;
        (pts[k - 1], pts[k])
    };
    let t = (s - a.2) / (b.2 - a.2);
    Some((a.0.0 + (b.0.0 - a.0.0) * t, a.0.1 + (b.0.1 - a.0.1) * t))
}

fn circumradius(a: P2, b: P2, c: P2) -> f64 {
    let d = |p: P2, q: P2| (p.0 - q.0).hypot(p.1 - q.1);
    let cross = ((b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)).abs();
    if cross < 1e-12 {
        // In line, or straight back on itself.
        return if d(a, c) < d(a, b) { 0.0 } else { f64::INFINITY };
    }
    d(a, b) * d(b, c) * d(a, c) / (2.0 * cross)
}
