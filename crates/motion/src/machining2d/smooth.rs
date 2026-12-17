//! The smoothing fit for the steered adaptive plan: the plan's cutting
//! walk is a fine tessellation (0.2 mm steps), and the arcs-only fit
//! (`arcs::fit_arcs` through `arc_proof::fit_proved`) leaves every
//! straight run point for point and breaks a gently curving run into
//! many sub-millimetre arcs. This fit walks the pass once and, at each
//! vertex, takes the longer of ONE straight line or ONE arc that stays
//! within the budget of the plan's vertices, so a straight run posts as
//! one move and a curve as few arcs.
//!
//! Every piece is proved or refused back to the plan's own chords:
//!
//! 1. the budget, both directions: a line's skipped vertices stand within
//!    the vertex share of `tol` of it and advance along it (no backstep);
//!    an arc is the fitter's own verdict (`arcs::arc_over`: vertices
//!    within the vertex share, chords hugging the arc within `tol`);
//! 2. inside the legal area: the line by `chord_clears`, the arc by its
//!    bracket (`arc_proof::proved`);
//! 3. the junction law: where a piece meets its neighbour the posted
//!    turn is at most the turn the plan's own chords made at that vertex,
//!    or, where the plan turned less, the turn that changes the cut width
//!    by the op's smoothing tolerance less the position's part
//!    ([`budget`]; decision
//!    `docs/decisions/steered-smoothing-fit.md`);
//! 4. the crossing law, after posting (`arc_cross`): a merged line is
//!    keyed like a fitted arc and handed back to its chords where it
//!    crosses another feed ([`unmerge`]).
//!
//! Provenance: our own design. Polyline simplification within a distance
//! budget is the classic problem of U. Ramer (Computer Graphics and Image
//! Processing 1, 1972) and D. Douglas and T. Peucker (The Canadian
//! Cartographer 10(2), 1973); the greedy longest-piece walk and the
//! line-or-arc choice are plane geometry. Circular interpolation per
//! RS-274 / ISO 6983. No vendor material consulted.

use std::collections::HashSet;
use std::f64::consts::PI;

use crate::geo2d::{Point2, Region};

use super::arc_cross::Key;
use super::arc_proof::{ProofTally, proved, push_line};
use super::arcs::{ARC_FIT_MAX_RUN, ARC_FIT_STRAIGHT_LOOKAHEAD, ARC_FIT_TOL, ARC_FIT_VERTEX_SHARE, Over, Seg, arc_over};
use super::slots::chord_clears;

/// The least the posted walk is held to the plan's vertices (mm): the
/// Adaptive fit's own budget (a quarter of the chord tolerance - the plan
/// is itself a tessellation). A walk beside a finished wall stays at it.
pub const SMOOTH_TOL: f64 = ARC_FIT_TOL * 0.25;

/// The widest the posted walk may stand off the plan's vertices (mm).
pub(super) const SMOOTH_TOL_MAX: f64 = 0.05;

/// The smoothing tolerance where the op sets none (mm): the most the
/// smoothing may change the width of cut. About 2 thou.
pub const SMOOTH_WIDTH_ERR: f64 = 0.05;

/// The widest smoothing tolerance an op may ask (mm). About 10 thou.
pub const SMOOTH_WIDTH_ERR_MAX: f64 = 0.25;

/// The share of the tolerance the position may take (the walk off the
/// plan's vertices); the pass before stood off as far, so the width moves
/// by twice it.
const POSITION_SHARE: f64 = 0.25;

/// No junction turns more than the in-cut law of the arc fit (rad, 5 deg),
/// however light the cut.
const JUNCTION_TURN_MAX: f64 = 5.0 * PI / 180.0;

/// The fit's two numbers from the op's smoothing tolerance `err` (mm, the
/// most the smoothing may change the cut width): how far the posted walk
/// may stand off the plan's vertices, and the turn (rad) a junction may
/// post where the plan turned less.
///
/// The position: a quarter of `err`, but no more than a quarter of the
/// stock the op leaves (never under [`SMOOTH_TOL`]), so the walk beside a
/// wall cut to size stays as near it as before. This pass and the one
/// before it each stand off by that much, so position costs the width
/// twice it. The junction takes the rest.
///
/// The junction: a tool of radius `r` cutting `w` wide leaves the stock
/// at a point `l = sqrt(w (2r - w))` ahead of its centre line. A turn of
/// `t` at one point swings that point sideways by at most `l t`, so the
/// width the tool cuts right after the turn is `w cos t + l sin t <=
/// w + l t`. The law holds `l t` to the junction's part of `err`. A load
/// past the radius reads as the radius (a slot: `l = r`).
pub(super) fn budget(err: f64, stock_to_leave: f64, tool_r: f64, load: f64) -> (f64, f64) {
    let err = if err.is_finite() && err > 0.0 { err.min(SMOOTH_WIDTH_ERR_MAX) } else { SMOOTH_WIDTH_ERR };
    let wall = if stock_to_leave.is_finite() { (stock_to_leave * 0.25).max(SMOOTH_TOL) } else { SMOOTH_TOL };
    let tol = (err * POSITION_SHARE).min(wall).min(SMOOTH_TOL_MAX);
    if !(tool_r.is_finite() && load.is_finite() && tool_r > 0.0 && load > 0.0) {
        return (tol, 0.0);
    }
    let w = load.min(tool_r);
    let ahead = (w * (2.0 * tool_r - w)).sqrt();
    (tol, ((err - 2.0 * tol) / ahead).clamp(0.0, JUNCTION_TURN_MAX))
}

/// An arc flatter than this radius (mm) is no arc: a line or its chords.
const R_MAX: f64 = 1.0e4;

/// Longer windows a line may fail in a row before its run ends.
const LINE_MISS: usize = 8;

/// Shorter candidates tried when the longest fails a proof: the first
/// [`BACK_NEAR`] one vertex shorter each (a line that ran a few vertices
/// into the next turn), the rest a quarter shorter each.
const BACK_OFF: usize = 10;
const BACK_NEAR: usize = 4;

/// The next shorter span to try after `span` (in vertices past the start),
/// on try `round`; `None` when nothing shorter is worth a piece.
fn shorter(span: usize, round: usize, least: usize) -> Option<usize> {
    let next = if round < BACK_NEAR { span.checked_sub(1)? } else { span * 3 / 4 };
    (next >= least && next < span).then_some(next)
}

fn sub(a: Point2, b: Point2) -> Point2 {
    Point2::new(a.x - b.x, a.y - b.y)
}

/// The unsigned turn from `u` to `v` (rad); zero where either has no
/// direction.
fn turn(u: Point2, v: Point2) -> f64 {
    let (lu, lv) = (u.x.hypot(u.y), v.x.hypot(v.y));
    if !(lu > 0.0 && lv > 0.0 && lu.is_finite() && lv.is_finite()) {
        return 0.0;
    }
    let (dot, cross) = (u.x * v.x + u.y * v.y, u.x * v.y - u.y * v.x);
    cross.abs().atan2(dot)
}

/// The index of `q` on `pass` after `i`: the next vertex, else the first
/// later vertex equal to it.
pub(super) fn index_after(pass: &[Point2], i: usize, q: Point2) -> Option<usize> {
    if pass.get(i + 1) == Some(&q) {
        return Some(i + 1);
    }
    (i + 2..pass.len()).find(|&k| pass[k] == q)
}

/// The key of the merged line `from -> to` on the posted path.
pub(super) fn line_key(from: Point2, to: Point2) -> Key {
    (to.x.to_bits(), to.y.to_bits(), from.x.to_bits(), from.y.to_bits(), false)
}

/// Whether one line `pass[s] -> pass[e]` stands for the vertices between
/// them: each within `vtol` of it, each farther along it than the last.
fn line_fits(pass: &[Point2], s: usize, e: usize, vtol: f64) -> bool {
    let (a, b) = (pass[s], pass[e]);
    let d = sub(b, a);
    let len = d.x.hypot(d.y);
    if !(len.is_finite() && len > 0.0) {
        return false;
    }
    let mut last = 0.0;
    for p in &pass[s + 1..e] {
        let v = sub(*p, a);
        let along = (v.x * d.x + v.y * d.y) / len;
        let off = (v.x * d.y - v.y * d.x).abs() / len;
        if !(off <= vtol && along > last && along < len) {
            return false;
        }
        last = along;
    }
    true
}

/// The farthest vertex one line from `pass[s]` reaches (at least two
/// chords on), or `None`.
fn longest_line(pass: &[Point2], s: usize, vtol: f64) -> Option<usize> {
    let cap = (s + ARC_FIT_MAX_RUN).min(pass.len() - 1);
    let (mut best, mut missed, mut e) = (None, 0usize, s + 2);
    while e <= cap && missed <= LINE_MISS {
        if line_fits(pass, s, e, vtol) {
            best = Some(e);
            missed = 0;
        } else {
            missed += 1;
        }
        e += 1;
    }
    best
}

/// Every vertex one arc from `pass[s]` reaches, nearest first: (vertex,
/// centre, counter-clockwise). An arc sweeps half a turn at most and is
/// no flatter than [`R_MAX`].
fn arcs_from(pass: &[Point2], s: usize, tol: f64) -> Vec<(usize, Point2, bool)> {
    let cap = (s + ARC_FIT_MAX_RUN).min(pass.len() - 1);
    let (mut fits, mut flat, mut e) = (Vec::new(), 0usize, s + 2);
    while e <= cap {
        match arc_over(&pass[s..=e], tol, None) {
            Over::Fit(c, ccw, total) => {
                let r = (pass[s].x - c.x).hypot(pass[s].y - c.y);
                if !(total.is_finite() && total > 0.0 && total <= PI) {
                    break;
                }
                if r <= R_MAX {
                    fits.push((e, c, ccw));
                }
            }
            Over::Straight if flat < ARC_FIT_STRAIGHT_LOOKAHEAD => flat += 1,
            Over::Straight | Over::Fail => break,
        }
        e += 1;
    }
    fits
}

/// The walk so far, for the junction law.
struct Walk<'a> {
    pass: &'a [Point2],
    legal: &'a Region,
    /// The travel the last posted piece ended on (`None` at the start).
    heading: Option<Point2>,
    /// The turn a junction may post where the plan turned less (rad).
    turn: f64,
}

impl Walk<'_> {
    fn chord(&self, a: usize, b: usize) -> Point2 {
        sub(self.pass[b], self.pass[a])
    }

    /// The junction law for a piece over `pass[s..=e]` leaving on `out`
    /// and arriving on `into`: against the piece before it as posted, and
    /// against the plan's next chord (what follows a piece is at worst
    /// that chord).
    fn joins(&self, (s, e): (usize, usize), out: Point2, into: Point2) -> bool {
        const SLACK: f64 = 1e-9;
        let n = self.pass.len();
        let start_ok = match self.heading {
            Some(h) if s > 0 => turn(h, out) <= turn(self.chord(s - 1, s), self.chord(s, s + 1)).max(self.turn) + SLACK,
            _ => true,
        };
        let end_ok = e + 1 >= n || turn(into, self.chord(e, e + 1)) <= turn(self.chord(e - 1, e), self.chord(e, e + 1)).max(self.turn) + SLACK;
        start_ok && end_ok
    }

    /// The longest proved line from `s`: its end vertex.
    fn line(&self, s: usize, vtol: f64) -> Option<usize> {
        let mut e = longest_line(self.pass, s, vtol)?;
        for round in 0..=BACK_OFF {
            let d = self.chord(s, e);
            if line_fits(self.pass, s, e, vtol) && self.joins((s, e), d, d) && chord_clears(self.legal, self.pass[s], self.pass[e]) {
                return Some(e);
            }
            e = s + shorter(e - s, round, 2)?;
        }
        None
    }

    /// The longest proved arc from `s`: its end vertex, centre and sense.
    fn arc(&self, s: usize, tol: f64) -> Option<(usize, Point2, bool)> {
        let fits = arcs_from(self.pass, s, tol);
        let mut k = fits.len().checked_sub(1)?;
        for round in 0..=BACK_OFF {
            let (e, c, ccw) = fits[k];
            let tangent = |p: Point2| {
                let v = sub(p, c);
                if ccw { Point2::new(-v.y, v.x) } else { Point2::new(v.y, -v.x) }
            };
            if self.joins((s, e), tangent(self.pass[s]), tangent(self.pass[e])) && proved(self.pass[s], c, ccw, self.pass[e], self.legal) {
                return Some((e, c, ccw));
            }
            k = shorter(k, round, 0)?;
        }
        None
    }
}

/// Fit `pass` (its first point is where the tool stands) with lines and
/// arcs inside `tol`, each proved against `legal`; the walk past the
/// first point. A junction may turn `junction` (rad, [`budget`])
/// where the plan turned less. A vertex no piece starts on posts its own
/// chord.
pub(crate) fn fit_smooth(pass: &[Point2], tol: f64, junction: f64, legal: &Region, tally: &mut ProofTally) -> Vec<Seg> {
    let tol = if tol.is_finite() && tol > 0.0 { tol.min(SMOOTH_TOL_MAX) } else { SMOOTH_TOL };
    let vtol = tol * ARC_FIT_VERTEX_SHARE;
    let n = pass.len();
    let mut out: Vec<Seg> = Vec::new();
    let mut w = Walk { pass, legal, heading: None, turn: if junction.is_finite() { junction.max(0.0) } else { 0.0 } };
    let mut s = 0usize;
    tally.smoothed = true;
    while s + 1 < n {
        let line = w.line(s, vtol);
        let arc = w.arc(s, tol);
        match (line, arc) {
            (l, Some((e, center, ccw))) if l.is_none_or(|le| e > le) => {
                let v = sub(pass[e], center);
                w.heading = Some(if ccw { Point2::new(-v.y, v.x) } else { Point2::new(v.y, -v.x) });
                out.push(Seg::Arc { center, ccw, to: pass[e] });
                tally.arcs += 1;
                s = e;
            }
            (Some(e), _) => {
                w.heading = Some(w.chord(s, e));
                push_line(&mut out, vec![pass[e]]);
                tally.merged += 1;
                s = e;
            }
            (None, _) => {
                w.heading = Some(w.chord(s, s + 1));
                push_line(&mut out, vec![pass[s + 1]]);
                s += 1;
            }
        }
    }
    out
}

/// The keys of the merged lines of `runs`: a straight piece that skips
/// vertices of its pass.
pub(super) fn merged_keys(passes: &[Vec<Point2>], runs: &[Vec<Seg>]) -> HashSet<Key> {
    let mut keys = HashSet::new();
    for (pass, segs) in passes.iter().zip(runs) {
        walk_lines(pass, segs, |i, j| {
            if j > i + 1 {
                keys.insert(line_key(pass[i], pass[j]));
            }
            false
        });
    }
    keys
}

/// Hand every merged line of `segs` keyed in `keys` back to the chords
/// of `pass` it stood for; how many were.
pub(super) fn unmerge(pass: &[Point2], segs: Vec<Seg>, keys: &HashSet<Key>) -> (Vec<Seg>, usize) {
    let mut given = 0usize;
    let out = walk_lines(pass, &segs, |i, j| {
        let hit = j > i + 1 && keys.contains(&line_key(pass[i], pass[j]));
        given += usize::from(hit);
        hit
    });
    (out, given)
}

/// Walk `segs` over `pass`; `expand(i, j)` says whether the straight
/// piece `pass[i] -> pass[j]` goes back to its chords. A piece whose end
/// is no vertex of the pass stays as it is.
fn walk_lines(pass: &[Point2], segs: &[Seg], mut expand: impl FnMut(usize, usize) -> bool) -> Vec<Seg> {
    let mut out: Vec<Seg> = Vec::with_capacity(segs.len());
    let mut i = 0usize;
    for seg in segs {
        match seg {
            Seg::Line(qs) => {
                for q in qs {
                    match index_after(pass, i, *q) {
                        Some(j) => {
                            if expand(i, j) {
                                push_line(&mut out, pass[i + 1..=j].to_vec());
                            } else {
                                push_line(&mut out, vec![*q]);
                            }
                            i = j;
                        }
                        None => push_line(&mut out, vec![*q]),
                    }
                }
            }
            Seg::Arc { center, ccw, to } => {
                out.push(Seg::Arc { center: *center, ccw: *ccw, to: *to });
                if let Some(j) = index_after(pass, i, *to) {
                    i = j;
                }
            }
        }
    }
    out
}

/// A link's profile (XY with its height over the plane) with each
/// straight LEVEL run as one move: a vertex is dropped where it and its
/// kept neighbours stand at one height, within the vertex share of `tol`
/// of the line through those neighbours, and farther along it than the
/// vertex before. The ends stay. A run that climbs or descends keeps
/// every vertex: the crossing law reads two feeds by the depths they
/// share, and one long descending move would share depths with a later
/// link's landing that its short steps do not (3D-1's stair refused a
/// level for it).
pub(super) fn thin_profile(prof: &[(Point2, f64)], tol: f64) -> Vec<(Point2, f64)> {
    let vtol = (if tol.is_finite() && tol > 0.0 { tol.min(SMOOTH_TOL_MAX) } else { SMOOTH_TOL }) * ARC_FIT_VERTEX_SHARE;
    let fits = |s: usize, e: usize| {
        let ((a, az), (b, bz)) = (prof[s], prof[e]);
        let d = [b.x - a.x, b.y - a.y, bz - az];
        let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        let level = prof[s..=e].iter().all(|(_, pz)| (pz - az).abs() <= 1e-9);
        if !(level && len.is_finite() && len > 0.0) {
            return false;
        }
        let mut last = 0.0;
        prof[s + 1..e].iter().all(|(p, pz)| {
            let v = [p.x - a.x, p.y - a.y, pz - az];
            let along = (v[0] * d[0] + v[1] * d[1] + v[2] * d[2]) / len;
            let off2 = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2] - along * along).max(0.0);
            let ok = off2.sqrt() <= vtol && along > last && along < len;
            last = along;
            ok
        })
    };
    let n = prof.len();
    let mut out = Vec::with_capacity(n);
    let mut s = 0usize;
    if let Some(&first) = prof.first() {
        out.push(first);
    }
    while s + 1 < n {
        let mut e = s + 1;
        while e + 1 < n && fits(s, e + 1) {
            e += 1;
        }
        out.push(prof[e]);
        s = e;
    }
    out
}

#[cfg(test)]
#[path = "smooth_tests.rs"]
mod tests;
