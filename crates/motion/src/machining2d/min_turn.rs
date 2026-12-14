//! The minimum cutting radius (2D Adaptive plan A8, F18): areas of cutter
//! centres whose edge turns no tighter than it, an arc onto a pass from a
//! point beside it, the tightest turn of a walk, and the corners that stay
//! behind for a rest pass.
//! Provenance: a set opened by a disc has an edge that turns no tighter
//! than the disc on its own side (Serra 1982); a convex corner cut this
//! way is the curve of bounded convex curvature of "How to cut corners and
//! get bounded convex curvature" (arXiv:1603.02080); the rounded pocket
//! corner and its leftover follow Pateloup, Duc & Ray 2004, "Corner
//! optimization for pocket machining", Int. J. Mach. Tools Manuf. 44.

use crate::cl::{MoveKind, MoveRole, Toolpath};
use crate::geo2d::{GeoError, Point2, Region};

use super::face::GenError;
use super::pocket::PocketParams;

/// The arcs of a plan under a minimum radius are drawn within this of the
/// true circle (mm), or this share of the radius where that is less: a chord
/// is then short against the span a turn is read over, and the arc fit of
/// the Adaptive walks finds the arc.
const FINEST: f64 = 2.5e-4;
const FINE_SHARE: f64 = 1e-4;

/// See [`FINEST`]: the arc tolerance (mm) under the minimum radius `rho`.
pub(super) fn fine(rho: f64) -> f64 {
    FINEST.min(FINE_SHARE * rho)
}

/// A turn is read over this much path on each side of a point: this share
/// of the minimum radius, at most [`SPAN`] mm.
const SPAN_PER_RADIUS: f64 = 0.125;
const SPAN: f64 = 0.25;

/// A walk holds the minimum radius where no turn reads under this share of
/// it: the rest is the chords the arcs are drawn with.
const HELD: f64 = 0.95;

/// Corner stock smaller than this (mm2) is the arcs' own tolerance.
const CORNER_AREA: f64 = 0.01;

/// A corner thinner than twice this (mm) is a film of the arcs' chords.
const FILM: f64 = 0.02;

/// The words of the note of each corner that the minimum radius leaves: the
/// radius was asked for, so this is expected and no warning (decision DH).
pub const CORNER_KEPT: &str = "minimum cutting radius: corner or neck stock left for a rest pass, as asked, at";

/// The words of the note of each inside corner whose stock a legal path
/// reaches and no pass within the load limit takes: a warning.
pub const CORNER_LEFT: &str = "inside corner: stock within the tool's reach is left at";

/// The words of every refusal of a walk that turns too tight.
pub const TOO_TIGHT: &str = "turns tighter than the minimum cutting radius";

/// `reg` opened by a disc of radius `rho`: the points a disc inside `reg`
/// covers. Its edge turns towards the inside no tighter than `rho`.
pub(super) fn opened(reg: &Region, rho: f64) -> Result<Region, GeoError> {
    reg.offset_round(-rho, fine(rho))?.offset_round(rho, fine(rho))
}

/// A walk's points with the arc length at each.
fn measured(pts: &[Point2]) -> Vec<(Point2, f64)> {
    let mut out: Vec<(Point2, f64)> = Vec::with_capacity(pts.len());
    for &p in pts {
        let s = out.last().map_or(0.0, |&(q, s)| s + (p.x - q.x).hypot(p.y - q.y));
        if out.last().is_none_or(|&(_, t)| s - t > 1e-9) {
            out.push((p, s));
        }
    }
    out
}

/// The point at arc length `s`, looked for from vertex `j`.
fn along(w: &[(Point2, f64)], j: usize, s: f64) -> Option<Point2> {
    let k = if s < w.get(j)?.1 { (0..j).rev().find(|&k| w[k].1 <= s)? } else { (j..w.len().saturating_sub(1)).find(|&k| w[k + 1].1 >= s)? };
    let (&(a, sa), &(b, sb)) = (w.get(k)?, w.get(k + 1)?);
    let t = (s - sa) / (sb - sa);
    Some(Point2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t))
}

/// The radius of the circle through three points.
fn circle(a: Point2, b: Point2, c: Point2) -> f64 {
    let d = |p: Point2, q: Point2| (p.x - q.x).hypot(p.y - q.y);
    let area2 = ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)).abs();
    if area2 > 1e-15 { d(a, b) * d(b, c) * d(c, a) / (2.0 * area2) } else if d(a, c) + 1e-9 < d(a, b) { 0.0 } else { f64::INFINITY }
}

/// The first turn of the polyline `pts` tighter than `rho`, its radius and
/// its place; `None` where it holds. A corner nearer an end of the walk
/// than the span is read over what there is.
pub(super) fn tight(pts: &[Point2], rho: f64) -> Option<(f64, Point2)> {
    let w = measured(pts);
    let span = SPAN.min(SPAN_PER_RADIUS * rho);
    let len = w.last()?.1;
    for j in 1..w.len().saturating_sub(1) {
        let (p, s) = w[j];
        let side = span.min(s).min(len - s);
        let (Some(a), Some(b)) = (along(&w, j, s - side), along(&w, j, s + side)) else { continue };
        let r = circle(a, p, b);
        // Over a shorter side the same corner reads a smaller circle: it
        // is tight where it turns more than the whole span may.
        if r * span / side.max(1e-12) < HELD * rho {
            return Some((r * span / side.max(1e-12), p));
        }
    }
    None
}

/// Why the walks `passes` do not hold the minimum radius `rho`, or `None`.
pub(super) fn too_tight(passes: &[Vec<Point2>], rho: f64) -> Option<String> {
    passes.iter().find_map(|w| tight(w, rho)).map(|(r, p)| format!("{TOO_TIGHT} ({r:.3} mm at ({:.2}, {:.2}), {rho:.3} mm asked)", p.x, p.y))
}

/// Why the posted `path` is refused under the minimum cutting radius
/// `rho`: a run of its cuts turns tighter. Read on the finished moves, arcs
/// included, whatever planner made them: the last word on every road. A
/// lead has a radius of its own (decision DG) and is not read. Moves of no stated role that feed at one height are cuts.
#[must_use]
pub fn path_refusal(path: &Toolpath, rho: f64) -> Option<String> {
    let cuts = |i: usize| {
        path.moves.get(i).is_some_and(|m| {
            m.kind != MoveKind::Rapid
                && match path.role_of(i) {
                    Some(MoveRole::Cut) => true,
                    None => (m.from.z - m.to.z).abs() <= 1e-9 && m.kind == MoveKind::Feed,
                    _ => false,
                }
        })
    };
    let mut pts: Vec<Point2> = Vec::new();
    for i in 0..=path.moves.len() {
        if let (true, Some(m)) = (cuts(i), path.moves.get(i)) {
            if pts.is_empty() {
                pts.push(Point2::new(m.from.x, m.from.y));
            }
            pts.extend(m.segments3(0.5 * fine(rho)).into_iter().map(|(_, b)| Point2::new(b.x, b.y)));
            continue;
        }
        if let Some((r, p)) = tight(&pts, rho) {
            let z = path.moves.get(i.saturating_sub(1)).map_or(0.0, |m| m.to.z);
            return Some(format!(
                "the path {TOO_TIGHT} at ({:.3}, {:.3}) Z{z:.3}: {r:.3} mm, {rho:.3} mm asked - ask a smaller radius, or another method or start side",
                p.x, p.y
            ));
        }
        pts.clear();
    }
    None
}

/// The heading of a walk at its first point.
pub(super) fn heading(pts: &[Point2]) -> Option<Point2> {
    let (a, b) = (pts.first()?, pts.iter().find(|p| (p.x - pts[0].x).hypot(p.y - pts[0].y) > 1e-6)?);
    let l = (b.x - a.x).hypot(b.y - a.y);
    Some(Point2::new((b.x - a.x) / l, (b.y - a.y) / l))
}

/// The arc of radius `rho` that ends on `to` heading `u` after a turn of
/// `sweep` radians, to the left (`left`) or the right, its first point
/// first; drawn within [`fine`].
pub(super) fn arc_onto(to: Point2, u: Point2, rho: f64, sweep: f64, left: bool) -> Vec<Point2> {
    let side = if left { 1.0 } else { -1.0 };
    let c = Point2::new(to.x - side * rho * u.y, to.y + side * rho * u.x);
    let (cx, cy) = (to.x - c.x, to.y - c.y);
    let dt = 2.0 * (1.0 - (fine(rho) / rho).min(0.5)).acos();
    let n = (sweep / dt).ceil().clamp(1.0, 4096.0) as usize;
    (0..=n)
        .map(|k| {
            if k == n {
                return to;
            }
            let a = -side * sweep * (n - k) as f64 / n as f64;
            Point2::new(c.x + cx * a.cos() - cy * a.sin(), c.y + cx * a.sin() + cy * a.cos())
        })
        .collect()
}

/// The ways from `from` onto `to` heading `u`: straight, then one arc of
/// radius `rho` tangent to both (to the left, to the right), the shorter
/// first. A way that turns more than three quarters round is none.
pub(super) fn ways(from: Point2, to: Point2, u: Point2, rho: f64) -> Vec<Vec<Point2>> {
    use std::f64::consts::{FRAC_PI_2, TAU};
    let mut out: Vec<(f64, Vec<Point2>)> = Vec::new();
    for left in [true, false] {
        let side = if left { 1.0 } else { -1.0 };
        let c = Point2::new(to.x - side * rho * u.y, to.y + side * rho * u.x);
        let (dx, dy) = (from.x - c.x, from.y - c.y);
        let d = dx.hypot(dy);
        if d < rho - 1e-9 {
            continue;
        }
        // Where the tangent from `from` meets the circle, and how far round
        // `to` is from there.
        let at = dy.atan2(dx) + side * (rho / d).min(1.0).acos();
        let end = (to.y - c.y).atan2(to.x - c.x);
        let sweep = (side * (end - at)).rem_euclid(TAU);
        let sweep = if sweep > TAU - 1e-7 { 0.0 } else { sweep };
        if sweep > 3.0 * FRAC_PI_2 {
            continue;
        }
        let mut w = vec![from];
        w.extend(arc_onto(to, u, rho, sweep, left));
        w.dedup_by(|a, b| (a.x - b.x).hypot(a.y - b.y) <= 1e-9);
        if let Some(last) = w.last_mut() {
            *last = to;
        }
        out.push(((d * d - rho * rho).max(0.0).sqrt() + rho * sweep, w));
    }
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    out.into_iter().map(|(_, w)| w).collect()
}

/// A plan: the walks and three more parts of it, or the refusal.
pub(super) type Plan<A, B, C> = Result<(Vec<Vec<Point2>>, A, B, C), String>;

/// The trochoid's walks where they hold the minimum cutting radius of `p`.
pub(super) fn held<A, B, C>(plan: Plan<A, B, C>, p: &PocketParams) -> Plan<A, B, C> {
    let plan = plan?;
    match p.links.tune.min_radius.and_then(|rho| too_tight(&plan.0, rho)) {
        Some(why) => Err(why),
        None => Ok(plan),
    }
}

/// The notes of the corners of an area of cutter centres `center` that
/// its opening `open` by `rho` gives up.
pub(super) fn center_corner_notes(center: &Region, open: &Region, p: &PocketParams, rho: f64) -> Result<Vec<String>, GenError> {
    let r = 0.5 * p.tool_diameter;
    let area = center.offset(r)?;
    corner_notes(&corners(center, open, &area, r)?, area.area(), p.bottom_z, rho)
}

/// What of `area` the disc of radius `r` reaches from `plain` and not from
/// `open`: the corners the minimum radius leaves.
pub(super) fn corners(plain: &Region, open: &Region, area: &Region, r: f64) -> Result<Region, GeoError> {
    let left = area.intersect(&plain.offset(r)?)?.difference(&open.offset_round(r, FINEST)?)?;
    // The films along a wall, where the two are drawn with other chords.
    left.offset(-FILM)?.offset(FILM)
}

/// One note for each corner of `left`, with its place, its size and the
/// share of all the stock `of` (mm2) it is.
pub(super) fn corner_notes(left: &Region, of: f64, z: f64, rho: f64) -> Result<Vec<String>, GenError> {
    let mut out = Vec::new();
    for piece in super::pocket_hsm::components(left)? {
        let a = piece.area();
        let Some((lo, hi)) = piece.bounds().filter(|_| a > CORNER_AREA) else { continue };
        out.push(CornerLeft { x: 0.5 * (lo.x + hi.x), y: 0.5 * (lo.y + hi.y), z, area: a, share: 100.0 * a / of.max(1e-9), radius: rho }.note(CORNER_KEPT));
    }
    Ok(out)
}

/// One note for each inside corner `short` of its light passes, with why
/// they end; a corner that keeps `floor` (mm2) or less is cleared.
pub(super) fn short_notes(short: &[(Region, String)], of: f64, (z, floor): (f64, f64), rho: f64) -> Vec<String> {
    let mut out = Vec::new();
    for (left, why) in short {
        let a = left.area();
        let Some((lo, hi)) = left.bounds().filter(|_| a > floor) else { continue };
        let c = CornerLeft { x: 0.5 * (lo.x + hi.x), y: 0.5 * (lo.y + hi.y), z, area: a, share: 100.0 * a / of.max(1e-9), radius: rho };
        out.push(format!("{}: {why}", c.note(CORNER_LEFT)));
    }
    out
}

/// A corner left standing, as its note names it: the
/// centre of its bounds and the floor (mm), its area (mm2), its share of
/// the stock of the area (percent) and the minimum cutting radius asked
/// (mm; 0: none).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CornerLeft {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub area: f64,
    pub share: f64,
    pub radius: f64,
}

impl CornerLeft {
    fn note(&self, words: &str) -> String {
        format!(
            "{words} ({:.3}, {:.3}) at Z{:.3}: {:.3} mm2, {:.3}% of the stock, behind a {:.3} mm radius",
            self.x, self.y, self.z, self.area, self.share, self.radius
        )
    }

    fn read(note: &str, words: &str) -> Option<CornerLeft> {
        let (_, t) = note.split_once(words)?;
        let (x, t) = t.strip_prefix(" (")?.split_once(", ")?;
        let (y, t) = t.split_once(") at Z")?;
        let (z, t) = t.split_once(": ")?;
        let (area, t) = t.split_once(" mm2, ")?;
        let (share, t) = t.split_once("% of the stock, behind a ")?;
        let (radius, _) = t.split_once(" mm radius")?;
        let n = |v: &str| v.parse::<f64>().ok();
        Some(CornerLeft { x: n(x)?, y: n(y)?, z: n(z)?, area: n(area)?, share: n(share)?, radius: n(radius)? })
    }
}

/// The corners the notes say the light passes leave (the op raises a
/// warning for each).
#[must_use]
pub fn corners_left(notes: &[String]) -> Vec<CornerLeft> {
    notes.iter().filter_map(|n| CornerLeft::read(n, CORNER_LEFT)).collect()
}

/// The corners the notes say the minimum cutting radius leaves: expected,
/// no warning.
#[must_use]
pub fn corners_kept(notes: &[String]) -> Vec<CornerLeft> {
    notes.iter().filter_map(|n| CornerLeft::read(n, CORNER_KEPT)).collect()
}

#[cfg(test)]
#[path = "min_turn_tests.rs"]
mod tests;
