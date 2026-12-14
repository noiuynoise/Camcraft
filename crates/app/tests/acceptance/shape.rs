//! The tightest turn of a path, with no stock.
//! Provenance: the circle through three points on a curve (elementary
//! geometry); ours.

use super::cut::Use;
use super::geom::P2;
use camcraft_app::cl::Toolpath;

/// The turn is read over this much path on each side of a point (mm).
const SPAN: f64 = 0.25;

/// The tightest radius the cutter centre turns in a cut, and where; the
/// arcs `leads` are held to a radius of their own (DG) and only run on: the circle through the points [`SPAN`] before and after. A sharp
/// corner reads under [`SPAN`]. `None` where nothing turns.
pub fn tightest(path: &Toolpath, uses: &[Use], leads: &[usize]) -> Option<(f64, usize)> {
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
            if leads.contains(&at) {
                continue;
            }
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
