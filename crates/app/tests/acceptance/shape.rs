//! The tightest turn of a path, with no stock.
//! Provenance: the height of a circle's arc over its chord (elementary
//! geometry); ours.

use super::cut::Use;
use super::geom::{P2, pt_seg};
use camcraft_app::cl::Toolpath;

/// How far (mm) the chords of a curve stand off it: the planner's 0.01 mm.
/// Two points of them may err against each other.
const CHORD: f64 = 0.01;

/// The shortest stretch read on each side of a point (mm).
const SHORTEST: f64 = 0.25;

/// A point of a path, the moves it ends and starts, the length up to it.
type At = (P2, usize, usize, f64);

/// The tightest radius the cutter centre turns in a cut, and where, up to
/// `most`: over stretches of 0.25 mm to `most` on each side of a point, the
/// height `h` of the path over the chord of their ends is that of a circle
/// of radius `(c^2 + h^2) / 2h`, `c` half the chord, less what the chords of a good curve may add. A
/// sharp corner of more than about 16 deg reads under 2 mm, however the
/// moves are cut up. The moves `leads` have a radius of their own (DG); a
/// level link is run on, not read, but where it meets a cut or a lead.
pub fn tightest(path: &Toolpath, uses: &[Use], leads: &[usize], most: f64) -> Option<(f64, usize)> {
    let mut best: Option<(f64, usize)> = None;
    let level = |k: usize| matches!(uses[k], Use::Cut | Use::Link);
    let read = |k: usize| uses[k] == Use::Cut && !leads.contains(&k);
    let mut i = 0;
    while i < uses.len() {
        if !level(i) {
            i += 1;
            continue;
        }
        let end = (i..uses.len()).find(|&k| !level(k)).unwrap_or(uses.len());
        let mut pts: Vec<At> = Vec::new();
        for (k, m) in path.moves.iter().enumerate().take(end).skip(i) {
            for (a, b) in m.segments3(0.0002) {
                // Long straights are read on the way too.
                for p in [a, b] {
                    let s = pts.last().map_or(0.0, |(q, _, _, s)| s + (p.x - q.0).hypot(p.y - q.1));
                    match pts.last_mut() {
                        Some(q) if s - q.3 <= 1e-9 => q.2 = k,
                        _ => pts.push(((p.x, p.y), k, k, s)),
                    }
                }
            }
        }
        for j in 0..pts.len() {
            let (_, from, to, _) = pts[j];
            let meets = |a: usize, b: usize| uses[a] == Use::Link && uses[b] == Use::Cut;
            if !(read(from) && read(to) || meets(from, to) || meets(to, from)) {
                continue;
            }
            if let Some(r) = turn(&pts, j, most).filter(|r| best.is_none_or(|(w, _)| *r < w)) {
                best = Some((r, to));
            }
        }
        i = end;
    }
    best
}

/// The tightest radius under `most` that the line through `pts` turns.
pub fn sharpest(pts: &[P2], most: f64) -> Option<f64> {
    let mut on: Vec<At> = Vec::new();
    for &p in pts {
        let s = on.last().map_or(0.0, |(q, _, _, s)| s + (p.0 - q.0).hypot(p.1 - q.1));
        if on.last().is_none_or(|q| s - q.3 > 1e-9) {
            on.push((p, 0, 0, s));
        }
    }
    (0..on.len()).filter_map(|j| turn(&on, j, most)).min_by(f64::total_cmp)
}

/// The tightest radius under `most` read at point `j`.
fn turn(pts: &[At], j: usize, most: f64) -> Option<f64> {
    let (p, _, _, at) = pts[j];
    let (mut s, mut best) = (SHORTEST.min(most), None);
    while let (Some(a), Some(b)) = (along(pts, j, at - s), along(pts, j, at + s)) {
        let (h, c) = (pt_seg(p, a, b) - 2.0 * CHORD, 0.5 * (b.0 - a.0).hypot(b.1 - a.1));
        let r = (c * c + h * h) / (2.0 * h);
        if h > 0.0 && r < best.unwrap_or(most) {
            best = Some(r);
        }
        if s >= most {
            break;
        }
        s = (1.3 * s).min(most);
    }
    best
}

/// The point of the polyline at arc length `s`, looked for from `j` on.
fn along(pts: &[At], j: usize, s: f64) -> Option<P2> {
    let (a, b) = if s < pts[j].3 {
        let k = (0..j).rev().find(|&k| pts[k].3 <= s)?;
        (pts[k], pts[k + 1])
    } else {
        let k = (j + 1..pts.len()).find(|&k| pts[k].3 >= s)?;
        (pts[k - 1], pts[k])
    };
    let t = (s - a.3) / (b.3 - a.3);
    Some((a.0.0 + (b.0.0 - a.0.0) * t, a.0.1 + (b.0.1 - a.0.1) * t))
}
