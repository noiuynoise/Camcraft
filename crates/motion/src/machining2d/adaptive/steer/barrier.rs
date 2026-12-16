//! The kept walks and a pass's own earlier chords as a barrier to its next
//! step: the verifier's crossing law (a), two feeds at one depth never
//! cross in XY, read by `guard::crosses` (the same predicate), so a
//! steered pass keeps to its side of every track already cut instead of
//! weaving across one that rides the same edge. Uniform-grid bucketing of
//! segments (textbook); ours.

use std::collections::HashMap;

use crate::geo2d::Point2;

use super::super::guard::crosses;

/// The bucket side (mm): a few steps of the cutter.
const H: f64 = 1.0;

type Key = (i64, i64);

fn finite(p: Point2) -> bool {
    p.x.is_finite() && p.y.is_finite()
}

/// The buckets a segment's box covers.
fn keys(a: Point2, b: Point2) -> impl Iterator<Item = Key> {
    let k = |v: f64| (v / H).floor() as i64;
    let (x0, x1) = (k(a.x.min(b.x)), k(a.x.max(b.x)));
    let (y0, y1) = (k(a.y.min(b.y)), k(a.y.max(b.y)));
    (x0..=x1).flat_map(move |x| (y0..=y1).map(move |y| (x, y)))
}

/// The chords of the walks kept so far.
#[derive(Default)]
pub(super) struct Barrier {
    segs: Vec<(Point2, Point2)>,
    cells: HashMap<Key, Vec<usize>>,
}

impl Barrier {
    /// Keep the chords of a walk as barrier.
    pub fn add(&mut self, pts: &[Point2]) {
        for s in pts.windows(2) {
            if !(finite(s[0]) && finite(s[1])) {
                continue;
            }
            let i = self.segs.len();
            self.segs.push((s[0], s[1]));
            for k in keys(s[0], s[1]) {
                self.cells.entry(k).or_default().push(i);
            }
        }
    }

    /// Does the chord `ab` cross a kept chord? A non-finite end does.
    /// The study's trace (phase 3): the distance (mm) from `p` to the
    /// nearest kept chord, by brute force (infinite with none).
    pub fn nearest(&self, p: Point2) -> f64 {
        self.segs
            .iter()
            .map(|&(a, b)| {
                let (dx, dy) = (b.x - a.x, b.y - a.y);
                let ll = dx * dx + dy * dy;
                let t = if ll > 0.0 { (((p.x - a.x) * dx + (p.y - a.y) * dy) / ll).clamp(0.0, 1.0) } else { 0.0 };
                (p.x - a.x - t * dx).hypot(p.y - a.y - t * dy)
            })
            .fold(f64::INFINITY, f64::min)
    }

    pub fn crosses(&self, a: Point2, b: Point2) -> bool {
        if !(finite(a) && finite(b)) {
            return true;
        }
        keys(a, b).any(|k| self.cells.get(&k).is_some_and(|v| v.iter().any(|&i| self.segs.get(i).is_some_and(|&(c, d)| crosses(a, b, c, d)))))
    }

    /// The largest parameter `t` along `ab` at which it crosses a kept
    /// chord, or `None`.
    pub fn last_hit(&self, a: Point2, b: Point2) -> Option<f64> {
        if !(finite(a) && finite(b)) {
            return None;
        }
        keys(a, b)
            .filter_map(|k| self.cells.get(&k))
            .flatten()
            .filter_map(|&i| self.segs.get(i))
            .filter_map(|&(c, d)| hit(a, b, c, d))
            .fold(None, |m: Option<f64>, t| Some(m.map_or(t, |m| m.max(t))))
    }
}

/// Where `ab` properly crosses `cd`, as the parameter along `ab`.
pub(super) fn hit(a: Point2, b: Point2, c: Point2, d: Point2) -> Option<f64> {
    if !crosses(a, b, c, d) {
        return None;
    }
    let (ux, uy, vx, vy) = (b.x - a.x, b.y - a.y, d.x - c.x, d.y - c.y);
    let den = ux * vy - uy * vx;
    let t = ((c.x - a.x) * vy - (c.y - a.y) * vx) / den;
    (den != 0.0 && t.is_finite()).then_some(t.clamp(0.0, 1.0))
}

/// The index of the first chord of `pts` that crosses a chord of `bars` or
/// an earlier chord of `pts` (not its neighbour), or `None`.
pub(super) fn first_crossing(bars: &[&Barrier], pts: &[Point2]) -> Option<usize> {
    let mut own = Own::default();
    for (i, s) in pts.windows(2).enumerate() {
        if bars.iter().any(|b| b.crosses(s[0], s[1])) || own.crosses(i, s[0], s[1]) {
            return Some(i);
        }
        own.push(i, s[0], s[1]);
    }
    None
}

/// The chords of the pass being steered, by their index on it (chord `i`
/// runs from point `i` to `i + 1`), so a pass taken back drops its chords.
#[derive(Default)]
pub(super) struct Own {
    /// The pass cuts: from here on its steps are barred.
    pub on: bool,
    /// Steps in a row that bit fresh stock.
    pub run: usize,
    cells: HashMap<Key, Vec<(usize, Point2, Point2)>>,
    /// The buckets of each chord, by index.
    at: Vec<Vec<Key>>,
}

impl Own {
    /// Add chord `i` (all chords from `i` on are dropped first).
    pub fn push(&mut self, i: usize, a: Point2, b: Point2) {
        self.truncate(i);
        let ks: Vec<Key> = if finite(a) && finite(b) { keys(a, b).collect() } else { Vec::new() };
        for &k in &ks {
            self.cells.entry(k).or_default().push((i, a, b));
        }
        self.at.push(ks);
    }

    /// Keep chords `0..n` only.
    pub fn truncate(&mut self, n: usize) {
        while self.at.len() > n {
            let i = self.at.len() - 1;
            for k in self.at.pop().unwrap_or_default() {
                if let Some(v) = self.cells.get_mut(&k) {
                    while v.last().is_some_and(|e| e.0 >= i) {
                        v.pop();
                    }
                }
            }
        }
    }

    /// Does chord `i`, `ab`, cross an earlier chord other than `i - 1`?
    pub fn crosses(&self, i: usize, a: Point2, b: Point2) -> bool {
        if !(finite(a) && finite(b)) {
            return true;
        }
        keys(a, b).any(|k| self.cells.get(&k).is_some_and(|v| v.iter().any(|&(j, c, d)| j + 1 < i && crosses(a, b, c, d))))
    }
}
