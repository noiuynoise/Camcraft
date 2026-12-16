//! Phase 3's wall pass (E): where the start finder sees no stock, a pass
//! along the legal limit takes the wall film that stands beside it. The
//! stretches of the limit's contours where the exact front reads a load
//! above zero, merged across short gaps, each run in the plan's milling
//! direction; no steering. Ours (from the advisor's study brief).

use crate::geo2d::{Point2, Region};

use super::arcfront::ArcFront;
use super::fence::Fence;

/// A load at or under this reads as no stock (of D): 0.0006 mm of a 6 mm
/// tool. Lower, the film the inset leaves along every wall (about 0.003 mm)
/// reads as stock and each contour becomes one loaded ring, split at every
/// kept walk it meets. The study's knob `CAMCRAFT_STEER_WALL_NONE` sets it.
const NONE: f64 = 1e-4;

fn none() -> f64 {
    std::env::var("CAMCRAFT_STEER_WALL_NONE").ok().and_then(|v| v.parse().ok()).unwrap_or(NONE)
}
/// Stretches closer than this many radii along the contour are one.
const MERGE_PER_R: f64 = 2.0;
/// The air run before and after a stretch, in radii.
const LEAD_PER_R: f64 = 1.0;

/// The candidate passes, and the stretches left for reading over `limit`.
#[derive(Debug, Default)]
pub(super) struct Found {
    pub passes: Vec<Vec<Point2>>,
    pub stretches: usize,
    pub over: usize,
}

/// `pts` (a closed ring) resampled at most `gap` apart, closed (the first
/// point repeated at the end).
fn resample(pts: &[Point2], gap: f64) -> Vec<Point2> {
    let n = pts.len();
    let mut out = Vec::new();
    for i in 0..n {
        let (a, b) = (pts[i], pts[(i + 1) % n]);
        let len = (b.x - a.x).hypot(b.y - a.y);
        let k = (len / gap).ceil().max(1.0) as usize;
        for j in 0..k {
            let t = j as f64 / k as f64;
            out.push(Point2::new(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)));
        }
    }
    if let Some(&p) = out.first() {
        out.push(p);
    }
    out
}

/// The wall passes for the contours of `limit_region` (the legal centres
/// less the inset), read on `front` for a cutter of radius `r`, the
/// stations `gap` apart; climb: the wall on the right.
pub(super) fn find(front: &ArcFront, limit_region: &Region, hard: &Fence, r: f64, gap: f64, limit: f64, climb: bool) -> Found {
    let mut out = Found::default();
    for lp in limit_region.loops() {
        let mut ring = resample(lp.points(), gap);
        let m = ring.len();
        if m < 4 {
            continue;
        }
        // The legal side: the left, for climb (the wall on the right).
        let left_legal = (0..m - 1).step_by((m / 16).max(1)).filter(|&i| {
            let (a, b) = (ring[i], ring[i + 1]);
            let l = (b.x - a.x).hypot(b.y - a.y).max(1e-12);
            let q = Point2::new(0.5 * (a.x + b.x) - 0.01 * (b.y - a.y) / l, 0.5 * (a.y + b.y) + 0.01 * (b.x - a.x) / l);
            hard.depth(q).is_some()
        }).count() * 2 > (0..m - 1).step_by((m / 16).max(1)).count();
        if left_legal != climb {
            ring.reverse();
        }
        // Per station (the chord from it to the next): legal, and its load.
        let k = m - 1;
        let mut load = vec![0.0f64; k];
        let mut legal = vec![true; k];
        for i in 0..k {
            let (a, b) = (ring[i], ring[i + 1]);
            let l = (b.x - a.x).hypot(b.y - a.y);
            if l <= 1e-12 {
                continue;
            }
            legal[i] = hard.depth(a).is_some() && hard.depth(b).is_some();
            let u = Point2::new((b.x - a.x) / l, (b.y - a.y) / l);
            load[i] = front.load_upto_r(b, u, r, f64::INFINITY);
        }
        let none = none();
        let on: Vec<bool> = (0..k).map(|i| legal[i] && load[i] > none).collect();
        if !on.iter().any(|&b| b) {
            continue;
        }
        // Runs of loaded stations, round the ring from an unloaded one.
        let Some(z) = (0..k).find(|&i| !on[i]) else {
            // Loaded all the way round: one pass, the whole ring.
            out.stretches += 1;
            if load.iter().any(|&l| l > limit) {
                out.over += 1;
            } else {
                // Once round, and on over the start by the lead (the stock
                // met on the way in).
                let lead = ((LEAD_PER_R * r / gap).ceil() as usize).min(k);
                let mut pts = ring.clone();
                pts.extend(ring.iter().skip(1).take(lead).copied());
                out.passes.push(pts);
            }
            continue;
        };
        let idx = |j: usize| (z + j) % k;
        let mut runs: Vec<(usize, usize)> = Vec::new();
        let mut j = 0;
        while j < k {
            if on[idx(j)] {
                let s = j;
                while j < k && on[idx(j)] {
                    j += 1;
                }
                runs.push((s, j));
            } else {
                j += 1;
            }
        }
        // Merge across short legal gaps.
        let merge = (MERGE_PER_R * r / gap).ceil() as usize;
        let mut merged: Vec<(usize, usize)> = Vec::new();
        for (s, e) in runs {
            if let Some(last) = merged.last_mut()
                && s - last.1 <= merge
                && (last.1..s).all(|q| legal[idx(q)])
            {
                last.1 = e;
                continue;
            }
            merged.push((s, e));
        }
        let lead = (LEAD_PER_R * r / gap).ceil() as usize;
        for (s, e) in merged {
            out.stretches += 1;
            if (s..e).any(|q| load[idx(q)] > limit) {
                out.over += 1;
                continue;
            }
            // Leads in air, kept legal and off the next stretch's stations.
            let mut a = s;
            while a > 0 && s - a < lead && legal[idx(a - 1)] && !on[idx(a - 1)] {
                a -= 1;
            }
            let mut b = e;
            while b < k && b - e < lead && legal[idx(b)] && !on[idx(b)] {
                b += 1;
            }
            let pts: Vec<Point2> = (a..=b).map(|q| ring[idx(q)]).collect();
            if pts.len() >= 2 {
                out.passes.push(pts);
            }
        }
    }
    out
}

/// A way in to `pts[0]` from the legal side, clear of the stock: the point
/// the first that stands clear, out along the legal normal; `None` where
/// none does (within a radius).
pub(super) fn lead_in(front: &ArcFront, hard: &Fence, pts: &[Point2], r: f64, climb: bool) -> Option<Point2> {
    let (a, b) = (*pts.first()?, *pts.get(1)?);
    let l = (b.x - a.x).hypot(b.y - a.y);
    if l <= 1e-12 {
        return None;
    }
    // The legal side is on the left for climb (the wall on the right).
    let s = if climb { 1.0 } else { -1.0 };
    let n = Point2::new(-s * (b.y - a.y) / l, s * (b.x - a.x) / l);
    [0.05, 0.1, 0.25, 0.5, 1.0]
        .iter()
        .map(|f| f * r)
        .map(|d| Point2::new(a.x + d * n.x, a.y + d * n.y))
        .find(|&q| hard.depth(q).is_some() && front.clear(q, q, r))
}
