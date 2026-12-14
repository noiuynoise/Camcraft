//! The naive link planner of the steered prototype: where the next pass
//! starts (a legal centre clear of stock just beside what still stands, the
//! nearest to the tool, heading along the stock) and how the tool gets there
//! (straight at the floor where the swept disc meets no standing stock and
//! the centre stays legal, else up to clearance, straight over and down).
//! The concept is the user's (2D Adaptive ledger, DM, 2026-12-14); the
//! search is ours. Corner and sliver starts and the helix or plunge start
//! are not built yet.

use std::f64::consts::TAU;

use crate::geo2d::Point2;

use super::fence::{Fence, distances};
use super::grid::Grid;
use super::path::{Pose, Start};

/// The clearance height of a link over the stock (mm above the floor).
pub(super) const CLEAR_Z: f64 = 15.0;
/// The side (mm) of the squares the start is looked for on.
const SQUARE: f64 = 1.0;
/// A square counts as stock where this share of its cells stand: thinner
/// films (one cell along a wall) start no pass.
const MIN_SHARE: f64 = 0.05;
/// The gap (mm) between the start's disc and the stock: at least, at most.
const GAP_MIN: f64 = 0.05;
const GAP_MAX: f64 = 1.5;
/// The start heads this far (deg) in to the stock from along it.
const INTO: f64 = 30.0;
/// Most legal squares tried for one start.
const TRIES: usize = 600;
/// The stock is felt for on rings this far apart (mm), with points this
/// far apart (mm) on each ring.
const RING_STEP: f64 = 0.05;
const RING_PITCH: f64 = 0.1;

/// One straight leg: from (x, y, z) to (x, y, z).
#[derive(Clone, Copy, Debug)]
pub(super) struct Leg {
    pub a: Point2,
    pub za: f64,
    pub b: Point2,
    pub zb: f64,
}

impl Leg {
    pub fn len(&self) -> f64 {
        let (dx, dy, dz) = (self.b.x - self.a.x, self.b.y - self.a.y, self.zb - self.za);
        (dx * dx + dy * dy + dz * dz).sqrt()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum LinkKind {
    /// Straight at the floor.
    Floor,
    /// Up to clearance, over, down.
    Over,
}

#[derive(Clone, Debug)]
pub(super) struct Link {
    pub kind: LinkKind,
    pub legs: Vec<Leg>,
}

/// The link from `a` to `b` (both at the floor) for a cutter of radius `r`
/// on the standing stock `grid`, its centre kept to `hard`.
pub(super) fn link(grid: &Grid, hard: &Fence, r: f64, a: Point2, b: Point2) -> Link {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let len = dx.hypot(dy);
    let low = len <= 1e-9 || {
        let u = Point2::new(dx / len, dy / len);
        // A cell less than the radius: the cells the passes' capsules left
        // standing at their very edge are not met by a disc that only
        // grazes them.
        hard.ray(a, u, len, 0.05) && grid.clear(a, b, r - grid.h)
    };
    if low {
        Link { kind: LinkKind::Floor, legs: vec![Leg { a, za: 0.0, b, zb: 0.0 }] }
    } else {
        Link {
            kind: LinkKind::Over,
            legs: vec![Leg { a, za: 0.0, b: a, zb: CLEAR_Z }, Leg { a, za: CLEAR_Z, b, zb: CLEAR_Z }, Leg { a: b, za: CLEAR_Z, b, zb: 0.0 }],
        }
    }
}

/// The nearest standing stock seen from `p` past `from` (mm), up to `most`
/// (mm): its distance and the unit way to it (the mean of the ways on the
/// first ring that meets stock).
fn nearest(grid: &Grid, p: Point2, from: f64, most: f64) -> Option<(f64, Point2)> {
    let mut rr = from.max(0.0);
    while rr <= most {
        let n = ((TAU * rr / RING_PITCH).ceil() as usize).max(16);
        let (mut sx, mut sy, mut hits) = (0.0, 0.0, 0usize);
        for k in 0..n {
            let (s, c) = (TAU * k as f64 / n as f64).sin_cos();
            if grid.at(Point2::new(p.x + rr * c, p.y + rr * s)) {
                (sx, sy, hits) = (sx + c, sy + s, hits + 1);
            }
        }
        if hits > 0 {
            let l = sx.hypot(sy);
            return (l > 1e-9).then(|| (rr, Point2::new(sx / l, sy / l)));
        }
        rr += RING_STEP;
    }
    None
}

/// Where the next pass starts: a centre on `fence` whose disc of radius
/// `r` stands clear of stock by [`GAP_MIN`] to [`GAP_MAX`], the nearest to
/// `tool`, heading along the stock with the stock on the right (`climb`)
/// or the left; none within `ban` (mm) of a place in `banned`. The pass
/// then turns in to the stock by itself, so its first bite is light.
/// `None` where no square beside the standing stock gives one.
pub(super) fn start(grid: &Grid, fence: &Fence, r: f64, climb: bool, tool: Point2, banned: &[Point2], ban: f64) -> Option<Start> {
    let k = ((SQUARE / grid.h).round() as usize).max(1);
    let side = k as f64 * grid.h;
    let far = ((r + GAP_MAX) / side).ceil() as usize + 2;
    let (o, sx, sy, count) = grid.squares(k, far);
    let full = (k * k) as f64;
    let on: Vec<bool> = count.iter().map(|&c| f64::from(c) >= MIN_SHARE * full).collect();
    if !on.iter().any(|&b| b) {
        return None;
    }
    let d = distances(&on, (sx, sy), far);
    // Squares about a radius off the stock (their centres within a square
    // either way of the band the start must stand in).
    let (lo, hi) = ((r + GAP_MIN) / side - 1.5, (r + GAP_MAX) / side + 1.5);
    let mut cand: Vec<(f64, Point2)> = d
        .iter()
        .enumerate()
        .filter(|&(_, &v)| f64::from(v) >= lo && f64::from(v) <= hi)
        .map(|(i, _)| Point2::new(o.x + ((i % sx) as f64 + 0.5) * side, o.y + ((i / sx) as f64 + 0.5) * side))
        .filter(|p| fence.depth(*p).is_some() && !banned.iter().any(|b| (b.x - p.x).hypot(b.y - p.y) < ban))
        .map(|p| ((p.x - tool.x).hypot(p.y - tool.y), p))
        .collect();
    cand.sort_by(|a, b| a.0.total_cmp(&b.0));
    for &(_, p0) in cand.iter().take(TRIES) {
        let mut p = p0;
        let mut seen = nearest(grid, p, 0.5 * r, r + GAP_MAX + side);
        // Too near: back off along the way to the stock, once.
        if let Some((dd, n)) = seen.filter(|s| s.0 < r + GAP_MIN) {
            let back = r + 0.5 * (GAP_MIN + GAP_MAX) - dd;
            p = Point2::new(p.x - back * n.x, p.y - back * n.y);
            seen = nearest(grid, p, 0.5 * r, r + GAP_MAX + side);
        }
        let Some((dd, n)) = seen else { continue };
        let near_ban = banned.iter().any(|b| (b.x - p.x).hypot(b.y - p.y) < ban);
        if near_ban || !(r + GAP_MIN..=r + GAP_MAX).contains(&dd) || fence.depth(p).is_none() || !grid.clear(p, p, r + GAP_MIN) {
            continue;
        }
        // Along the stock, the stock on the right of the travel for climb
        // milling, turned in to it by [`INTO`]: the pass meets it within a
        // few steps (it holds the target itself).
        let t = if climb { Point2::new(-n.y, n.x) } else { Point2::new(n.y, -n.x) };
        let (si, co) = INTO.to_radians().sin_cos();
        let u = Point2::new(co * t.x + si * n.x, co * t.y + si * n.y);
        return Some(Start { pose: Pose { p, u }, straight: 0.0 });
    }
    None
}
