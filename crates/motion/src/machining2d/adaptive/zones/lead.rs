//! The horizontal lead arcs of the zone plan (plan 3.5, F42, F43, DD): the
//! arc of the asked radius and sweep that ends tangent on a walk's start
//! (the lead-in), and its mirror off a walk's end (the lead-out). This file
//! is the geometry alone: which walks owe an arc, its stock, its load and
//! its links are `adaptive::leads`'. An arc has the radius and the sweep
//! asked or is not made: nothing here makes one smaller.
//! Provenance: the tangential arc lead of machining handbooks, laid in the
//! cut plane; the fan and the hull that bracket an arc are elementary
//! geometry of the circle. Our own design.

use crate::geo2d::{Point2, Region};

use super::ZoneError;
use super::entry::within;

/// The most an arc's chords may stand off it (mm): its fan and its hull.
const SAG: f64 = 0.002;

/// The most chords of one arc.
const MAX_CHORDS: usize = 2048;

/// The arc asked: its radius (mm) and its sweep (radians, at most a
/// quarter turn).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arc {
    pub radius: f64,
    pub sweep: f64,
}

/// One lead arc, in the order the tool walks it.
#[derive(Clone, Debug, PartialEq)]
pub struct Lead {
    pub center: Point2,
    pub ccw: bool,
    /// Its inscribed chords, first point to last.
    pub fan: Vec<Point2>,
    /// Its circumscribed chords: the arc lies between the two.
    pub hull: Vec<Point2>,
}

impl Lead {
    /// Where the tool lands before the arc (a lead-in) or leaves the cut
    /// (a lead-out): the end that is not on the walk.
    pub fn free(&self, onto: bool) -> Point2 {
        let end = if onto { self.fan.first() } else { self.fan.last() };
        end.copied().unwrap_or(self.center)
    }

    /// Is the whole arc in `legal` (its disc off every wall)?
    pub fn legal(&self, legal: &Region) -> Result<bool, ZoneError> {
        Ok(within(legal, &self.fan)? && within(legal, &self.hull)?)
    }
}

fn rot(v: Point2, t: f64) -> Point2 {
    let (s, c) = t.sin_cos();
    Point2::new(v.x * c - v.y * s, v.x * s + v.y * c)
}

/// The arc `a` that ends (`onto`) or starts at `at`, tangent there to the
/// unit direction `dir` of the motion, its centre on the `left` of the
/// motion or on the right; `None` for an arc that is no arc.
pub fn arc_at(at: Point2, dir: Point2, a: Arc, onto: bool, left: bool) -> Option<Lead> {
    let (rho, sweep) = (a.radius, a.sweep);
    if !(rho.is_finite() && rho > SAG && sweep.is_finite() && sweep > 0.0 && at.x.is_finite() && at.y.is_finite() && ((dir.x.hypot(dir.y)) - 1.0).abs() < 1e-6) {
        return None;
    }
    let n = if left { Point2::new(-dir.y, dir.x) } else { Point2::new(dir.y, -dir.x) };
    let center = Point2::new(at.x + rho * n.x, at.y + rho * n.y);
    // A turn to the left runs counter-clockwise about a centre on the left.
    let turn = if left { sweep } else { -sweep };
    let end = Point2::new(at.x - center.x, at.y - center.y);
    let first = if onto { rot(end, -turn) } else { end };
    let half = (1.0 - SAG / rho).clamp(-1.0, 1.0).acos();
    let k = (sweep / (2.0 * half)).ceil().max(1.0);
    if !(k.is_finite() && k <= MAX_CHORDS as f64) {
        return None;
    }
    let step = turn / k;
    let on = |t: f64, grow: f64| {
        let v = rot(first, t);
        Point2::new(center.x + v.x * grow, center.y + v.y * grow)
    };
    let k = k as usize;
    let mut fan: Vec<Point2> = (0..=k).map(|i| on(step * i as f64, 1.0)).collect();
    // The walk's own point, not a rounding off it.
    let join = if onto { fan.last_mut() } else { fan.first_mut() };
    *join? = at;
    let grow = 1.0 / (0.5 * step.abs()).cos();
    let mut hull = vec![fan[0]];
    hull.extend((0..k).map(|i| on(step * (i as f64 + 0.5), grow)));
    hull.push(fan[k]);
    Some(Lead { center, ccw: left, fan, hull })
}
