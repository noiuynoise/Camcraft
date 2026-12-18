//! The fronts of the standing stock, for the link planner: a front is the
//! line a cutter's centre follows beside what still stands (an iso-line of
//! the distance to the stock, about a radius off it), walked in the way a
//! pass travels (the stock on the right for climb milling). A pass should
//! start where its front begins: where the front comes off the wall (a
//! sliver of stock against the part), at a kink (a corner of the stock),
//! or, on a front that closes round on itself, at its sharpest corner, so
//! it carries on round the stock lengthwise instead of chipping across it.
//! The features are the user's (2D Adaptive ledger, DM, 2026-12-14); the
//! tracing (marching along an iso-line of a distance field, projected back
//! by its gradient) is a textbook method, our own code.

use crate::geo2d::Point2;

use super::fence::Fence;

/// A distance field on squares: per square, the distance (in squares,
/// centre to centre) to the nearest square of stock, read between centres
/// by bilinear weights.
pub(super) struct Field<'a> {
    pub o: Point2,
    pub side: f64,
    pub sx: usize,
    pub sy: usize,
    pub d: &'a [f32],
    /// Distances told up to this (squares); past it the field is flat.
    pub far: f64,
}

impl Field<'_> {
    /// The distance (squares) at `p`.
    pub fn at(&self, p: Point2) -> f64 {
        let fx = (p.x - self.o.x) / self.side - 0.5;
        let fy = (p.y - self.o.y) / self.side - 0.5;
        if !(fx.is_finite() && fy.is_finite()) || fx < 0.0 || fy < 0.0 {
            return self.far + 1.0;
        }
        let (ix, iy) = (fx.floor() as usize, fy.floor() as usize);
        if ix + 1 >= self.sx || iy + 1 >= self.sy {
            return self.far + 1.0;
        }
        let (ax, ay) = (fx - ix as f64, fy - iy as f64);
        let v = |x: usize, y: usize| self.d.get(x + y * self.sx).map_or(self.far + 1.0, |v| f64::from(*v));
        let lo = v(ix, iy) * (1.0 - ax) + v(ix + 1, iy) * ax;
        let hi = v(ix, iy + 1) * (1.0 - ax) + v(ix + 1, iy + 1) * ax;
        lo * (1.0 - ay) + hi * ay
    }

    /// The gradient (squares per mm) at `p`.
    pub fn grad(&self, p: Point2) -> Point2 {
        let e = 0.5 * self.side;
        let gx = (self.at(Point2::new(p.x + e, p.y)) - self.at(Point2::new(p.x - e, p.y))) / (2.0 * e);
        let gy = (self.at(Point2::new(p.x, p.y + e)) - self.at(Point2::new(p.x, p.y - e))) / (2.0 * e);
        Point2::new(gx, gy)
    }
}

/// Why a trace stopped: what is at that end of the front.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Stop {
    /// The front runs into the part (the edge of the legal centres): a
    /// sliver of stock against the wall.
    Wall,
    /// The front turns sharply: a corner of the stock, or two fronts meet.
    Kink,
    /// The front came round to where it began.
    Closed,
    /// The stock is gone or too far (the field is flat or lost).
    Lost,
    /// Traced as far as a trace goes.
    Long,
}

/// The step (mm) of a trace.
pub(super) const STEP: f64 = 0.5;
/// The sharpest turn (deg) of one step that is still the same front.
const KINK: f64 = 45.0;
/// The least slope (squares per square) of the field on a front.
const FLAT: f64 = 0.3;

fn unit(v: Point2) -> Option<Point2> {
    let l = v.x.hypot(v.y);
    (l.is_finite() && l > 1e-9).then(|| Point2::new(v.x / l, v.y / l))
}

/// `p` moved onto the iso-line `iso` (squares) by the gradient; `None`
/// where the field is flat there or it does not settle.
pub(super) fn settle(f: &Field, p: Point2, iso: f64) -> Option<Point2> {
    let mut q = p;
    for _ in 0..4 {
        let g = f.grad(q);
        let gg = g.x * g.x + g.y * g.y;
        let flat = gg * f.side * f.side;
        // NaN is refused too, as the negated `>=` it replaces refused it.
        if flat.is_nan() || flat < FLAT * FLAT {
            return None;
        }
        let e = f.at(q) - iso;
        q = Point2::new(q.x - e * g.x / gg, q.y - e * g.y / gg);
    }
    ((f.at(q) - iso).abs() < 0.25).then_some(q)
}

/// The way along the front at `p` (unit): the stock on the right of it
/// for `climb`, on the left else.
pub(super) fn along(f: &Field, p: Point2, climb: bool) -> Option<Point2> {
    let g = f.grad(p);
    let n = unit(Point2::new(-g.x, -g.y))?;
    Some(if climb { Point2::new(-n.y, n.x) } else { Point2::new(n.y, -n.x) })
}

/// The front through `p0` (already on the iso-line), traced the way a pass
/// travels (`fwd`) or against it, up to `most` mm: the points from `p0` on,
/// and why it stopped.
pub(super) fn trace(f: &Field, fence: &Fence, p0: Point2, iso: f64, climb: bool, fwd: bool, most: f64) -> (Vec<Point2>, Stop) {
    let sign = if fwd { 1.0 } else { -1.0 };
    let mut pts = vec![p0];
    let Some(mut t) = along(f, p0, climb) else { return (pts, Stop::Lost) };
    let cos_kink = KINK.to_radians().cos();
    let mut len = 0.0;
    loop {
        if len >= most {
            return (pts, Stop::Long);
        }
        let Some(&p) = pts.last() else { return (pts, Stop::Lost) };
        let guess = Point2::new(p.x + sign * STEP * t.x, p.y + sign * STEP * t.y);
        let Some(q) = settle(f, guess, iso) else { return (pts, Stop::Lost) };
        let Some(tq) = along(f, q, climb) else { return (pts, Stop::Lost) };
        if tq.x * t.x + tq.y * t.y < cos_kink {
            return (pts, Stop::Kink);
        }
        if fence.depth(q).is_none() {
            return (pts, Stop::Wall);
        }
        len += (q.x - p.x).hypot(q.y - p.y);
        if len > 8.0 * STEP && (q.x - p0.x).hypot(q.y - p0.y) < 0.75 * STEP {
            return (pts, Stop::Closed);
        }
        pts.push(q);
        t = tq;
    }
}

/// The turn (rad, toward the stock positive) of the front `pts` at `i`,
/// read over `k` points either way; `pts` closes round on itself.
pub(super) fn turn_at(pts: &[Point2], i: usize, k: usize, climb: bool) -> f64 {
    let n = pts.len();
    if n < 2 * k + 1 {
        return 0.0;
    }
    let (a, b, c) = (pts[(i + n - k) % n], pts[i], pts[(i + k) % n]);
    let (u, v) = (Point2::new(b.x - a.x, b.y - a.y), Point2::new(c.x - b.x, c.y - b.y));
    let ang = (u.x * v.y - u.y * v.x).atan2(u.x * v.x + u.y * v.y);
    // The stock on the right (climb): a turn to the right (negative) goes
    // round the stock.
    if climb { -ang } else { ang }
}
