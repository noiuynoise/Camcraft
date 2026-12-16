//! The vertical leads of the Steered 2D Adaptive op: where the tool comes
//! down to the cut (or leaves it) in air, it does so by a quarter arc in
//! the vertical plane, rapid down to the arc's top, the arc ending level at
//! the cut Z tangent to the pass start; the exit is its mirror. The steered
//! mapper (`adaptive_steered`) decides and proves each lead on the replayed
//! grid; this module only posts what it is given, as a fan of short feed
//! lines within the chord tolerance (also in an axis plane).
//! Provenance: the vertical arc lead-in/out of public CAM practice
//! (handbook account of tangent entry/exit arcs); the geometry is ours.

use crate::approach::Approach;
use crate::cl::{MoveKind, MoveRole, PathBuilder};
use crate::fed_retract;
use crate::geo2d::Point2;
use crate::geometry::Point3;

use super::adaptive::Return;
use super::levels::Motion;

/// The largest sagitta of one posted chord of a lead's arc (mm).
pub(crate) const FAN_SAGITTA: f64 = 0.0025;
/// Most chords of one lead's fan (a runaway radius never loops).
const MAX_CHORDS: usize = 4096;

/// One vertical arc: the floor point it lands on (entry) or leaves (exit),
/// the unit XY direction of motion there, and its radius (= its drop).
/// With `xy`, the XY lead arc at the cut plane between `at` and the pass:
/// an entry lands on `at` = `xy.from` and runs the XY arc onto the pass
/// start; an exit runs the XY arc off the cut end onto `at` = `xy.to`,
/// then rises. `dir` is then the XY arc's tangent at `at`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct VArc {
    pub at: Point2,
    pub dir: Point2,
    pub r: f64,
    pub xy: Option<XyArc>,
}

/// One XY lead arc at the cut plane: a quarter circle about `c` of radius
/// `r`, run from `from` to `to`, counter-clockwise when `ccw`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct XyArc {
    pub c: Point2,
    pub r: f64,
    pub from: Point2,
    pub to: Point2,
    pub ccw: bool,
}

impl XyArc {
    /// The unit normal of the unit `d` on its `left` side (else its right).
    fn normal(d: Point2, left: bool) -> Point2 {
        let s = if left { 1.0 } else { -1.0 };
        Point2::new(-s * d.y, s * d.x)
    }

    /// The lead-in onto the pass start `b`, which the pass leaves along the
    /// unit `d`: a quarter circle from the `left` (of `d`) side, starting at
    /// `b - r d + r n` heading `-n` and ending at `b` heading `d`.
    pub(crate) fn lead_in(b: Point2, d: Point2, r: f64, left: bool) -> XyArc {
        let n = Self::normal(d, left);
        let c = Point2::new(b.x + r * n.x, b.y + r * n.y);
        XyArc { c, r, from: Point2::new(c.x - r * d.x, c.y - r * d.y), to: b, ccw: left }
    }

    /// The lead-out off the cut end `a`, reached along the unit `d`: a
    /// quarter circle to the `left` (of `d`) side, from `a` heading `d` to
    /// `a + r d + r n` heading `n`.
    pub(crate) fn lead_out(a: Point2, d: Point2, r: f64, left: bool) -> XyArc {
        let n = Self::normal(d, left);
        let c = Point2::new(a.x + r * n.x, a.y + r * n.y);
        XyArc { c, r, from: a, to: Point2::new(c.x + r * d.x, c.y + r * d.y), ccw: left }
    }

    /// The unit tangent of motion at `p` on the circle.
    pub(crate) fn tangent(&self, p: Point2) -> Point2 {
        let len = (p.x - self.c.x).hypot(p.y - self.c.y);
        let (x, y) = if len > 0.0 { ((p.x - self.c.x) / len, (p.y - self.c.y) / len) } else { (0.0, 0.0) };
        if self.ccw { Point2::new(-y, x) } else { Point2::new(y, -x) }
    }

    /// The chord points from `from` (left out) to `to` (exact, last), each
    /// chord's sagitta within [`FAN_SAGITTA`]; empty for a bad radius.
    pub(crate) fn fan(&self) -> Vec<Point2> {
        if !(self.r.is_finite() && self.r > 0.0) {
            return Vec::new();
        }
        let tau = std::f64::consts::TAU;
        let a0 = (self.from.y - self.c.y).atan2(self.from.x - self.c.x);
        let a1 = (self.to.y - self.c.y).atan2(self.to.x - self.c.x);
        let sweep = if self.ccw { (a1 - a0).rem_euclid(tau) } else { -(a0 - a1).rem_euclid(tau) };
        let step = 2.0 * (1.0 - (FAN_SAGITTA / self.r).min(1.0)).acos();
        let n = if step.is_finite() && step > 0.0 && sweep.is_finite() {
            ((sweep.abs() / step).ceil() as usize).clamp(1, MAX_CHORDS)
        } else {
            MAX_CHORDS
        };
        let mut pts: Vec<Point2> = (1..n)
            .map(|k| {
                let t = a0 + sweep * k as f64 / n as f64;
                Point2::new(self.c.x + self.r * t.cos(), self.c.y + self.r * t.sin())
            })
            .collect();
        pts.push(self.to);
        pts
    }

    /// The posted chords as segments, from `from` to `to`.
    pub(crate) fn chords(&self) -> Vec<(Point2, Point2)> {
        let mut prev = self.from;
        self.fan()
            .into_iter()
            .map(|p| {
                let s = (prev, p);
                prev = p;
                s
            })
            .collect()
    }
}

/// A decided lead: an arc, or none (radius 0, or it did not fit).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum VLead {
    Arc(VArc),
    Straight,
}

/// Every lead of one plan, indexed like `Motion::micro` (`None`: a low
/// return, unchanged). `misfit` counts the vertical arcs that did not fit, `xy_misfit` the XY arcs.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct VLeads {
    pub seat: Option<VLead>,
    pub joins_in: Vec<Option<VLead>>,
    pub joins_out: Vec<Option<VLead>>,
    pub last_out: Option<VLead>,
    pub misfit: usize,
    /// How many passes got no XY arc (their vertical lead is at the pass).
    pub xy_misfit: usize,
}

impl VArc {
    /// Where the entry arc starts on XY (and the exit arc ends).
    pub(crate) fn run_end(&self, sign: f64) -> Point2 {
        Point2::new(self.at.x + sign * self.r * self.dir.x, self.at.y + sign * self.r * self.dir.y)
    }

    /// The arc's chords from the top down to `at` (entry), or from `at`
    /// up to the top (exit), the start point left out. Height `z` is the
    /// cut plane; every point lies on the circle about `(at, z + r)`.
    pub(crate) fn fan(&self, z: f64, entry: bool) -> Vec<Point3> {
        if !(self.r.is_finite() && self.r > 0.0) {
            return Vec::new();
        }
        let step = 2.0 * (1.0 - (FAN_SAGITTA / self.r).min(1.0)).acos();
        let n = if step.is_finite() && step > 0.0 {
            ((std::f64::consts::FRAC_PI_2 / step).ceil() as usize).clamp(1, MAX_CHORDS)
        } else {
            MAX_CHORDS
        };
        let at = |phi: f64| {
            let out = self.r * phi.cos();
            Point3::new(self.at.x - out * self.dir.x, self.at.y - out * self.dir.y, z + self.r * (1.0 - phi.sin()))
        };
        let mut pts: Vec<Point3> = (1..n).map(|k| at(std::f64::consts::FRAC_PI_2 * k as f64 / n as f64)).collect();
        pts.push(Point3::new(self.at.x, self.at.y, z));
        if entry {
            return pts;
        }
        // Mirror: from `at` out along +dir, the top last.
        let mut up: Vec<Point3> = pts
            .iter()
            .rev()
            .skip(1)
            .map(|p| Point3::new(2.0 * self.at.x - p.x, 2.0 * self.at.y - p.y, p.z))
            .collect();
        up.push(Point3::new(self.at.x + self.r * self.dir.x, self.at.y + self.r * self.dir.y, z + self.r));
        up
    }
}

fn post_fan(b: &mut PathBuilder, pts: &[Point3], feed: f64) {
    super::move_role::tagged(b, MoveRole::Descent { in_air: true }, |b| {
        for &p in pts {
            b.push(MoveKind::Feed, p, Some(feed));
        }
    });
}

/// The XY lead arc at plane `z`, role Lead at the cut feed.
fn post_xy(b: &mut PathBuilder, x: &XyArc, z: f64, feed: f64) {
    super::move_role::tagged(b, MoveRole::Lead, |b| {
        for p in x.fan() {
            b.push(MoveKind::Feed, Point3::new(p.x, p.y, z), Some(feed));
        }
    });
}

/// Rapid to the entry arc's top over `travel` (a plane the tool may cross
/// at), then the arc onto `a.at` at plane `z`, then its XY arc (if any)
/// onto the pass start.
pub(crate) fn enter(b: &mut PathBuilder, a: &VArc, z: f64, travel: f64, feed: f64) {
    let s = a.run_end(-1.0);
    let top = z + a.r;
    super::move_role::rapid(b, Point3::new(s.x, s.y, travel.max(top)));
    super::move_role::rapid(b, Point3::new(s.x, s.y, top));
    post_fan(b, &a.fan(z, true), feed);
    if let Some(x) = &a.xy {
        post_xy(b, x, z, feed);
    }
}

/// The exit from where the tool stands (the cut's end): its XY arc (if
/// any) onto `a.at`, then the vertical arc up.
pub(crate) fn leave(b: &mut PathBuilder, a: &VArc, z: f64, feed: f64) {
    if let Some(x) = &a.xy {
        post_xy(b, x, z, feed);
    }
    post_fan(b, &a.fan(z, false), feed);
}

/// A straight drop in air: rapid down over `e` to `z + lift`, then a
/// vertical feed at the plunge feed onto `z`.
fn drop_straight(b: &mut PathBuilder, e: Point2, z: f64, lift: f64, travel: f64, plunge_feed: f64) {
    let top = z + lift;
    super::move_role::rapid(b, Point3::new(e.x, e.y, travel.max(top)));
    super::move_role::rapid(b, Point3::new(e.x, e.y, top));
    super::move_role::tagged(b, MoveRole::Descent { in_air: true }, |b| b.push(MoveKind::Feed, Point3::new(e.x, e.y, z), Some(plunge_feed)));
}

/// The walk-0 air seat by its entry arc, when the plan decided one: the
/// tool stands at the travel plane `tz`; `Some` when posted.
pub(super) fn seat(b: &mut PathBuilder, e: Point2, z: f64, tz: f64, _mat_top: f64, m: &Motion) -> Option<()> {
    let leads = m.vleads.as_deref()?;
    let Some(VLead::Arc(a)) = leads.seat else { return None };
    m.air_seat?;
    if !super::move_role::in_seat(m, e) {
        return None;
    }
    enter(b, &a, z, tz, m.feed);
    Some(())
}

/// The exit arc that ends a level: from the last cut's end, before the lift.
pub(super) fn level_exit(b: &mut PathBuilder, m: &Motion) {
    let Some(VLead::Arc(a)) = m.vleads.as_deref().and_then(|l| l.last_out) else { return };
    let z = b.at().z;
    leave(b, &a, z, m.feed);
}

/// A HIGH return by its leads: exit arc, up, across at the hop plane, down
/// to the entry arc's top, the arc. `false`: not led by arcs here (a low
/// return, or a plan with no leads) - the caller posts it as ever.
pub(super) fn high_link(b: &mut PathBuilder, ret: &Return, pi: usize, z: f64, mat_top: f64, m: &Motion) -> bool {
    let Some(leads) = m.vleads.as_deref() else { return false };
    let (Some(Some(inn)), Some(Some(out))) = (leads.joins_in.get(pi), leads.joins_out.get(pi)) else { return false };
    let Some(&e) = ret.down.last() else { return false };
    if !ret.high {
        return false;
    }
    let a: &Approach = &m.links.approach;
    let r_of = |l: &VLead| if let VLead::Arc(a) = l { a.r } else { 0.0 };
    let hop = m.hop_z.max(z + ret.lift).max(z + r_of(inn)).max(z + r_of(out));
    if let VLead::Arc(x) = out {
        leave(b, x, z, m.feed);
    }
    let hz = fed_retract::switch_z(a, mat_top, m.hop_z);
    super::move_role::tagged(b, MoveRole::AwayLink, |b| fed_retract::lift_up(b, hop, hz, a.retract_feed));
    match inn {
        VLead::Arc(x) => enter(b, x, z, hop, m.feed),
        VLead::Straight => drop_straight(b, e, z, ret.lift, hop, a.plunge(m.plunge_feed)),
    }
    true
}

#[cfg(test)]
#[path = "vlead_tests.rs"]
mod tests;
