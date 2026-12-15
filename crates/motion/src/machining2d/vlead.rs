//! The vertical leads of the Steered 2D Adaptive op: where the tool comes
//! down to the cut (or leaves it) in air, it does so by a quarter arc in
//! the vertical plane, rapid down to the arc's top, the arc ending level at
//! the cut Z tangent to the pass start; the exit is its mirror. The steered
//! mapper (`adaptive_steered`) decides and proves each lead on the replayed
//! grid; this module only posts what it is given, as a fan of short feed
//! lines within the chord tolerance (also in an axis plane).
//! Provenance: the vertical arc lead-in/out of public CAM practice
//! (handbook account of tangent entry/exit arcs); the geometry is ours.

use std::sync::atomic::{AtomicU64, Ordering};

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
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct VArc {
    pub at: Point2,
    pub dir: Point2,
    pub r: f64,
}

/// A decided lead: an arc, or none (radius 0, or it did not fit).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum VLead {
    Arc(VArc),
    Straight,
}

/// Every lead of one plan, indexed like `Motion::micro` (`None`: a low
/// return, unchanged). `misfit` counts the arcs that did not fit.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct VLeads {
    pub seat: Option<VLead>,
    pub joins_in: Vec<Option<VLead>>,
    pub joins_out: Vec<Option<VLead>>,
    pub last_out: Option<VLead>,
    pub misfit: usize,
    /// What the posted leads drop by rapid where the ladder's own entry fed
    /// or plunged (seat arcs, and the high-return joins that the old link
    /// plunged; mm, summed over the levels); read by the adapter's budget.
    pub entry_drop: Tally,
}

/// A running sum of lengths (mm) that a shared, immutable lead set collects
/// while the ladder posts: the bits of an `f64` in an atomic.
#[derive(Debug, Default)]
pub(crate) struct Tally(AtomicU64);

impl Tally {
    pub(crate) fn add(&self, v: f64) {
        if !(v.is_finite() && v > 0.0) {
            return;
        }
        let mut cur = self.0.load(Ordering::Relaxed);
        while let Err(seen) = self.0.compare_exchange_weak(cur, (f64::from_bits(cur) + v).to_bits(), Ordering::Relaxed, Ordering::Relaxed) {
            cur = seen;
        }
    }

    pub(crate) fn get(&self) -> f64 {
        f64::from_bits(self.0.load(Ordering::Relaxed))
    }

    /// Starts the sum again (each emit of a lead set counts only its own seats).
    pub(crate) fn reset(&self) {
        self.0.store(0.0f64.to_bits(), Ordering::Relaxed);
    }
}

impl Clone for Tally {
    fn clone(&self) -> Self {
        Self(AtomicU64::new(self.0.load(Ordering::Relaxed)))
    }
}

impl PartialEq for Tally {
    fn eq(&self, o: &Self) -> bool {
        self.get() == o.get()
    }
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

/// Rapid to the entry arc's top over `travel` (a plane the tool may cross
/// at), then the arc onto `a.at` at plane `z`.
pub(crate) fn enter(b: &mut PathBuilder, a: &VArc, z: f64, travel: f64, feed: f64) {
    let s = a.run_end(-1.0);
    let top = z + a.r;
    super::move_role::rapid(b, Point3::new(s.x, s.y, travel.max(top)));
    super::move_role::rapid(b, Point3::new(s.x, s.y, top));
    post_fan(b, &a.fan(z, true), feed);
}

/// The exit arc from where the tool stands (the cut's end, at `a.at`).
pub(crate) fn leave(b: &mut PathBuilder, a: &VArc, z: f64, feed: f64) {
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
pub(super) fn seat(b: &mut PathBuilder, e: Point2, z: f64, tz: f64, mat_top: f64, m: &Motion) -> Option<()> {
    let leads = m.vleads.as_deref()?;
    let Some(VLead::Arc(a)) = leads.seat else { return None };
    m.air_seat?;
    if !super::move_role::in_seat(m, e) {
        return None;
    }
    // The ladder's own seat rapids to the feed-start stop and feeds the rest;
    // the arc's rapid runs on down to its top: that stretch is told to the
    // budget (the adapter allows it), never hidden.
    let from = b.at().z;
    let ap = &m.links.approach;
    let stop = match ap.feed_start.rapid_stop(ap.plunge_height, mat_top, m.hop_z) {
        Ok(Some(hz)) if hz.is_finite() && hz < from && hz > z => hz,
        _ => from,
    };
    leads.entry_drop.add(stop - (z + a.r));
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
    // Where the ladder's own link would end in a plunge (the gap and the
    // crossing fallbacks), the descent to the landing is an uncounted feed
    // there and a counted rapid here: that stretch is told to the budget.
    // Probed on the builder as the ladder finds it, before the exit arc.
    let n0 = b.moves().len();
    let mut old = b.clone();
    super::microlift::link(&mut old, ret, z, mat_top, m);
    let plunges = old.moves().get(n0..).is_some_and(|ms| ms.iter().any(|mv| mv.kind == MoveKind::Plunge));
    if let VLead::Arc(x) = out {
        leave(b, x, z, m.feed);
    }
    let landing = z + match inn {
        VLead::Arc(x) => x.r,
        VLead::Straight => ret.lift,
    };
    if plunges {
        leads.entry_drop.add((hop - landing).max(0.0));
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
