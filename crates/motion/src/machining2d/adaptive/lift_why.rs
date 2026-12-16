//! Why a piece of the microlift plan (`lift`) was reached by the ladder's
//! retract hop: the first law of `lift_link` that no return to it passed,
//! named, so the plan's notes say what forced each retract and plunge
//! and a measurement can count the hops by cause. A reading only: it
//! proves nothing and changes no plan.
//! Provenance: ours; it re-asks the laws of `lift_link` (provenance
//! there), no vendor material consulted.

use crate::geo2d::Point2;

use super::lift_link::{LIFTS, LinkLaw, Return, ramps_of};
use super::lift_split::Piece;
use super::route::route;

/// No descent onto the piece reads air on the stock as it stands.
pub(super) const LANDING: &str = "no descent onto the pass start reads air (stock stands on its lead)";
/// The descents that read air start where a traverse may not end.
pub(super) const STRIP: &str = "no descent that reads air starts where a traverse may end (the lead rides the strip left on a wall)";
/// A return is legal in the plane, but crosses an earlier return.
pub(super) const CROSSING: &str = "every return to the pass start crosses an earlier return at every lift";
/// Only the entry orbit's circle stands between.
pub(super) const ORBIT: &str = "every return to the pass start runs over the entry orbit";
/// Standing stock or a wall stands between, and no route goes round it.
pub(super) const BLOCKED: &str = "no cleared way to the pass start (standing stock or a wall between)";

impl LinkLaw<'_> {
    /// Does the descent `down` (a ramp of `p`, or its first point alone)
    /// read air, whatever the traverse onto it?
    fn lands(&self, down: &[Point2]) -> bool {
        match down {
            [] => false,
            [t] => self.ras.stock_clear(*t, self.rim + self.ras.h),
            _ => self.ras.peek(down, self.rim, self.step) <= self.bite,
        }
    }

    /// Is a return from `a` onto a ramp of `p` legal in the plane
    /// (straight, or routed over the free-space map `clear`)?
    fn any_xy(&self, a: Point2, p: &Piece, clear: &[f64]) -> bool {
        ramps_of(p).into_iter().any(|down| {
            let Some(&t) = down.first() else { return false };
            let straight = Return { lift: LIFTS[0], high: false, up: Vec::new(), via: Vec::new(), down: down.clone() };
            if self.legal_xy(a, &straight) {
                return true;
            }
            let rad = self.r - super::lift_link::GRAZE;
            route(self.ras, clear, a, t, (rad, self.orbit, super::lift_link::ORBIT_GAP), &|u, v| self.leg_ok(u, v))
                .is_some_and(|via| self.legal_xy(a, &Return { via, ..straight }))
        })
    }

    /// Why no return from `a` reaches `p` (asked after every try of
    /// `lift::schedule` failed): the first law none passes.
    pub(super) fn why_hop(&self, a: Point2, p: &Piece, clear: &[f64]) -> &'static str {
        if !ramps_of(p).iter().any(|d| self.lands(d)) {
            return LANDING;
        }
        if !ramps_of(p).iter().any(|d| self.lands(d) && d.first().is_some_and(|&t| self.open(t))) {
            return STRIP;
        }
        if self.any_xy(a, p, clear) {
            return CROSSING;
        }
        let free = LinkLaw { orbit: (self.orbit.0, 0.0), ..*self };
        if self.orbit.1 > 1e-6 && free.any_xy(a, p, clear) {
            return ORBIT;
        }
        BLOCKED
    }
}

/// The note of the hops by cause: `whys` in the order they were taken.
pub(super) fn note(whys: &[&'static str]) -> Option<String> {
    let mut tally: Vec<(&'static str, usize)> = Vec::new();
    for &w in whys {
        match tally.iter_mut().find(|t| t.0 == w) {
            Some(t) => t.1 += 1,
            None => tally.push((w, 1)),
        }
    }
    let parts: Vec<String> = tally.iter().map(|(w, n)| format!("{n} x {w}")).collect();
    (!parts.is_empty()).then(|| format!("{HOP_WHY}{}", parts.join("; ")))
}

/// The first words of the note of [`note`].
pub(crate) const HOP_WHY: &str = "adaptive: retract hops by cause - ";
