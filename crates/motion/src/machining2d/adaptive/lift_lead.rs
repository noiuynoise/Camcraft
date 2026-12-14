//! The return between two led passes (`leads`): off the plane on the
//! lead-out's vertical arc, across over the cleared floor, onto the plane
//! on the lead-in's. The link law is `lift_link`'s; what is asked more
//! here is that the parts under the lift - the vertical arcs, or the
//! straight climb and drop that stand in where one side has no lead -
//! stand clear of all stock to cut with the whole tool disc, without the
//! traverse's graze: the tool is at the cutting Z before it meets stock.
//! Ours.

use crate::geo2d::Point2;
use crate::machining2d::lead_rise::Rise;

use super::lift_link::{GRAZE, Leg, LinkLaw, ORBIT_GAP, Return, crosses_any, legs, lifts};
use super::route::route;

/// The ends of a led return: where the last pass ended and how the tool
/// leaves the plane there - on a vertical arc, else along `up` (empty:
/// straight up) - and how it comes onto the next pass - on a vertical arc,
/// else down `down`, which ends where that pass begins.
#[derive(Clone, Debug)]
pub(super) struct Ends {
    pub from: Point2,
    pub off: Option<Rise>,
    pub up: Vec<Point2>,
    pub down: Vec<Point2>,
    pub on: Option<Rise>,
    /// Is the landing a lead's: over no stock at all with the whole disc?
    pub clear: bool,
}

impl LinkLaw<'_> {
    /// Is the vertical arc's run (the straight stretch under it, to the
    /// height `h`) in the legal centres with the whole disc over no stock?
    pub(super) fn rise_clear(&self, r: &Rise, h: f64) -> bool {
        let (a, b) = (r.top(h), r.at);
        crate::machining2d::slots::chord_clears(self.center, a, b) && self.ras.capsule_clear(a, b, self.r) && self.off_orbit(a, b)
    }

    /// The first legal led return between `e`, at the lowest lift no
    /// earlier return crosses; routed on `map` where the straight one is
    /// not legal. The vertical arcs' runs are clear of the exact stock too
    /// (`clear`). `None` where there is none.
    pub(super) fn led(&self, e: &Ends, map: &dyn Fn() -> std::rc::Rc<Vec<f64>>, clear: &dyn Fn(&[Point2]) -> bool) -> Option<Return> {
        let &to = e.down.last()?;
        for lift in lifts(self.lift) {
            // A higher lift asks for no less room.
            if [&e.off, &e.on].into_iter().flatten().any(|r| !self.rise_clear(r, lift)) {
                return None;
            }
            let a = e.off.map_or(e.up.last().copied().unwrap_or(e.from), |r| r.top(lift));
            let b = e.on.map_or(e.down.first().copied().unwrap_or(to), |r| r.top(lift));
            let via = if self.leg_ok(a, b) {
                Vec::new()
            } else {
                match route(self.ras, &map(), a, b, (self.r - GRAZE, self.orbit, ORBIT_GAP), &|u, v| self.leg_ok(u, v)) {
                    Some(via) => via,
                    None => continue,
                }
            };
            let up = if e.off.is_some() { Vec::new() } else { e.up.clone() };
            let down = if e.on.is_some() { vec![to] } else { e.down.clone() };
            let ret = Return { lift, up, via, down, off: e.off, on: e.on, ..Return::default() };
            let lg = legs(e.from, &ret);
            let rises = || [&e.off, &e.on].into_iter().flatten().all(|r| clear(&[r.top(lift), r.at]));
            if self.lands(&ret, &lg, e.clear) && !crosses_any(&lg, self.links) && rises() {
                return Some(ret);
            }
        }
        None
    }

    /// The led return over the retract plane, where no lifted one reaches:
    /// up off the plane, across in rapid, and down in rapid at the lead-in's
    /// free end to the least lift, then onto the plane on its vertical arc.
    /// The rapid's column and the arc's run stand over no stock on the
    /// planner's cells and by `clear`, which reads the exact areas cut so far
    /// (a strip thinner than a cell is never rapided onto, issue #1169).
    /// `None` where the pass has no lead-in.
    pub(super) fn led_high(&self, e: &Ends, clear: &dyn Fn(&[Point2]) -> bool) -> Option<Return> {
        let &to = e.down.last()?;
        let lift = self.lift;
        if !e.clear || e.off.is_some_and(|r| !self.rise_clear(&r, r.radius)) || e.on.is_some_and(|r| !self.rise_clear(&r, lift)) {
            return None;
        }
        let top = e.on.map_or(to, |r| r.top(lift));
        let run = if e.on.is_some() { vec![top, to] } else { vec![to] };
        if !self.off_orbit(top, to) || !self.ras.stock_clear(top, self.r) || !self.ras.stock_clear(to, self.r) || !clear(&run) || e.off.is_some_and(|r| !clear(&[r.top(r.radius), r.at])) {
            return None;
        }
        let ret = Return { lift, high: true, down: vec![to], off: e.off, on: e.on, ..Return::default() };
        (!crosses_any(&legs(e.from, &ret), self.links)).then_some(ret)
    }

    /// Does the part of the return under its lift, coming down, meet no
    /// stock: none at all for a lead's landing, no more than the planner's
    /// own landings where the pass starts as planned?
    fn lands(&self, ret: &Return, lg: &[Leg], clear: bool) -> bool {
        if ret.on.is_some() {
            return true;
        }
        let fall: Vec<&Leg> = lg.iter().rev().take_while(|l| l.3 < l.2).collect();
        let Some(&end) = ret.down.last() else { return false };
        if clear {
            return self.ras.stock_clear(end, self.r) && fall.iter().all(|l| self.ras.capsule_clear(l.0, l.1, self.r));
        }
        (ret.down.len() > 1 || self.plunge_clear(end)) && fall.iter().all(|l| self.ras.peek(&[l.0, l.1], self.rim, self.step) <= self.bite)
    }
}
