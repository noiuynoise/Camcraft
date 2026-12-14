//! The lead part of law (V1): a move its emitter stated as a `Lead` MAY cut
//! (user decision DD2 of the 2D Adaptive plan), but only as a side cut that
//! eases in: it starts clear, and its disc never reaches further sideways
//! into standing stock than the load the operation asked. A slot, a wall
//! ahead, stock on both sides past the load or a thin wall too deep inside
//! the disc all hold the post. Provenance: our own design; the radial depth
//! of a side cut (ae) as machining handbooks define it.
//!
//! The reach is read against the stock that stood before the whole lead
//! (`run`: the Lead moves in a row at one height), so it is the side cut's
//! radial depth and not what one short line adds: `d - |q - c|` of the
//! nearest standing sample `q`, left and right of the path summed. Rays and
//! rings only sample the disc: the reading never exceeds the true one.

use super::probe::Cutter;
use super::rest::Rest;
use super::types::VerifyContext;

use crate::cl::{Move, MoveKind, MoveRole, Toolpath};
use crate::geo2d::Point2;

use super::feed_link::{ARC_TOL, FEED_LINK_FILM, LINK_FIT};

/// Rays about the centre, and rings along each, that the disc is read at.
const RAYS: usize = 48;
const RINGS: usize = 50;
/// Stations a lead is read at, at most; past it the lead is refused.
const MAX_STATIONS: usize = 4096;

/// What a lead did wrong.
pub(super) enum BadLead {
    /// It stands in stock where it starts.
    StartsInStock,
    /// Its side cut, ae/D, past the load allowed.
    Over(f64),
}

/// Is `m` level, so that it is a lead's XY part? (One that changes Z is
/// judged as a landing, with no stock allowed.)
pub(super) fn level(m: &Move, cx: &VerifyContext) -> bool {
    (m.from.z - m.to.z).abs() <= cx.z_tol
}

/// The first move of the row of level leads that `i` is in.
fn run_start(path: &Toolpath, i: usize, cx: &VerifyContext) -> usize {
    let lead = |k: usize| {
        path.role_of(k) == Some(MoveRole::Lead) && path.moves.get(k).is_some_and(|m| m.kind != MoveKind::Rapid && level(m, cx))
    };
    (0..i).rev().take_while(|&k| lead(k)).last().unwrap_or(i)
}

/// Judge the level lead `i` against `limit` (ae/D). `None`: it eases in.
pub(super) fn judge(path: &Toolpath, i: usize, cx: &VerifyContext, rest: &Rest, cutter: &Cutter, limit: f64) -> Option<BadLead> {
    let m = path.moves.get(i)?;
    let first = run_start(path, i, cx);
    let r = cx.tool.radius;
    let d = r - cx.tightened(cx.gouge_tol) - LINK_FIT;
    if !(d.is_finite() && d > 0.0 && limit.is_finite()) {
        return Some(BadLead::Over(1.0)); // nothing to read it by: fail closed
    }
    let step = d / 8.0;
    let mut spent = 0usize;
    let mut worst = 0.0f64;
    for (k, (a, b)) in m.segments3(ARC_TOL).into_iter().enumerate() {
        let (ux, uy) = (b.x - a.x, b.y - a.y);
        let len = ux.hypot(uy);
        let n = (len / step).ceil();
        spent = spent.saturating_add(if n.is_finite() { n as usize } else { MAX_STATIONS });
        if spent > MAX_STATIONS {
            return Some(BadLead::Over(1.0));
        }
        let n = (n as usize).max(1);
        // The run's own first point must be clear; every other station is
        // read for its side cut.
        for j in usize::from(i != first || k > 0)..=n {
            let t = j as f64 / n as f64;
            let c = Point2::new(a.x + ux * t, a.y + uy * t);
            let reach = sides(c, (ux, uy), d, a.z, first, rest, cutter);
            if j == 0 && reach > 0.0 {
                return Some(BadLead::StartsInStock);
            }
            worst = worst.max(reach / (2.0 * r));
        }
    }
    (worst > limit).then_some(BadLead::Over(worst))
}

/// How far, mm, the disc of radius `d` at `c` reaches into the stock that
/// stood before move `first`, left and right of the heading `u` summed.
fn sides(c: Point2, u: (f64, f64), d: f64, z: f64, first: usize, rest: &Rest, cutter: &Cutter) -> f64 {
    let mut reach = [0.0f64; 2];
    for ray in 0..RAYS {
        // Half a ray off the heading: no ray lies on the path itself.
        let t = std::f64::consts::TAU * (ray as f64 + 0.5) / RAYS as f64;
        let (x, y) = (t.cos(), t.sin());
        let side = usize::from(u.0 * y - u.1 * x < 0.0);
        for ring in (0..=RINGS).rev() {
            let rho = d * ring as f64 / RINGS as f64;
            let into = d - rho;
            if into < reach[side] {
                continue; // this side already reaches further
            }
            let q = Point2::new(c.x + rho * x, c.y + rho * y);
            if !rest.in_stock(q) {
                continue;
            }
            let depth = rest.surface_before(q, first) - (z + cutter.lift_at(rho));
            if depth.partial_cmp(&FEED_LINK_FILM).is_none_or(|o| o.is_gt()) {
                // The outermost ring touches: it reaches in by a hair.
                reach[side] = into.max(f64::MIN_POSITIVE);
            }
        }
    }
    reach[0] + reach[1]
}
