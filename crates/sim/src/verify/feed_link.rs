//! Law (V1), feed link through standing stock: a link move that the
//! emitter STATED as a floor link, an away link or a lead (its
//! [`MoveRole`]) and that is not a rapid is judged like law (d) judges a
//! rapid - the swept tool disc against the stock the cuts before it left -
//! and a link that cuts through standing stock blocks the post.
//! Provenance: our own design, 2D Adaptive plan 3.7 V1; the swept
//! footprint of law (d).
//!
//! A role is never inferred: an untagged move and a `Cut` move are never
//! judged here (a cut is meant to meet stock). Each footprint sample of
//! the disc ([`super::rapids::footprint`]) at each station along the move
//! reads the depth `surface_before(q, i) - (z at the station + lift_at)`;
//! the move is named once, at its worst sample, when that depth is past
//! [`FEED_LINK_FILM`]. `Mode::Revolve`, `Mode::Rotary` and `Mode::Radial`
//! stand the law down with law (d)'s words: the XY column is not their
//! geometry. An arc move is read by its chord.

use super::probe::Cutter;
use super::rapids::footprint;
use super::rest::Rest;
use super::types::{Mode, VerifyContext, Warning};

use crate::cl::{MoveKind, MoveRole, Toolpath};
use crate::geo2d::Point2;

/// The film of stock, mm, that a link may skim without conviction. The
/// same value as `REST_STOCK_FILM` of the motion crate (the sim crate
/// cannot see it): the thickness the 2D Adaptive planner itself leaves.
pub(super) const FEED_LINK_FILM: f64 = 0.02;

/// The march step floor and the station cap, as law (d)'s.
const MIN_STEP: f64 = 0.01;
const MAX_STATIONS: usize = 1 << 18;

/// (V1) Feed links through standing stock, one finding per move.
pub(super) fn feed_link(path: &Toolpath, cx: &VerifyContext, rest: &Rest, cutter: &Cutter, warns: &mut Vec<Warning>) {
    if matches!(cx.mode, Mode::Revolve | Mode::Rotary | Mode::Radial) {
        return;
    }
    // #904: the footprint gives a coarse model's excess back.
    let d = cx.tool.radius - cx.tightened(cx.gouge_tol);
    let step = if d.is_finite() && d > 0.0 { (d / 8.0).max(MIN_STEP) } else { MIN_STEP };
    for (i, m) in path.moves.iter().enumerate() {
        if m.kind == MoveKind::Rapid
            || !matches!(path.role_of(i), Some(MoveRole::FloorLink | MoveRole::AwayLink | MoveRole::Lead))
        {
            continue;
        }
        let (a, b) = (Point2::new(m.from.x, m.from.y), Point2::new(m.to.x, m.to.y));
        let len = ((b.x - a.x).powi(2) + (b.y - a.y).powi(2)).sqrt();
        let n = (len / step).ceil();
        if !len.is_finite() || n > MAX_STATIONS as f64 {
            warns.push(Warning::FeedLinkInStock { at: i, mm: f64::INFINITY }); // fail closed
            continue;
        }
        let n = (n as usize).max(1);
        let mut worst: Option<f64> = None;
        for k in 0..=n {
            let t = k as f64 / n as f64;
            let c = Point2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
            let z = m.from.z + (m.to.z - m.from.z) * t;
            for (q, rho) in footprint(c, d) {
                if !rest.in_stock(q) {
                    continue;
                }
                let depth = rest.surface_before(q, i) - (z + cutter.lift_at(rho));
                if depth.partial_cmp(&FEED_LINK_FILM).is_none_or(|o| o.is_gt()) && worst.is_none_or(|w| depth > w || depth.is_nan()) {
                    worst = Some(depth);
                }
            }
        }
        if let Some(mm) = worst {
            warns.push(Warning::FeedLinkInStock { at: i, mm });
        }
    }
}
