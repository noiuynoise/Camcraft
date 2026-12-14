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
//! geometry. An arc move is marched along its own chords.

use super::lead_entry::{self, BadLead};
use super::probe::Cutter;
use super::rapids::footprint;
use super::rest::Rest;
use super::types::{Mode, VerifyContext, Warning};

use crate::cl::{Move, MoveKind, MoveRole, Toolpath};
use crate::geo2d::Point2;

/// The film of stock, mm, that a link may skim without conviction. The
/// same value as `REST_STOCK_FILM` of the motion crate (the sim crate
/// cannot see it): the thickness the 2D Adaptive planner itself leaves.
pub(super) const FEED_LINK_FILM: f64 = 0.02;

/// How far, mm, the posted cuts and links may stand off the planned ones,
/// past the gouge tolerance this law reads an arc's chords within: the
/// adaptive arc fit (2.5 um) and the sagitta a link's own arc is marched at
/// ([`ARC_TOL`], 5 um).
pub(super) const LINK_FIT: f64 = 0.0025 + ARC_TOL;

/// The film of stock, mm, a feed link may skim SIDEWAYS: the gouge tolerance
/// (10 um) and [`LINK_FIT`]. A sum of reading errors, not a load: a thicker
/// film is a cut. The planner proves its links clear by the same figure
/// (`adaptive::lift_swept`), so both hold one definition of a clear link.
pub const LINK_SIDE_FILM: f64 = 0.01 + LINK_FIT;

/// The march step floor and the station cap, as law (d)'s.
const MIN_STEP: f64 = 0.01;
const MAX_STATIONS: usize = 1 << 18;
/// Arc chord sagitta, mm: well under [`FEED_LINK_FILM`].
pub(super) const ARC_TOL: f64 = 0.005;

/// (V1) Feed links through standing stock, one finding per move.
pub(super) fn feed_link(path: &Toolpath, cx: &VerifyContext, rest: &Rest, cutter: &Cutter, warns: &mut Vec<Warning>) {
    if matches!(cx.mode, Mode::Revolve | Mode::Rotary | Mode::Radial) {
        return;
    }
    for (i, m) in path.moves.iter().enumerate() {
        if m.kind == MoveKind::Rapid
            || !matches!(path.role_of(i), Some(MoveRole::FloorLink | MoveRole::AwayLink | MoveRole::Lead))
        {
            continue;
        }
        // A level lead may cut within the load asked (`lead_entry`); one
        // that changes Z, or with no load stated, may meet no stock.
        if let (Some(MoveRole::Lead), Some(limit), true) = (path.role_of(i), cx.lead_load, lead_entry::level(m, cx)) {
            match lead_entry::judge(path, i, cx, rest, cutter, limit) {
                Some(BadLead::Over(load)) => warns.push(Warning::LeadOverLoad { at: i, load, limit }),
                Some(BadLead::StartsInStock) => {
                    let mm = worst_in_stock(m, i, cx, rest, cutter, LINK_FIT).unwrap_or(0.0);
                    warns.push(Warning::FeedLinkInStock { at: i, mm });
                }
                None => {}
            }
            continue;
        }
        if let Some(mm) = worst_in_stock(m, i, cx, rest, cutter, LINK_FIT) {
            warns.push(Warning::FeedLinkInStock { at: i, mm });
        }
    }
}

/// The march of V1 and V3 along move `i`: the worst depth, mm (finite),
/// at which the disc footprint stands in stock the cuts before it left
/// past [`FEED_LINK_FILM`], or `None`. A NaN or an unmarchable move
/// convicts. An arc is marched along its own chords (`Move::segments3`):
/// a link arc can bulge into stock its chord misses. `side`: what the
/// footprint is drawn in past the gouge tolerance.
pub(super) fn worst_in_stock(m: &Move, i: usize, cx: &VerifyContext, rest: &Rest, cutter: &Cutter, side: f64) -> Option<f64> {
    // #904: the footprint gives a coarse model's excess back.
    let d = cx.tool.radius - cx.tightened(cx.gouge_tol) - side;
    let step = if d.is_finite() && d > 0.0 { (d / 8.0).max(MIN_STEP) } else { MIN_STEP };
    let mut stations = 0usize;
    let mut worst: Option<f64> = None;
    let mut refused = false;
    'march: for (pa, pb) in m.segments3(ARC_TOL) {
        let len = ((pb.x - pa.x).powi(2) + (pb.y - pa.y).powi(2)).sqrt();
        let n = (len / step).ceil();
        stations = stations.saturating_add(if n.is_finite() { n as usize } else { MAX_STATIONS });
        if !len.is_finite() || !n.is_finite() || stations > MAX_STATIONS {
            refused = true; // too long to march: fail closed
            break 'march;
        }
        let n = (n as usize).max(1);
        for k in 0..=n {
            let t = k as f64 / n as f64;
            let c = Point2::new(pa.x + (pb.x - pa.x) * t, pa.y + (pb.y - pa.y) * t);
            let z = pa.z + (pb.z - pa.z) * t;
            for (q, rho) in footprint(c, d) {
                if !rest.in_stock(q) {
                    continue;
                }
                let depth = rest.surface_before(q, i) - (z + cutter.lift_at(rho));
                // A NaN depth convicts (fail closed).
                if depth.partial_cmp(&FEED_LINK_FILM).is_none_or(|o| o.is_gt()) && worst.is_none_or(|w| depth.is_nan() || depth > w) {
                    worst = Some(depth);
                }
            }
        }
    }
    // `Warning` is persisted: `mm` must be finite for JSON. A refused
    // or NaN case reports the stock top over the move's lowest Z.
    let fallback = (cx.stock_top_z - m.from.z.min(m.to.z)).max(0.0);
    let fallback = if fallback.is_finite() { fallback } else { 0.0 };
    if refused {
        worst = Some(f64::NAN);
    }
    worst.map(|mm| if mm.is_finite() { mm } else { fallback })
}
