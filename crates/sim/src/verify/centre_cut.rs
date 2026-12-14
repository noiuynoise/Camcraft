//! Law (d5), centre-cut plunge (V2): an axial feed descent whose disc
//! meets standing stock, by a tool that states it does not cut at its
//! centre, convicts with [`Warning::CenterCutPlunge`] - everywhere, not
//! only in the thin-stock zone of law (d4). Provenance: our own design,
//! 2D Adaptive plan 3.7 V2; the descent test of laws d3/d4.
//!
//! Each sample of the disc ([`super::rapids::footprint`]) that stands on
//! stock ([`Rest::in_stock`]) is judged at the tool's own height there:
//! more than [`GRAZE`] of stock between the move's start (or the rest
//! surface, the lesser) and the lifted tip convicts. A NaN depth convicts
//! (fail closed). One finding per move; a move that law (d4) already
//! named is not named twice. [`VerifyContext::center_cutting`] `None`
//! (the tool is not stated) and `Some(true)` keep the law silent.
//! `Mode::Revolve`, `Mode::Radial` and `Mode::Rotary` stand it down, as
//! law (d3) does.
//!
//! In `Mode::Area` a descent need not be exactly axial to be a plunge: a run
//! of feeds that each drop more than they travel ([`steep`], 45 degrees) is
//! judged as one, from where it starts, so short sloped lines cannot each
//! stay under the graze. A ramp or a helix goes down far flatter. Only the
//! geometry is read, never the role. The other modes keep the axial reading:
//! a finishing pass may run down a steep wall.

use super::feed_link::ARC_TOL;
use super::laws::xy;
use super::probe::Cutter;
use super::rapids::footprint;
use super::rest::Rest;
use super::thin_stock::GRAZE;
use super::types::{Mode, VerifyContext, Warning};

use crate::cl::{Move, MoveKind, Toolpath};

/// (d5) See the module doc.
pub(super) fn centre_cut(path: &Toolpath, cx: &VerifyContext, rest: &Rest, cutter: &Cutter, warns: &mut Vec<Warning>) {
    if cx.center_cutting != Some(false) || matches!(cx.mode, Mode::Revolve | Mode::Radial | Mode::Rotary) {
        return;
    }
    let d = cx.tool.radius - cx.tightened(cx.gouge_tol);
    let mut found = Vec::new();
    for (i, m) in path.moves.iter().enumerate() {
        if m.kind == MoveKind::Rapid || m.arc.is_some() {
            continue; // law (d) owns the rapids; an arc is no axial plunge
        }
        let (a, b) = (xy(&m.from), xy(&m.to));
        if (b.x - a.x).hypot(b.y - a.y) > cx.z_tol || m.to.z >= m.from.z - cx.z_tol {
            continue; // lateral, ramped, a lift or a flat pass
        }
        if warns.iter().any(|w| matches!(w, Warning::CenterCutPlunge { at } if *at == i)) {
            continue; // law (d4) already named this move
        }
        let hit = footprint(b, d).any(|(q, rho)| {
            if !rest.in_stock(q) {
                return false;
            }
            let depth = m.from.z.min(rest.surface_before(q, i)) - (m.to.z + cutter.lift_at(rho));
            depth.partial_cmp(&GRAZE).is_none_or(|o| o.is_gt())
        });
        if hit {
            found.push(Warning::CenterCutPlunge { at: i });
        }
    }
    if cx.mode == Mode::Area {
        steep_runs(path, cx, rest, cutter, d, &mut found);
    }
    found.retain(|w| !warns.contains(w));
    warns.extend(found);
}

/// Does feed `m` go down by more than it travels sideways (an arc by its
/// length)?
fn steep(m: &Move, cx: &VerifyContext) -> bool {
    let drop = m.from.z - m.to.z;
    let run: f64 = m.segments3(ARC_TOL).iter().map(|(a, b)| (b.x - a.x).hypot(b.y - a.y)).sum();
    m.kind != MoveKind::Rapid && drop > cx.z_tol && !(run >= drop)
}

/// The runs of [`steep`] feeds that are not all axial (the axial ones are
/// judged above), each named once, at the first move that digs in.
fn steep_runs(path: &Toolpath, cx: &VerifyContext, rest: &Rest, cutter: &Cutter, d: f64, found: &mut Vec<Warning>) {
    let axial = |m: &Move| m.arc.is_none() && (m.to.x - m.from.x).hypot(m.to.y - m.from.y) <= cx.z_tol;
    let mut i = 0;
    while i < path.moves.len() {
        let n = path.moves[i..].iter().take_while(|m| steep(m, cx)).count();
        let run = &path.moves[i..i + n];
        if let Some(first) = run.first().filter(|_| !run.iter().all(axial)) {
            let digs = |m: &Move| {
                footprint(xy(&m.to), d).any(|(q, rho)| {
                    rest.in_stock(q) && {
                        let depth = first.from.z.min(rest.surface_before(q, i)) - (m.to.z + cutter.lift_at(rho));
                        depth.partial_cmp(&GRAZE).is_none_or(|o| o.is_gt())
                    }
                })
            };
            if let Some(k) = run.iter().position(digs) {
                let named = |w: &Warning| matches!(w, Warning::CenterCutPlunge { at } if (i..i + n).contains(at));
                if !found.iter().any(named) {
                    found.push(Warning::CenterCutPlunge { at: i + k });
                }
            }
        }
        i += n.max(1);
    }
}
