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

use super::laws::xy;
use super::probe::Cutter;
use super::rapids::footprint;
use super::rest::Rest;
use super::thin_stock::GRAZE;
use super::types::{Mode, VerifyContext, Warning};

use crate::cl::{MoveKind, Toolpath};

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
    warns.extend(found);
}
