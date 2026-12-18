//! Law (V3), a descent stated "in air" that meets stock: a move whose
//! emitter STATED [`MoveRole::Descent`] `{ in_air: true }` (its seat is
//! free air) is judged like law (d) judges a rapid - the swept tool disc
//! against the stock the cuts before it left - and a descent that meets
//! standing stock blocks the post. Provenance: our own design, 2D
//! Adaptive plan 3.7 V3; the swept footprint of law (d).
//!
//! Any shape (plunge, helix, ramp) is marched by the same march as V1
//! ([`super::feed_link::worst_in_stock`], film included); one finding per
//! move, at its worst sample. A role is never inferred: an untagged move
//! and a descent tagged `in_air: false` are never judged here.
//! `Mode::Revolve`, `Mode::Rotary` and `Mode::Radial` stand the law down.

use super::feed_link::worst_in_stock;
use super::probe::Cutter;
use super::rest::Rest;
use super::types::{Mode, VerifyContext, Warning};

use crate::cl::{MoveKind, MoveRole, Toolpath};

/// (V3) See the module doc.
pub(super) fn air_descent(path: &Toolpath, cx: &VerifyContext, rest: &Rest, cutter: &Cutter, warns: &mut Vec<Warning>) {
    if matches!(cx.mode, Mode::Revolve | Mode::Rotary | Mode::Radial) {
        return;
    }
    for (i, m) in path.moves.iter().enumerate() {
        if m.kind == MoveKind::Rapid || path.role_of(i) != Some(MoveRole::Descent { in_air: true }) {
            continue;
        }
        if let Some(mm) = worst_in_stock(m, i, cx, rest, cutter, 0.0) {
            warns.push(Warning::AirDescentHitsStock { at: i, mm });
        }
    }
}
