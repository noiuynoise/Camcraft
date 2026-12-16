//! Passes of 3D Adaptive joined into one path: rise straight up from a
//! pass's end to the link plane, cross in XY there, go straight down to the
//! next pass's start. The link plane is the highest of the asked plane and
//! the two ends, so a link never dips under a pass's own approach height.
//! Index records (roles, compensated spans, cycles) shift with their pass.
//!
//! Provenance: the RS-274 / ISO 6983 rapid (G0) and common CAM practice to
//! move between cuts at a safe plane; the same law as
//! `cl::transform_copies` (private there), restated for this module.

use crate::cl::{lattice, Move, MoveKind, Toolpath};
use crate::geometry::Point3;

/// `next` after `joined`, linked by rapids at `link_z` (or higher).
pub fn append(mut joined: Toolpath, next: Toolpath, link_z: f64) -> Toolpath {
    if joined.moves.is_empty() {
        return next;
    }
    if let (Some(end), Some(start)) = (joined.end(), next.start()) {
        let z = lattice(link_z).max(end.z).max(start.z);
        let mut at = end;
        for to in [Point3::new(end.x, end.y, z), Point3::new(start.x, start.y, z), start] {
            if to != at {
                joined.moves.push(Move::new(MoveKind::Rapid, at, to, None));
                at = to;
            }
        }
    }
    let base = joined.moves.len();
    joined.cycles.extend(next.cycles.into_iter().map(|mut c| {
        c.first_move = c.first_move.saturating_add(base);
        c
    }));
    joined.comps.extend(next.comps.into_iter().map(|mut c| {
        c.first = c.first.saturating_add(base);
        c.last = c.last.saturating_add(base);
        c
    }));
    joined.roles.extend(next.roles.into_iter().map(|mut r| {
        r.first = r.first.saturating_add(base);
        r.last = r.last.saturating_add(base);
        r
    }));
    joined.breaks.extend(next.breaks);
    for note in next.notes {
        if !joined.notes.contains(&note) {
            joined.notes.push(note);
        }
    }
    joined.moves.extend(next.moves);
    joined
}
