//! One trochoidal slot level (issue #220): the bore, then each loop's
//! wall lead and front arc, with the microlift or retract return between
//! loops. Moved out of `trochoid_slot` (#2004, the 400-line law). Ours,
//! no vendor material.

use crate::cl::{MoveKind, MoveRole, PathBuilder, lattice};
use crate::geo2d::Point2;
use crate::geometry::Point3;

use super::face::GenError;
use super::move_role::{descent_feed, rapid, tagged};
use super::trochoid_bore::bore;
use super::trochoid_loops::{El, Layout};
use super::trochoid_slot::{TrochoidParams, TrochoidReturn};

/// One level at `z`: the bore from `from` (`trochoid_bore`), then each
/// loop's wall lead and cut, the returns between them. `levels` says
/// whether a retract return may hop (the planner's single level lifts
/// in place instead, which reads the same stock).
pub(super) fn emit_level(b: &mut PathBuilder, lay: &Layout, p: &TrochoidParams, z: f64, from: f64, levels: bool, open: bool) -> Result<(), GenError> {
    let p3 = |q: Point2, zz: f64| Point3::new(lattice(q.x), lattice(q.y), lattice(zz));
    bore(b, lay, p, z, from, open)?;
    let n = lay.pieces.len();
    for (i, pc) in lay.pieces.iter().enumerate() {
        // The way along the wall is a cut: it takes the cusp two loops leave
        // there, and the engagement gauge (`quality::measure`) reads it with
        // the arcs. So it is no `Lead`, which claims air or cleared floor.
        tagged(b, MoveRole::Cut, |b| {
            b.push(MoveKind::Feed, p3(pc.start, z), Some(p.feed))
        });
        for el in &pc.cut {
            let El::Arc { center, to, ccw } = *el;
            tagged(b, MoveRole::Cut, |b| {
                b.push_arc(MoveKind::Feed, p3(to, z), Some(p.feed), center, ccw)
            });
        }
        if i + 1 == n {
            break;
        }
        let e = pc.end();
        match p.ret {
            TrochoidReturn::Microlift { height } => {
                let zl = z + height;
                // The rise off the cut's end is a non-cutting move over cleared floor.
                tagged(b, MoveRole::FloorLink, |b| b.push(MoveKind::Feed, p3(e, zl), Some(p.return_feed)));
                for el in pc.retrace() {
                    let El::Arc { center, to, ccw } = el;
                    tagged(b, MoveRole::FloorLink, |b| {
                        b.push_arc(MoveKind::Feed, p3(to, zl), Some(p.return_feed), center, ccw)
                    });
                }
                descent_feed(b, p3(pc.start, z), p.plunge_feed);
            }
            TrochoidReturn::Retract => {
                let hop = if levels { p.retract_z.unwrap_or(p.clearance_z) } else { z + 0.5 };
                let near = (z + crate::approach::DEFAULT_PLUNGE_HEIGHT).min(hop);
                rapid(b, p3(e, hop));
                rapid(b, p3(pc.start, hop));
                rapid(b, p3(pc.start, near));
                descent_feed(b, p3(pc.start, z), p.plunge_feed);
            }
        }
    }
    Ok(())
}
