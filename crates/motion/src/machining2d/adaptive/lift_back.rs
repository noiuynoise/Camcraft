//! Round 7 of the microlift plan (`lift`): one more place a return may
//! land before the ladder's retract hop is taken - further back on the
//! piece's own air lead. It is proved by the laws of `lift_link` as
//! every other return is (the traverse's disc over no stock and no
//! wall, the descent reading air, no leg crossing an earlier return): no
//! law is changed, only where the landing is looked for.
//! Provenance: ours, on the measurement of the hops by cause
//! (`lift_why`; `tests/adaptive2d/link_fallbacks.rs`). The lifted,
//! non-cutting return and its approach along the path's own air are
//! those of the trochoidal and adaptive milling literature (Otkur &
//! Lazoglu 2007, Int. J. Mach. Tools Manuf. 47; Pateloup, Duc & Ray
//! 2004, Int. J. Mach. Tools Manuf. 44); no vendor material consulted.

use crate::geo2d::Point2;

use super::front::dist;
use super::lift_link::{LinkLaw, Return, extend, ramps_of};
use super::lift_split::Piece;

/// A landing further back on the lead is tried each this far (mm).
const BACK_STEP: f64 = 1.0;

impl LinkLaw<'_> {
    /// A piece no return reaches although its lead reads air. The spiral
    /// rides its air along the strip the walls keep, a graze under the
    /// bite: the descent law passes there, but a traverse may end only
    /// where its whole disc is clear ([`Self::leg_ok`]), so every ramp
    /// top on the last millimetres of such a lead is refused. The
    /// landing is moved back along the lead, a [`BACK_STEP`] a try, to
    /// the first place a ramp top stands clear: the lead from there on
    /// joins the piece's cut (`extend`: walked at the floor as the
    /// spiral walked it, read like any cut), and the return - straight,
    /// over the retract plane, else routed over `clear` - is proved on
    /// the shorter lead. `None` leaves the ladder's hop.
    pub(super) fn back_up(&self, at: Point2, tail: &[Point2], p: &mut Piece, clear: &[f64]) -> Option<Return> {
        let (mut run, mut next) = (0.0, BACK_STEP);
        for m in (1..p.lead.len().saturating_sub(1)).rev() {
            run += dist(p.lead[m], p.lead[m + 1]);
            if run < next {
                continue;
            }
            next = run + BACK_STEP;
            let mut q = p.clone();
            extend(&mut q, p.lead[m]);
            q.lead.truncate(m + 1);
            if !ramps_of(&q).iter().any(|d| d.len() >= 2 && self.open(d[0])) {
                continue;
            }
            let found = self.find(at, tail, &q, None).or_else(|| self.high(&q)).or_else(|| self.find(at, tail, &q, Some(clear)));
            if let Some(r) = found {
                *p = q;
                return Some(r);
            }
        }
        None
    }
}
