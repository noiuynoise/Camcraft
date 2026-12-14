//! The Offset rings under a minimum cutting radius (2D Adaptive plan A8):
//! the inward offsets of the cutter centres, each opened by the radius, so
//! that no ring turns tighter; each its own pass, for a chord from ring to
//! ring is a corner. Where a ring would vanish under the opening, the
//! widest that stands takes the rest of its core.
//! Provenance: contour-parallel pocketing (Held 1991) over the opening of
//! Serra 1982; our own design.

use crate::geo2d::{Loop, Point2, Region};

use super::face::GenError;
use super::min_turn::{center_corner_notes, fine, opened};
use super::pocket::PocketParams;

/// The core ring's depth is found within this (mm).
const CORE_TOL: f64 = 0.01;
/// Rings at most (never hang).
const MAX_RINGS: usize = 4096;
/// See [`rings`]: half the width (mm) of a film that is no stock left.
const FILM: f64 = 0.02;
/// Stock the rings may leave in the cutter's reach (mm2): the film along
/// an arc's chords.
const LEFT_TOL: f64 = 0.1;

/// The walks of the rings, and the notes of the corners they leave.
pub(super) type Rings = (Vec<Vec<Point2>>, Vec<String>);

/// The rings of `center` that stand in for the Offset rings of `p` where a
/// minimum cutting radius is asked, with the notes of the corners they
/// leave; `None` where none is.
pub(super) fn instead(center: &Region, p: &PocketParams, outer_first: bool) -> Result<Option<Rings>, GenError> {
    let Some(rho) = p.links.tune.min_radius else { return Ok(None) };
    let step = crate::load::load_step(p.tool_diameter, p.optimal_load);
    let passes = rings(center, (step, p.climb), rho, 0.5 * p.tool_diameter, outer_first)?;
    let notes = center_corner_notes(center, &opened(center, rho)?, p, rho)?;
    Ok(Some((passes, notes)))
}

/// The rings of `center` `step` apart, none tighter than `rho`, for a tool
/// of radius `r`: the core first, the wall last (`outer_first`: the mirror).
/// Refused by name where they leave stock the tool reaches from `center`.
pub(super) fn rings(center: &Region, (step, climb): (f64, bool), rho: f64, r: f64, outer_first: bool) -> Result<Vec<Vec<Point2>>, GenError> {
    if !(step.is_finite() && step > 0.0) {
        return Err(GenError::Invalid("the rings need a finite step above 0".into()));
    }
    let mut families: Vec<Region> = Vec::new();
    for piece in super::pocket_hsm::components(&opened(center, rho)?)? {
        let at = |d: f64| -> Result<Region, GenError> { Ok(opened(&piece.offset_round(-d, fine(rho))?, rho)?) };
        let mut k = 0usize;
        loop {
            let ring = at(k as f64 * step)?;
            if ring.is_empty() || k >= MAX_RINGS {
                break;
            }
            families.push(ring);
            k += 1;
        }
        if k >= MAX_RINGS {
            return Err(GenError::Invalid("the rings did not converge; check the stepover".into()));
        }
        // The core: the deepest ring that still stands.
        let (mut lo, mut hi) = (k.saturating_sub(1) as f64 * step, k as f64 * step);
        while hi - lo > CORE_TOL {
            let mid = 0.5 * (lo + hi);
            if at(mid)?.is_empty() { hi = mid } else { lo = mid }
        }
        if lo > k.saturating_sub(1) as f64 * step + CORE_TOL {
            families.push(at(lo)?);
        }
    }
    let mut passes: Vec<Vec<Point2>> = Vec::new();
    for ring in &families {
        for l in ring.loops() {
            passes.push(closed(l, climb));
        }
    }
    if !outer_first {
        passes.reverse();
    }
    // What the tool reaches from the centres and no ring sweeps; a film
    // thinner than twice [`FILM`] is the arcs' chords.
    let reach = opened(center, rho)?.offset(r)?;
    let left = reach.difference(&Region::sweep(&passes, r)?)?.offset(-FILM)?.area().abs();
    if left > LEFT_TOL {
        return Err(GenError::Invalid(format!(
            "rings {step:.3} mm apart of a {rho:.3} mm minimum cutting radius leave {left:.2} mm2 standing between them - ask a smaller radius or a lower load"
        )));
    }
    Ok(passes)
}

/// The loop as one closed walk, started mid its longest edge: there it
/// closes on a straight.
fn closed(l: &Loop, climb: bool) -> Vec<Point2> {
    let mut pts = l.points().to_vec();
    if !climb {
        pts.reverse();
    }
    let n = pts.len();
    let len = |k: usize| (pts[(k + 1) % n].x - pts[k].x).hypot(pts[(k + 1) % n].y - pts[k].y);
    let k = (0..n).max_by(|&a, &b| len(a).total_cmp(&len(b)).then(b.cmp(&a))).unwrap_or(0);
    let mid = Point2::new(0.5 * (pts[k].x + pts[(k + 1) % n].x), 0.5 * (pts[k].y + pts[(k + 1) % n].y));
    let mut out = vec![mid];
    out.extend((1..=n).map(|i| pts[(k + i) % n]));
    out.push(mid);
    out
}
