//! Stock tracking between the passes of one 3D Adaptive slab: what a
//! posted pass swept at its level, what a level could still reach, and
//! what a coarse level should have reached and did not (the carry-down).
//!
//! Provenance: our own design (the 3D adaptive roughing design); the swept
//! area is the Minkowski sum of the cutter disc with its centre path
//! (`geo2d::Region::sweep`), as the 2D Adaptive reads its walks. No vendor
//! material consulted.

use crate::cl::{MoveKind, Toolpath};
use crate::geo2d::{Point2, Region};
use crate::machining2d::{GenError, REST_STOCK_FILM};

use super::region::window;

/// Chord tolerance for arcs read back as polylines (mm).
const CHORD_TOL: f64 = 0.002;

/// A cutting move counts for a level when both its ends lie this close to
/// the plane (mm): the micron lattice plus float noise.
pub const ON_PLANE_TOL: f64 = 1e-4;

/// A reachable band smaller than this is not worth a pass (mm²): the same
/// floor the 2D Adaptive uses for its corner notes.
pub const BAND_FLOOR_MM2: f64 = 1.0;

/// A missed piece is carried down when its inscribed width is over this
/// share of the tool diameter; a thinner one is ordinary corner rest.
pub const CARRY_WIDTH_PER_D: f64 = 0.1;

/// The area a posted pass swept at the plane `z`: every feed move whose
/// two ends lie on the plane (arcs as their chords), swept by a disc of
/// radius `r - REST_STOCK_FILM`. Rapids, plunges, helices, ramps and moves
/// at another Z add nothing. The film makes the swept area read slightly
/// small, so the stock that remains reads slightly large.
///
/// Refused: a tool radius not over the film, a non-finite plane.
pub fn cleared(path: &Toolpath, z: f64, r: f64) -> Result<Region, GenError> {
    let rs = r - REST_STOCK_FILM;
    if !(rs.is_finite() && rs > 0.0) {
        return Err(GenError::Invalid(format!("3D adaptive: the tool radius {r} mm is too small to track stock")));
    }
    if !z.is_finite() {
        return Err(GenError::Invalid("3D adaptive: a level plane is not finite".into()));
    }
    let on = |v: f64| (v - z).abs() <= ON_PLANE_TOL;
    let mut runs: Vec<Vec<Point2>> = Vec::new();
    let mut cur: Vec<Point2> = Vec::new();
    for m in &path.moves {
        let cutting = m.kind == MoveKind::Feed && on(m.from.z) && on(m.to.z);
        if !cutting {
            if !cur.is_empty() {
                runs.push(std::mem::take(&mut cur));
            }
            continue;
        }
        let chords = m.chords(CHORD_TOL);
        for (a, b) in chords {
            let joins = cur.last().is_some_and(|l| (l.x - a.x).abs() < 1e-9 && (l.y - a.y).abs() < 1e-9);
            if !joins {
                if !cur.is_empty() {
                    runs.push(std::mem::take(&mut cur));
                }
                cur.push(a);
            }
            cur.push(b);
        }
    }
    if !cur.is_empty() {
        runs.push(cur);
    }
    Ok(Region::sweep(&runs, rs)?)
}

/// The stock a level could remove if its planner were ideal: the part of
/// `area ∩ stock` a disc of radius `r` reaches with its centre legal, the
/// centre kept `r + leave` off the planner's keep (`stock` minus `area`).
/// The window is the stock's box grown by two diameters, so the cutter
/// may stand outside the stock where the stock is open.
pub fn reachable(area: &Region, stock: &Region, r: f64, leave: f64) -> Result<Region, GenError> {
    let remove = area.intersect(stock)?;
    if remove.is_empty() {
        return Ok(remove);
    }
    let Some(win) = window(stock, 4.0 * r + leave)? else { return Ok(Region::empty()) };
    let keep = stock.difference(area)?;
    let legal = if keep.is_empty() { win } else { win.difference(&keep.offset(r + leave)?)? };
    if legal.is_empty() {
        return Ok(Region::empty());
    }
    Ok(remove.intersect(&legal.offset(r)?)?)
}

/// Is the reachable remainder of a fine level worth a pass? `stock` is
/// what the passes below left (the outline minus their sweeps, with the
/// part). The band is opened by twice the film first, so the film a lower
/// pass's sweep was read short by never counts. False when what is left is
/// under [`BAND_FLOOR_MM2`]: a vertical wall gives only that film and
/// corner rest, which no cutter reaches.
pub fn band_worth_cutting(area: &Region, stock: &Region, r: f64, leave: f64) -> Result<bool, GenError> {
    let band = reachable(area, stock, r, leave)?;
    if band.area() < BAND_FLOOR_MM2 {
        return Ok(false);
    }
    let h = 2.0 * REST_STOCK_FILM;
    Ok(band.offset(-h)?.offset(h)?.area() >= BAND_FLOOR_MM2)
}

/// What a coarse level should have reached and did not: its reachable
/// stock minus `swept`, opened by half the width threshold
/// ([`CARRY_WIDTH_PER_D`] of the tool diameter) so thin corner rest falls
/// away, then grown back over the missed area it came from (read large).
/// The result goes into the keep-out of every lower level.
pub fn carried(area: &Region, stock: &Region, swept: &Region, r: f64, leave: f64) -> Result<Region, GenError> {
    let reach = reachable(area, stock, r, leave)?;
    if reach.is_empty() {
        return Ok(reach);
    }
    let missed = if swept.is_empty() { reach } else { reach.difference(swept)? };
    if missed.is_empty() {
        return Ok(missed);
    }
    let h = CARRY_WIDTH_PER_D * 2.0 * r * 0.5;
    let core = missed.offset(-h)?;
    if core.is_empty() {
        return Ok(core);
    }
    // The fat pieces' cores, grown past their width so each covers the
    // whole piece it came from, clipped back to what was missed.
    Ok(missed.intersect(&core.offset(2.0 * h + REST_STOCK_FILM)?)?)
}
