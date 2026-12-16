//! The two flat regions of one 3D Adaptive level: the part keep-out (the
//! part as a vertical cutter at that height sees it, overhangs included)
//! and the area the level may machine.
//!
//! Provenance: our own design (the 3D adaptive roughing design); the
//! islands law is `geometry::slice::material_overhead`, the same law 3D
//! Pocket cuts by. No vendor material consulted.

use crate::geo2d::{Loop, Point2, Region};
use crate::geometry::slice;
use crate::geometry::Triangle;
use crate::machining2d::GenError;

use super::super::rest::from_slice;

/// Every body's material standing above `z - axial`, projected to XY and
/// united: section above the plane plus the shadow of every down-facing
/// face over it ([`slice::material_overhead`]). Reading the bodies
/// `axial` lower than the cut plane holds the axial stock to leave on a
/// floor that sits on the plane.
///
/// Nesting law: the keep-out at a lower Z contains the keep-out at any
/// higher Z (the shadow term makes it so under overhangs).
///
/// Refused: a non-finite plane, a negative or non-finite allowance, and
/// a slice the mesh cannot give (named as a model fault, never read as
/// "no part here").
pub fn keep_out(bodies: &[&[Triangle]], z: f64, axial: f64) -> Result<Region, GenError> {
    if !z.is_finite() {
        return Err(GenError::Invalid("3D adaptive: a level plane is not finite".into()));
    }
    if !(axial.is_finite() && axial >= 0.0) {
        return Err(GenError::Invalid(format!("3D adaptive: the axial stock to leave is {axial} mm; it must be 0 or more")));
    }
    let at = z - axial;
    let mut out = Region::empty();
    for body in bodies.iter().filter(|b| !b.is_empty()) {
        let k = slice::material_overhead(body, at).map_err(from_slice)?;
        if k.is_empty() {
            continue;
        }
        out = if out.is_empty() { k } else { out.union(&k)? };
    }
    // A sliced mesh can leave loops of nanometre area (two tessellations
    // a grid unit apart) and needles pinched into a loop at its own
    // vertices; the planner's zone map reads them as loops that cross
    // themselves. They bound nothing a cutter can tell (field report: a
    // STEP part's first coarse level refused for a 1e-9 mm² needle).
    // Growing by a tenth of a micron resolves both into simple loops; the
    // keep-out only grows, which is the safe side.
    let out = out.without_slivers(SPECK_MM2);
    if out.is_empty() {
        return Ok(out);
    }
    Ok(out.offset(SPECK_GROW_MM)?.without_slivers(SPECK_MM2))
}

/// A loop of a keep-out or an area below this (mm²) is mesh noise.
pub const SPECK_MM2: f64 = 1e-6;

/// How far a keep-out is grown to resolve pinched needles (mm).
pub const SPECK_GROW_MM: f64 = 1e-4;

/// The area a level may machine: the boundary minus the keep-out.
pub fn area_at(boundary: &Region, keep: &Region) -> Result<Region, GenError> {
    if keep.is_empty() {
        return Ok(boundary.clone());
    }
    // Only material (counterclockwise) specks are dropped: the area only
    // shrinks.
    Ok(boundary.difference(keep)?.without_outer_slivers(SPECK_MM2)?)
}

/// The stock handed to the planner for a level: `stock` united with the
/// keep-out, so the part always reads as stock outside the area (a wall),
/// never as air, even where it stands past the stock outline.
pub fn stock_with_part(stock: &Region, keep: &Region) -> Result<Region, GenError> {
    if keep.is_empty() {
        return Ok(stock.clone());
    }
    Ok(stock.union(keep)?)
}

/// The axis-aligned box around `r` grown by `margin`, or `None` for an
/// empty region.
pub(super) fn window(r: &Region, margin: f64) -> Result<Option<Region>, GenError> {
    let Some((lo, hi)) = r.bounds() else { return Ok(None) };
    let (x0, y0, x1, y1) = (lo.x - margin, lo.y - margin, hi.x + margin, hi.y + margin);
    let pts = vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)];
    Ok(Some(Region::new(vec![Loop::new(pts)?])?))
}

/// The connected pieces of `r`: each outer loop with the holes that lie in
/// it. A hole goes to the smallest outer loop that holds all of it (by a
/// boolean, so a hole vertex on its shell is no trouble), and is taken out
/// by a boolean.
pub fn components(r: &Region) -> Result<Vec<Region>, GenError> {
    let (outers, holes): (Vec<&Loop>, Vec<&Loop>) = r.loops().iter().partition(|l| l.area() > 0.0);
    let shells = outers.iter().map(|o| Region::new(vec![(*o).clone()])).collect::<Result<Vec<_>, _>>()?;
    let mut cut = vec![Region::empty(); shells.len()];
    for h in holes {
        let fill = Region::from_slices(vec![Loop::new(h.points().iter().rev().copied().collect())?])?;
        let mut best: Option<(usize, f64)> = None;
        for (i, s) in shells.iter().enumerate() {
            let a = s.area();
            if best.is_some_and(|b| b.1 <= a) {
                continue;
            }
            if fill.difference(s)?.area().abs() < 1e-6 * fill.area().abs().max(1.0) {
                best = Some((i, a));
            }
        }
        if let Some(c) = best.and_then(|(i, _)| cut.get_mut(i)) {
            *c = c.union(&fill)?;
        }
    }
    let mut out = Vec::with_capacity(shells.len());
    for (s, c) in shells.into_iter().zip(cut) {
        out.push(if c.is_empty() { s } else { s.difference(&c)? });
    }
    Ok(out)
}
