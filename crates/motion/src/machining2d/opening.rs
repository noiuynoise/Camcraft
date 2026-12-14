//! An area of cutter centres opened by a disc of the minimum cutting
//! radius (2D Adaptive plan A8, decision DG), with the guarantee that a
//! lead arc stands on: at every point of its boundary a disc of that radius
//! lies inside the area and touches the point, so an arc of a smaller
//! radius, tangent to the boundary there, stays inside too.
//!
//! The area and its core are polygons whose round parts are chords, within
//! [`fine`] of the circle. An erosion's chords cut inside the arc's centre
//! side, a dilation's inside the disc: three offsets and the cut back to the
//! unopened area lose [`OPENING_TOL`] at most. Read the tangent with
//! [`Opening::touch`], not off a chord: a chord's heading is up to
//! sqrt(2 fine / rho) off, which an arc near the radius pays with a much
//! wider miss.
//!
//! What has no such disc is no part of the area: a corner's tip, and a neck
//! of centres narrower than twice the radius.
//! Provenance: the opening is the union of the discs inside a set (Serra
//! 1982, "Image Analysis and Mathematical Morphology"); ours from there.

use crate::geo2d::{GeoError, Point2, Region};

use super::adaptive::nearest_on_boundary;
use super::min_turn::{fine, opened};

/// A touching disc, and every arc inside it, keeps within this (mm) of the
/// area: three offsets and one cut, each within [`fine`].
#[cfg_attr(not(test), allow(dead_code, reason = "read by adaptive-2d/arc-leads (the arc leads fit a disc to the opened centres); pinned by opening_tests until then"))]
pub(crate) const OPENING_TOL: f64 = 1e-3;

/// The area opened; see the module.
#[derive(Clone, Debug)]
#[cfg_attr(not(test), allow(dead_code, reason = "read by adaptive-2d/arc-leads (the arc leads fit a disc to the opened centres); pinned by opening_tests until then"))]
pub(crate) struct Opening {
    /// The opened centres.
    pub area: Region,
    /// The centres of the discs of `radius` inside it.
    pub core: Region,
    pub radius: f64,
}

/// The disc that touches the boundary at a point.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(not(test), allow(dead_code, reason = "read by adaptive-2d/arc-leads (the arc leads fit a disc to the opened centres); pinned by opening_tests until then"))]
pub(crate) struct Touch {
    pub centre: Point2,
    /// The unit normal of the boundary there, into the area: a lead of
    /// radius `r` is centred `r` along it, and starts or ends square to it.
    pub normal: Point2,
}

impl Opening {
    /// `reg` opened by `radius`, kept inside `within` (the same area, as
    /// another offset may have drawn it).
    pub(crate) fn new(reg: &Region, radius: f64, within: &Region) -> Result<Opening, GeoError> {
        Ok(Opening { area: opened(reg, radius)?.intersect(within)?, core: reg.offset_round(-radius, fine(radius))?, radius })
    }

    /// The disc of [`Self::radius`] inside the area that touches its
    /// boundary at `p`; `None` where `p` is no boundary point.
    #[cfg_attr(not(test), allow(dead_code, reason = "read by adaptive-2d/arc-leads (the arc leads fit a disc to the opened centres); pinned by opening_tests until then"))]
    pub(crate) fn touch(&self, p: Point2) -> Option<Touch> {
        let centre = nearest_on_boundary(&self.core, p);
        let (dx, dy) = (centre.x - p.x, centre.y - p.y);
        let d = dx.hypot(dy);
        ((d - self.radius).abs() <= OPENING_TOL).then(|| Touch { centre, normal: Point2::new(dx / d, dy / d) })
    }
}

#[cfg(test)]
#[path = "opening_tests.rs"]
mod tests;
