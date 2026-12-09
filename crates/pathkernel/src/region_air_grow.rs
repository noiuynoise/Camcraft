//! The growth area of an air entry (#5568): where a cut that grows from a
//! descent in the air outside the stock may travel. The air side
//! (`region_air`) joins the pocket area with all the air within its reach;
//! a growth that rings out from the descent needs only the air between the
//! stock outline and the far side of the descent. Past that the rings cut
//! nothing and only add travel. This module keeps the centre area of the
//! air side within one descent's width of the stock, and picks the descent
//! in it. A pure function of its inputs; it changes no other stage.
//! Provenance: our own design (`docs/handoff/air-zones.md`, section 4,
//! "air-seeded growth").

use crate::region_air::AirSide;
use crate::{KERNEL_TOL, Point2, Refusal, Region, Stage, finite};

/// Refusal reason: the inputs of the growth area are not usable numbers.
pub const BAD_GROWTH_INPUT: &str = "the air growth needs a finite room of 0 or more and a finite point to walk toward";
/// Refusal reason: a boolean of the growth area failed.
pub const GROWTH_GEOMETRY: &str = "the air growth area could not be computed from its geometry";

/// The air past the descent's own room that the growth may use, as a share
/// of the tool radius: room for the first ring to turn about the descent.
pub const GROWTH_AIR_PER_R: f64 = 0.5;

/// A descent in the air and the centre area that the growth from it may use.
#[derive(Clone, Debug, PartialEq)]
pub struct AirGrowth {
    /// The descent: its tool disc, and a circle of the asked room about it,
    /// are clear of the stock by the gap and inside [`AirGrowth::center`].
    pub seed: Point2,
    /// The centre area of the air side kept within the band of the stock
    /// outline that holds the descent: the piece of it that holds the seed.
    pub center: Region,
}

fn geo<T>(r: Result<T, camcraft_geometry::geo2d::GeoError>) -> Result<T, Refusal> {
    r.map_err(|_| Refusal::new(Stage::Region, GROWTH_GEOMETRY))
}

/// The distance from `p` to the nearest side of a loop of `r`.
fn edge_dist(r: &Region, p: Point2) -> f64 {
    r.loops()
        .iter()
        .flat_map(|l| {
            let pts = l.points();
            pts.iter().zip(pts.iter().cycle().skip(1)).map(|(a, b)| crate::seg_dist(p, *a, *b)).collect::<Vec<_>>()
        })
        .fold(f64::INFINITY, f64::min)
}

/// The descent nearest `toward` with `room` about it ([`AirSide::descent`])
/// and the centre area that a growth from it may use: the air side's centre
/// area less the air farther than `r + gap + 2 room + GROWTH_AIR_PER_R r`
/// from the stock outline, the piece that holds the seed.
///
/// `Ok(None)`: no descent has the room in that area (`NO_AIR_ROOM`).
pub fn air_growth(side: &AirSide, toward: Point2, room: f64) -> Result<Option<AirGrowth>, Refusal> {
    air_growth_by(side, toward, room, GROWTH_AIR_PER_R)
}

/// [`air_growth`] with `air_per_r` tool radii of air past the descent's
/// room in place of [`GROWTH_AIR_PER_R`].
pub fn air_growth_by(side: &AirSide, toward: Point2, room: f64, air_per_r: f64) -> Result<Option<AirGrowth>, Refusal> {
    if !finite(&[toward.x, toward.y, room, air_per_r]) || room < 0.0 || air_per_r < 0.0 {
        return Err(Refusal::new(Stage::Region, BAD_GROWTH_INPUT));
    }
    let Some(seed) = side.descent(toward, room)? else { return Ok(None) };
    let r = side.radius();
    let band = geo(side.stock().offset(r + side.gap() + 2.0 * room + air_per_r * r))?;
    let kept = geo(side.center().intersect(&band))?;
    let mut center = None;
    for l in kept.loops().iter().filter(|l| l.is_ccw()) {
        let piece = geo(geo(Region::new(vec![l.clone()]))?.intersect(&kept))?;
        if piece.contains(seed) {
            center = Some(piece);
            break;
        }
    }
    let Some(center) = center else { return Ok(None) };
    // The room about the seed holds in the kept piece too (the band may
    // cut into it), else no descent is given.
    let held = center.contains(seed) && (room <= KERNEL_TOL || edge_dist(&center, seed) >= room) && side.clear_by(seed, room);
    Ok(held.then_some(AirGrowth { seed, center }))
}

#[cfg(test)]
#[path = "region_air_grow_tests.rs"]
mod tests;
