//! The level's one descent (`zones`): in the air outside the stock, its
//! disc and helix clear of the stock by the asked gap, as near the first
//! pass as the air allows, and the straight lead-in from the helix's end
//! onto that pass. Entering from outside the stock as public machining
//! handbooks describe it; our own design.

use crate::geo2d::{Point2, Region};

use super::path::{dist, nearest_on};
use super::{Ask, Map, ZoneError};

/// Margin (mm) kept inside the descent room past the gap, for the
/// offsets' arc tolerance.
const ROOM_MARGIN: f64 = 0.01;

/// The descent stands this many tool radii deeper in the air than it
/// needs, where there is room.
const DEEP_PER_R: f64 = 1.0;

/// The cutter centres where the descent may stand: the air shrunk by the
/// disc, the helix and the gap, its helix inside the legal centres.
pub(super) fn room(map: &Map, ask: &Ask) -> Result<Region, ZoneError> {
    let hr = ask.helix_r;
    let air = map.air.offset(-(ask.r + hr + ask.gap + ROOM_MARGIN))?;
    let legal = if hr > 0.0 { map.legal.offset(-(hr + ROOM_MARGIN))? } else { map.legal.clone() };
    let room = air.intersect(&legal)?;
    // A tool radius deeper where the air allows: the links onto the first
    // passes keep off the helix's circle.
    let deep = room.offset(-DEEP_PER_R * ask.r)?;
    Ok(if deep.area() > 1e-3 { deep } else { room })
}

/// The descent nearest `to` in `room`, and where its helix ends (the
/// walk's first point: the west point of the helix).
pub(super) fn descent(room: &Region, ask: &Ask, to: Point2) -> Option<(Point2, Point2)> {
    let spot = if room.contains(to) { to } else { nearest_on(room, to)? };
    // The boundary point read back inside by a hair.
    let spot = if room.contains(spot) { spot } else { nearest_inside(room, spot)? };
    Some((spot, Point2::new(spot.x - ask.helix_r, spot.y)))
}

/// A point of `room` within a few microns of `p` on the boundary.
fn nearest_inside(room: &Region, p: Point2) -> Option<Point2> {
    for k in 1..=8 {
        let e = 1e-4 * f64::from(1u32 << k);
        for i in 0..16 {
            let a = f64::from(i) * std::f64::consts::TAU / 16.0;
            let q = Point2::new(p.x + e * a.cos(), p.y + e * a.sin());
            if room.contains(q) {
                return Some(q);
            }
        }
    }
    None
}

/// Does the segment `a -> b` stay inside `legal` (its disc out of the keep)?
pub(super) fn inside(legal: &Region, a: Point2, b: Point2) -> Result<bool, ZoneError> {
    if dist(a, b) <= 1e-9 {
        return Ok(legal.contains(a));
    }
    within(legal, &[a, b])
}

/// Does the polyline `pts` stay inside `legal`?
pub(super) fn within(legal: &Region, pts: &[Point2]) -> Result<bool, ZoneError> {
    let out = legal.clip_polyline(pts, false)?;
    Ok(out.iter().all(|s| super::path::length(s) <= 1e-6))
}
