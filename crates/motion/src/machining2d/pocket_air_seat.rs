//! The air-seeded growth of the Adaptive Spiral under "Pass starts at"
//! Outside (#5568, #6102): a pocket area open past the stock edge (or
//! ending on it) is entered in the air outside the stock, and the growth
//! rings walk from there into the material. A thin adapter: the path
//! kernel's `region_air` (through `kernel_air`) finds the air side, the
//! open centre area and the proved descent; this module maps them onto
//! the old planner's entry room and growth plan, and goes away when the
//! kernel plans 2D Adaptive (#4895).
//! Provenance: entering from outside the stock as public machining
//! handbooks describe it; our own design (`docs/handoff/air-zones.md`).

use crate::entry::{Entry3D, dive_room};
use crate::geo2d::Region;

use super::adaptive::{AdaptivePlan, AdaptiveSpec, boundary_dist, central_point, first_crossing, plan_open_air};
use super::face::GenError;
use super::kernel_air::air_side_of;
use super::pass_start::StartSide;
use super::pocket::{PocketParams, PocketStrategy};
use super::pocket_hsm::{AIR_ENTRY_GAP, EntryRoom, HSM_REST_MAX, NO_AIR_START, Planned, components, hsm_passes, in_air, over_budget, triangle_about};
use camcraft_pathkernel::region_air::{AirSide, NO_AIR_ROOM};
use camcraft_pathkernel::region_air_grow::air_growth;

/// The words of the note that names the air entry of the growth plan.
pub const AIR_SEEDED: &str = "adaptive: Pass starts at Outside - the growth plan enters from the air at";

/// The first words of the growth planner's note of a load over its bound.
const OVERLOAD: &str = "adaptive: worst planned load";

/// The room about the air seed, as a share of the tool radius: the growth
/// planner reads the clearance at its entry as the half-width of the area
/// (`adaptive::budget`), and refuses a seed with less as a long channel.
const SEAT_ROOM_PER_R: f64 = 0.6;

/// The room (mm) kept about the helix beyond its radius.
const ROOM_MARGIN: f64 = 0.02;

/// The air past the reach the kernel needs (mm): a hair, so the descent
/// has room after the float error of the offsets.
const REACH_MARGIN: f64 = 0.5;

/// The share of the old centre area (mm^2) that the open centre may miss
/// before the seat is refused: offset noise only.
const COVER_TOL: f64 = 1e-3;

/// An air-seeded plan with its open centre area, why it is not used, or
/// `None` where the area has no air side.
type Seeded = Option<Result<(Planned, Region), String>>;

/// The Adaptive passes of `region` (centre area `center`) grown from a
/// descent in the air past its open edge, or why not.
///
/// - `Ok(None)`: no air side (Auto or Inside, no stock, a band round a
///   part, a closed pocket); the caller plans as before, byte for byte.
/// - `Ok(Some(Err(why)))`: the area has an air side but the air-seeded
///   plan cannot be proved or held to its bounds; the caller falls back by
///   name and says `why`.
/// - `Ok(Some(Ok(planned)))`: the plan, with its open centre area: every
///   move of it below the retract plane is in that area.
pub(super) fn air_seeded(region: &Region, center: &Region, p: &PocketParams, side: &StartSide) -> Result<Seeded, GenError> {
    let r = p.tool_diameter * 0.5;
    let helix_r = match p.entry {
        Entry3D::Helix => p.helix_radius.max(0.0),
        Entry3D::Plunge => 0.0,
        _ => {
            // Only a vertical descent is proved clear of the stock here.
            return match air_side_of(region, side, &Region::empty(), r, p.stock_to_leave, 2.0 * r + AIR_ENTRY_GAP + REACH_MARGIN) {
                Ok(None) => Ok(None),
                Err(e) => Ok(Some(Err(e.to_string()))),
                Ok(Some(_)) => Ok(Some(Err("cannot prove a ramp or arc entry in the air; only a helix or plunge descends there".into()))),
            };
        }
    };
    let room = (helix_r + ROOM_MARGIN).max(SEAT_ROOM_PER_R * r);
    let reach = 2.0 * r + AIR_ENTRY_GAP + 2.0 * room + REACH_MARGIN;
    let air = match air_side_of(region, side, &Region::empty(), r, p.stock_to_leave, reach) {
        Ok(Some(air)) => air,
        Ok(None) => return Ok(None),
        // A refusal of the kernel is a named fallback, not a failed op.
        Err(e) => return Ok(Some(Err(e.to_string()))),
    };
    Ok(Some(seated(&air, center, p, r, (helix_r, room))))
}

fn seated(air: &AirSide, center: &Region, p: &PocketParams, r: f64, (helix_r, room): (f64, f64)) -> Result<(Planned, Region), String> {
    let toward = central_point(center).map(|w| w.0).ok_or("has no centre to walk in to")?;
    let grown = air_growth(air, toward, room).map_err(|e| e.to_string())?.ok_or(NO_AIR_ROOM)?;
    let (seed, open) = (grown.seed, grown.center);
    if components(&open).map_err(|e| e.to_string())?.len() != 1 {
        return Err("has more than one open piece; one air entry serves one piece only".into());
    }
    // The growth must reach all the material that the old centre reaches.
    let stock = air.stock();
    let near = center.intersect(&stock.offset(r).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    let missed = near.difference(&open).map_err(|e| e.to_string())?.area();
    if !(missed.is_finite() && missed <= COVER_TOL) {
        return Err(format!("would leave {missed:.1} mm^2 of the area outside the open centre"));
    }
    // The ladder's entry law finds the seed as the centroid of this
    // triangle (`dive_room`); the helix stays the asked one.
    let tess = triangle_about(seed, helix_r + 0.01).map_err(|e| e.to_string())?;
    let found = dive_room(&tess, if helix_r > 0.0 { helix_r + 1e-3 } else { 0.0 }).ok_or(NO_AIR_ROOM)?;
    if !(air.clear_by(found, helix_r) && in_air(stock, found, r + helix_r) && open.contains(found) && boundary_dist(&open, found) >= helix_r) {
        return Err(NO_AIR_ROOM.into());
    }
    let seat = EntryRoom { seed: found, clear: boundary_dist(&open, found) - 1e-6, helix_r, tess };
    let (passes, mut notes, rest, room_out, joins, travel, refused) =
        hsm_passes(&open, p, Some(stock), true, Some(seat), true).map_err(|e| e.to_string())?;
    if let Some(why) = refused {
        return Err(why);
    }
    if let Some(x) = first_crossing(&passes) {
        return Err(format!("crosses itself at ({:.2}, {:.2})", x.x, x.y));
    }
    let levels = super::equal_steps::cut_levels_for(p.top_z, &p.links.approach, p.bottom_z, p.stepdown).map_err(|e| e.to_string())?.len();
    if let Some(why) = over_budget(&travel, levels) {
        return Err(why);
    }
    // A retract hop descends at a pass start in the stock: an air entry
    // descends in the air only.
    if travel.hops > 0 {
        return Err(format!("would reach {} passes a level by retract hops that descend in the stock", travel.hops));
    }
    // The growth from the air holds the load bound, or it is not used.
    if let Some(over) = notes.iter().find(|n| n.starts_with(OVERLOAD)) {
        return Err(format!("cannot hold the load ({})", over.trim_start_matches("adaptive: ")));
    }
    if rest > HSM_REST_MAX {
        return Err(format!("left {:.0}% of the area it could not cut within twice the load", rest * 100.0));
    }
    notes.insert(0, format!("{AIR_SEEDED} ({:.2}, {:.2}), past the open edge of the stock", found.x, found.y));
    Ok(((passes, notes, PocketStrategy::Adaptive, room_out, joins), open))
}

/// The Adaptive plan `old` of an Outside area, or in its place the plan
/// grown from the air with its open centre area (`Some`), where `old` is
/// the refusal of the air start ([`NO_AIR_START`]) and the area has an air
/// side. Where the air-seeded plan is not proved, `old` stands and a note
/// first says why. Every other plan is `old`, byte for byte.
pub(super) fn instead(region: &Region, center: &Region, p: &PocketParams, side: &StartSide, old: Planned) -> Result<(Planned, Option<Region>), GenError> {
    let refused = old.2 == PocketStrategy::OffsetRings && old.1.iter().any(|n| n.contains(NO_AIR_START));
    if !refused {
        return Ok((old, None));
    }
    Ok(match air_seeded(region, center, p, side)? {
        Some(Ok((planned, open))) => (planned, Some(open)),
        Some(Err(why)) => {
            let (passes, notes, s, room, joins) = old;
            let notes = std::iter::once(format!("{AIR_NOT_USED}{why}")).chain(notes).collect();
            ((passes, notes, s, room, joins), None)
        }
        None => (old, None),
    })
}

/// The first words of the note that says why an open area is not grown
/// from the air.
pub const AIR_NOT_USED: &str = "adaptive: Pass starts at Outside - no growth from the air past the open edge: the plan ";

/// The growth plan of the piece `comp` from an entry seated in the air
/// outside `stock` (the `None if air_only` arm of `hsm_passes`): planned on
/// the material clipped to the stock, with its area. `None` when the entry
/// is not in the air (the caller refuses as before).
pub(super) fn grow_from_air(reach: &Region, comp: &Region, spec: &AdaptiveSpec, stock: Option<&Region>) -> Result<Option<(AdaptivePlan, f64)>, GenError> {
    let Some(st) = stock.filter(|s| !s.is_empty()) else { return Ok(None) };
    if !(comp.contains(spec.seed) && in_air(st, spec.seed, spec.bore)) {
        return Ok(None);
    }
    let mat = reach.intersect(st)?;
    // Past the stock outline is air, not a part wall (as #1950's air plan
    // reads it): the planner's stock opens it.
    let air = st.offset(4.0 * spec.r)?.difference(st)?;
    Ok(Some((plan_open_air(&mat, comp, spec, &air)?, mat.area())))
}

#[cfg(test)]
#[path = "pocket_air_seat_tests.rs"]
mod tests;
