//! The open-edge Adaptive Spiral under "Pass starts at" Outside (#5568,
//! #6102): a pocket area open past the stock edge (or ending on it) is
//! planned by zones (`adaptive::zones`, through its adapter
//! `adaptive::air_zones`): one descent in the air a level, every zone
//! cleared from its open side by passes held to the load on the
//! planner's stock, every other pass reached by a floor link. This
//! module asks the path kernel's `region_air` (through `kernel_air`)
//! whether the area has an air side at all, seats the plan's descent for
//! the ladder's entry law and holds the plan to the pocket's own gates;
//! a plan that fails one keeps the old fallback, by name.
//! Provenance: entering from outside the stock as public machining
//! handbooks describe it; our own design
//! (`docs/decisions/6102-open-edge-air-entry.md`).

use crate::entry::{Entry3D, dive_room};
use crate::geo2d::{Point2, Region};

use super::adaptive::{ZoneAsk, air_zones, boundary_dist, first_crossing};
use super::face::GenError;
use super::kernel_air::air_side_of;
use super::pass_start::StartSide;
use super::pocket::{PocketParams, PocketStrategy};
use super::pocket_hsm::{AIR_ENTRY_GAP, EntryRoom, HSM_REST_MAX, NO_AIR_START, PLAN_TOL, Planned, in_air, over_budget, triangle_about};
use camcraft_pathkernel::region_air::NO_AIR_ROOM;

/// The words of the note that names the air entry of the zone plan.
pub const AIR_SEEDED: &str = "adaptive: Pass starts at Outside - the zone plan enters from the air at";

/// The narrowest cut a spiral zone holds, in tool diameters: narrower is
/// a neck (and the width a bridge between zones needs).
const MIN_CUT_PER_D: f64 = 1.5;

/// The room about the descent the air side is asked for, as a share of
/// the tool radius (the gate only: is the area open to the air at all).
const SEAT_ROOM_PER_R: f64 = 0.6;

/// The room (mm) kept about the helix beyond its radius.
const ROOM_MARGIN: f64 = 0.02;

/// The air past the reach the kernel needs (mm): a hair, so the descent
/// has room after the float error of the offsets.
const REACH_MARGIN: f64 = 0.5;

/// A zone plan with its open centre area, why it is not used, or `None`
/// where the area has no air side.
type Seeded = Option<Result<(Planned, Region), String>>;

/// The Adaptive passes of `region` planned by zones from a descent in
/// the air past its open edge, or why not.
///
/// - `Ok(None)`: no air side (Auto or Inside, no stock, a band round a
///   part, a closed pocket); the caller plans as before, byte for byte.
/// - `Ok(Some(Err(why)))`: the area has an air side but the zone plan
///   cannot be proved or held to its bounds; the caller falls back by
///   name and says `why`.
/// - `Ok(Some(Ok(planned)))`: the plan, with its open centre area: every
///   move of it below the retract plane is in that area.
pub(super) fn air_seeded(region: &Region, p: &PocketParams, side: &StartSide) -> Result<Seeded, GenError> {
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
    match air_side_of(region, side, &Region::empty(), r, p.stock_to_leave, reach) {
        Ok(Some(_)) => {}
        Ok(None) => return Ok(None),
        // A refusal of the kernel is a named fallback, not a failed op.
        Err(e) => return Ok(Some(Err(e.to_string()))),
    }
    let Some(stock) = side.stock.as_ref() else { return Ok(None) };
    Ok(Some(seated(region, stock, p, helix_r)))
}

/// The zone plan of `region` on `stock`, its descent seated for the
/// ladder and held to the pocket's gates.
fn seated(region: &Region, stock: &Region, p: &PocketParams, helix_r: f64) -> Result<(Planned, Region), String> {
    let (r, d) = (p.tool_diameter * 0.5, p.tool_diameter);
    let ask = ZoneAsk {
        r,
        leave: p.stock_to_leave,
        step: crate::load::load_step(d, p.optimal_load),
        limit: p.optimal_load * (1.0 + PLAN_TOL),
        bite: super::adaptive::BITE_LOAD,
        min_cut: MIN_CUT_PER_D * d,
        helix_r,
        gap: AIR_ENTRY_GAP,
        climb: p.climb,
    };
    let mut z = air_zones(region, stock, &ask)?;
    let open = z.map.legal.clone();
    // The ladder's entry law finds the descent as the centroid of this
    // triangle (`dive_room`); the helix stays the asked one.
    let tess = triangle_about(z.spot, helix_r + 0.01).map_err(|e| e.to_string())?;
    let found = dive_room(&tess, if helix_r > 0.0 { helix_r + 1e-3 } else { 0.0 }).ok_or(NO_AIR_ROOM)?;
    let near = (found.x - z.spot.x).hypot(found.y - z.spot.y) <= 1e-6;
    if !(near && in_air(stock, found, r + helix_r) && open.contains(found) && boundary_dist(&open, found) >= helix_r) {
        return Err(NO_AIR_ROOM.into());
    }
    if let Some(w0) = z.walks.first_mut().and_then(|w| w.first_mut()) {
        *w0 = Point2::new(found.x - helix_r, found.y);
    }
    if let Some(x) = first_crossing(&z.walks) {
        return Err(format!("crosses itself at ({:.2}, {:.2})", x.x, x.y));
    }
    let levels = super::equal_steps::cut_levels_for(p.top_z, &p.links.approach, p.bottom_z, p.stepdown).map_err(|e| e.to_string())?.len();
    if let Some(why) = over_budget(&z.travel, levels) {
        return Err(why);
    }
    // A retract hop descends at a pass start in the stock: an air entry
    // descends in the air only.
    if z.hops() > 0 {
        return Err(format!("would reach {} passes a level by retract hops that descend in the stock", z.hops()));
    }
    if z.worst.0 > ask.limit {
        return Err(format!("cannot hold the load ({:.1}% of D at ({:.2}, {:.2}))", z.worst.0 * 100.0, z.worst.1.x, z.worst.1.y));
    }
    if z.rest > HSM_REST_MAX {
        return Err(format!("left {:.1}% of the reachable stock", z.rest * 100.0));
    }
    let mut notes = vec![format!("{AIR_SEEDED} ({:.2}, {:.2}), past the open edge of the stock", found.x, found.y)];
    notes.extend(z.notes.iter().map(|n| format!("adaptive: {n}")));
    notes.push(format!(
        "adaptive: the zone plan reads at most {:.1}% of D at ({:.2}, {:.2}), leaves {:.2}% of the reachable stock, and cuts nothing on {:.0}% of its walks",
        z.worst.0 * 100.0,
        z.worst.1.x,
        z.worst.1.y,
        z.rest * 100.0,
        z.air_share() * 100.0
    ));
    let seat = EntryRoom { seed: found, clear: boundary_dist(&open, found) - 1e-6, helix_r, tess };
    Ok(((z.walks, notes, PocketStrategy::Adaptive, Some(seat), z.joins), open))
}

/// The Adaptive plan `old` of an Outside area, or in its place the zone
/// plan from the air with its open centre area (`Some`), where `old` is
/// the refusal of the air start ([`NO_AIR_START`]) and the area has an air
/// side. Where the air-seeded plan is not proved, `old` stands and a note
/// first says why. Every other plan is `old`, byte for byte.
pub(super) fn instead(region: &Region, p: &PocketParams, side: &StartSide, old: Planned) -> Result<(Planned, Option<Region>), GenError> {
    let refused = old.2 == PocketStrategy::OffsetRings && old.1.iter().any(|n| n.contains(NO_AIR_START));
    if !refused {
        return Ok((old, None));
    }
    Ok(match air_seeded(region, p, side)? {
        Some(Ok((planned, open))) => (planned, Some(open)),
        Some(Err(why)) => {
            let (passes, notes, s, room, joins) = old;
            let notes = std::iter::once(format!("{AIR_NOT_USED}{why}")).chain(notes).collect();
            ((passes, notes, s, room, joins), None)
        }
        None => (old, None),
    })
}

/// The first words of the note that says why an open area is not planned
/// from the air.
pub const AIR_NOT_USED: &str = "adaptive: Pass starts at Outside - no zone plan from the air past the open edge: the plan ";

#[cfg(test)]
#[path = "pocket_air_seat_tests.rs"]
mod tests;
