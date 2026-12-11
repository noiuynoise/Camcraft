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

use super::adaptive::{ZONE_WINDOW_PER_R, ZoneAsk, ZoneLoops, air_zones, boundary_dist, first_crossing};
use super::adaptive_troch::{AdaptiveTrochParams, WHO as TROCH_WHO};
use super::face::GenError;
use super::trochoid_slot::TrochoidReturn;
use crate::cl::Toolpath;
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
///
/// `first`: the words of the note that names the air entry.
pub(super) fn air_seeded(region: &Region, p: &PocketParams, side: &StartSide, first: &str) -> Result<Seeded, GenError> {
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
    let ask = zone_ask(p, p.optimal_load * (1.0 + PLAN_TOL), helix_r, None);
    Ok(Some(seated(region, stock, p, &ask, ("adaptive", first))))
}

/// The zone plan's ask for `p`: no cut over `limit` (ae/D), a descent of
/// helix radius `helix_r`, trochoidal `loops` (the Trochoidal method).
fn zone_ask(p: &PocketParams, limit: f64, helix_r: f64, loops: Option<ZoneLoops>) -> ZoneAsk {
    let (r, d) = (p.tool_diameter * 0.5, p.tool_diameter);
    ZoneAsk {
        r,
        leave: p.stock_to_leave,
        step: crate::load::load_step(d, p.optimal_load),
        limit,
        bite: super::adaptive::BITE_LOAD,
        min_cut: MIN_CUT_PER_D * d,
        helix_r,
        gap: AIR_ENTRY_GAP,
        climb: p.climb,
        loops,
    }
}

/// The zone plan of `region` on `stock` for `ask`, its descent seated for
/// the ladder and held to the pocket's gates; `who` and `first`: the
/// words its notes start with, and its first note's.
fn seated(region: &Region, stock: &Region, p: &PocketParams, ask: &ZoneAsk, (who, first): (&str, &str)) -> Result<(Planned, Region), String> {
    let (r, helix_r) = (p.tool_diameter * 0.5, ask.helix_r);
    let ask = *ask;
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
    let mut notes = vec![format!("{first} ({:.2}, {:.2}), past the open edge of the stock", found.x, found.y)];
    notes.extend(z.notes.iter().map(|n| format!("{who}: {n}")));
    notes.push(format!(
        "{who}: the zone plan reads at most {:.1}% of D at ({:.2}, {:.2}), leaves {:.2}% of the reachable stock, and cuts nothing on {:.0}% of its walks",
        z.worst.0 * 100.0,
        z.worst.1.x,
        z.worst.1.y,
        z.rest * 100.0,
        z.air_share() * 100.0
    ));
    notes.extend(left_uncut(region, stock, &open, p).map_err(|e| e.to_string())?.into_iter().map(|n| format!("{who}: {n}")));
    let seat = EntryRoom { seed: found, clear: boundary_dist(&open, found) - 1e-6, helix_r, tess };
    Ok(((z.walks, notes, PocketStrategy::Adaptive, Some(seat), z.joins), open))
}

/// The words, after the planner's name, of the note of each piece of the
/// area a zone plan leaves uncut (#6102): the app counts them as one
/// warning ([`left_uncut_pieces`]).
pub const LEFT_UNCUT: &str = "left uncut - the zone plan from the air reaches no part of the piece at";

/// The least overlap (mm2) of a piece with the cutter's reach that reads
/// as a cut.
const TOUCH_AREA: f64 = 1e-6;

/// The notes of each connected piece of `region` on `stock` that no
/// cutter position of the zone plan's legal centres `open` touches: its
/// place, the floor level, its width (twice its largest inscribed
/// radius) and the tool's. Corner residue of a piece that is cut is not
/// a piece left: only a piece the cutter's disc never reaches is named.
fn left_uncut(region: &Region, stock: &Region, open: &Region, p: &PocketParams) -> Result<Vec<String>, GenError> {
    let geo = |e: crate::geo2d::GeoError| GenError::Invalid(format!("measuring the pieces left uncut: {e}"));
    let r = 0.5 * p.tool_diameter;
    let reach = open.offset(r).map_err(geo)?;
    let leave = p.stock_to_leave.max(0.0);
    let mut said = Vec::new();
    for piece in super::adaptive::zones::pieces(&region.intersect(stock).map_err(geo)?).map_err(|e| GenError::Invalid(e.to_string()))? {
        if piece.intersect(&reach).map_err(geo)?.area().abs() > TOUCH_AREA {
            continue;
        }
        let Some((lo, hi)) = piece.bounds() else { continue };
        let (c, half) = (Point2::new(0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y)), 0.5 * (hi.x - lo.x).max(hi.y - lo.y));
        let width = super::pocket_seat::widest_piece(&piece, half + 1.0).map_or_else(|| "of a width not measured".to_owned(), |w| format!("{w:.3} mm wide"));
        let needs = if leave > 0.0 { format!("the {:.3} mm the {:.3} mm tool needs with {leave:.3} mm left on each wall", p.tool_diameter + 2.0 * leave, p.tool_diameter) } else { format!("the {:.3} mm tool", p.tool_diameter) };
        said.push(format!("{LEFT_UNCUT} ({:.2}, {:.2}) at Z{:.3}: it is {width} against {needs}, and has no open edge - cut it with a smaller tool or another operation", c.x, c.y, p.bottom_z));
    }
    Ok(said)
}

/// How many pieces the notes say a zone plan left uncut (#6102: the op
/// raises a warning for them, not only the notes).
#[must_use]
pub fn left_uncut_pieces(notes: &[String]) -> usize {
    notes.iter().filter(|n| n.contains(LEFT_UNCUT)).count()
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
    Ok(match air_seeded(region, p, side, AIR_SEEDED)? {
        Some(Ok((planned, open))) => (planned, Some(open)),
        Some(Err(why)) => {
            let (passes, notes, s, room, joins) = old;
            let notes = std::iter::once(format!("{AIR_NOT_USED}{why}")).chain(notes).collect();
            ((passes, notes, s, room, joins), None)
        }
        None => (old, None),
    })
}

/// The words of the note that names the air entry of the Trochoidal
/// method's zone plan.
pub const TROCH_AIR_SEEDED: &str = "2D Adaptive (Trochoidal): Pass starts at Outside - the zone plan enters from the air at";

/// Why an Outside area has no air side, for the note of the bores.
pub(super) fn no_air_why(side: &StartSide) -> String {
    let why = if side.around_part {
        "the area surrounds the part (the band of an Outside start has no open edge of its own)"
    } else if side.stock.as_ref().is_none_or(Region::is_empty) {
        "no stock outline is known here"
    } else {
        "the area has no open edge past the stock outline"
    };
    why.to_owned()
}

/// The Trochoidal method's plan of `region` under Outside (#6102,
/// #5568): the zone plan from one plunge in the air a level, each channel
/// of a zone cleared by trochoidal loops of `t`'s band, the rest by passes,
/// none over `t`'s engagement limit; posted by the pocket's own ladder.
///
/// - `Ok(None)`: no air side; the caller bores its lanes as Auto does.
/// - `Ok(Some(Err(why)))`: an air side, but the plan is not made or not
///   proved; the caller bores its lanes and says `why`.
///
/// `first`: the words of the note that names the air entry.
pub(super) fn trochoidal(region: &Region, p: &PocketParams, t: &AdaptiveTrochParams, side: &StartSide, first: &str) -> Result<Option<Result<Toolpath, String>>, GenError> {
    let r = p.tool_diameter * 0.5;
    match air_side_of(region, side, &Region::empty(), r, p.stock_to_leave, gate_reach(r)) {
        Ok(Some(_)) => {}
        Ok(None) => return Ok(None),
        Err(e) => return Ok(Some(Err(e.to_string()))),
    }
    let Some(stock) = side.stock.as_ref() else { return Ok(None) };
    if t.ret == Some(TrochoidReturn::Retract) {
        return Ok(Some(Err("links its loops on the floor, and the return between loops asked is a retract".into())));
    }
    // The loops go down in the air by a plunge: the Entry is not read.
    let pz = PocketParams { entry: Entry3D::Plunge, strategy: PocketStrategy::Adaptive, ..*p };
    let ae = 0.5 * (1.0 - t.max_engagement.clamp(0.0, 180.0).to_radians().cos());
    // The engagement asked is a cap: planned at it, not past it by the
    // spiral's planning tolerance.
    let ask = zone_ask(&pz, ae, 0.0, Some(ZoneLoops { width: t.loop_width }));
    let planned = match seated(region, stock, &pz, &ask, (TROCH_WHO, first)) {
        Ok(planned) => planned,
        Err(why) => return Ok(Some(Err(why))),
    };
    let mut said = Vec::new();
    if p.entry != Entry3D::Plunge {
        said.push(format!("{TROCH_WHO}: the zone plan goes down in the air by a plunge - the Entry setting is not read"));
    }
    if t.ret.is_some() || t.return_feed.is_some() {
        said.push(format!("{TROCH_WHO}: the loops are reached by the zone plan's floor links - the Return and Return feed settings are not read"));
    }
    let center = super::pocket::non_sliver_center(region, r + p.stock_to_leave)?;
    let path = super::pocket_over::pocket_over_planned(region, &center, &pz, said, false, &[], &[], side, &crate::machining3d::LevelSeam::default(), Some(planned))?;
    // A custom limit is held by the whole path on the real stock, as the
    // bored lanes hold it (else their path is taken).
    if t.max_engagement != super::trochoid_slot::DEFAULT_MAX_ENGAGEMENT {
        let spec = crate::quality::QualitySpec::new(p.tool_diameter);
        let real = region.intersect(stock).map_err(|e| GenError::Invalid(format!("{TROCH_WHO}: measuring stock: {e}")))?;
        let mut dex = crate::quality::stock_for(&real, p.top_z, p.bottom_z, p.tool_diameter, &spec).map_err(|e| GenError::Invalid(format!("{TROCH_WHO}: measuring stock: {e}")))?;
        let q = crate::quality::measure(&path, &mut dex, &spec).map_err(|e| GenError::Invalid(format!("{TROCH_WHO}: measuring stock: {e}")))?;
        if q.max_deg > t.max_engagement {
            return Ok(Some(Err(format!("reads {:.1} deg, past the {:.1} deg engagement limit", q.max_deg, t.max_engagement))));
        }
    }
    Ok(Some(Ok(path)))
}

/// The air past the stock edge the gate of every zone plan asks the
/// kernel for, for a tool of radius `r` (mm): the least of any descent's.
pub(super) fn gate_reach(r: f64) -> f64 {
    2.0 * r + AIR_ENTRY_GAP + 2.0 * SEAT_ROOM_PER_R * r + REACH_MARGIN
}

/// The region the verdicts read for a zone plan from the air (#6102): the
/// operation's `region` joined with the air the plan's moves can sweep
/// past the stock. The zone plan keeps every cutter centre inside a window
/// (`ZONE_WINDOW_PER_R` radii) about the bounds of the region on the stock,
/// so its tool discs lie in that window grown by `r` and the stock to
/// leave `leave`; the air is that window less the stock `outline`. Built
/// from the inputs only (never from the planner's own areas) and outside
/// the stock only, so every edge inside the stock stays a wall. Without a
/// zone plan (`air` false) or without an outline the region is returned
/// unchanged.
pub fn zone_verify_region(region: Region, outline: Option<&Region>, air: bool, r: f64, leave: f64) -> Result<Region, crate::geo2d::GeoError> {
    let (true, Some(stock)) = (air, outline) else { return Ok(region) };
    let Some((lo, hi)) = region.intersect(stock)?.bounds() else { return Ok(region) };
    let m = (ZONE_WINDOW_PER_R + 1.0) * r + leave.max(0.0) + REACH_MARGIN;
    let pts = vec![Point2::new(lo.x - m, lo.y - m), Point2::new(hi.x + m, lo.y - m), Point2::new(hi.x + m, hi.y + m), Point2::new(lo.x - m, hi.y + m)];
    let window = Region::new(vec![crate::geo2d::Loop::new(pts)?])?;
    region.union(&window.difference(stock)?)
}

/// The first words of the note that says why an open area is not planned
/// from the air.
pub const AIR_NOT_USED: &str = "adaptive: Pass starts at Outside - no zone plan from the air past the open edge: the plan ";

#[cfg(test)]
#[path = "pocket_air_seat_tests.rs"]
mod tests;
