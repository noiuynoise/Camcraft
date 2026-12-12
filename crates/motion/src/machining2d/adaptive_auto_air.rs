//! "Pass starts at" Auto on the 2D Adaptive operation (#6102, #5568): an
//! area with an air side past the stock edge is planned from the air as
//! Outside plans it (the #1950 air plan, else the zone plan), where that
//! plan passes every gate of Outside. Every other area keeps the Auto
//! plan, byte for byte; an open area whose plan from the air fails keeps
//! it too, with one note that says why. Only the operation's own plain
//! planners call this (no rest pass, no "Do not touch" items): the
//! Pocket, the rest and the 3-D ladders never read it.
//! Provenance: entering from outside the stock as public machining
//! handbooks describe it; our own design
//! (`docs/decisions/6102-open-edge-air-entry.md`).

use crate::cl::Toolpath;
use crate::geo2d::Region;

use super::adaptive_troch::{AdaptiveTrochParams, WHO as TROCH_WHO, trochoidal_planned};
use super::corner_relief::{CornerRelief, plan_corner_reliefs};
use super::face::GenError;
use super::kernel_air::air_side_of;
use super::pass_start::{PassStart, StartSide};
use super::pocket::{PocketParams, PocketStrategy, non_sliver_center};
use super::pocket_air_seat::{air_seeded, gate_reach, trochoidal};
use super::pocket_seat::{NARROWER_THAN_TOOL, NO_AIR_PLAN, narrow_seeded, pocket_started_opened};
use super::pocket_hsm::{NO_AIR_START, Planned};
use super::pocket_hsm_start::hsm_judged;
use super::predrilled::PreHole;

/// The words of the note that names the air entry of the zone plan
/// under Auto.
pub const AUTO_AIR_SEEDED: &str = "adaptive: Pass starts at Auto - the zone plan enters from the air at";

/// The same, for the Trochoidal method.
pub const TROCH_AUTO_AIR_SEEDED: &str = "2D Adaptive (Trochoidal): Pass starts at Auto - the zone plan enters from the air at";

/// The note of every plan from the air under Auto, after its planner's
/// name: the user did not ask for the entry from the air, so it is said.
pub const AUTO_FROM_AIR: &str = "Pass starts at Auto enters this area from the air past the open edge of the stock, as Outside does - clamps and fixtures there are not modelled, so check that the air is clear";

/// The first words, after the planner's name, of the note that says why
/// an open area keeps the Auto plan.
pub const AUTO_AIR_NOT_USED: &str = "Pass starts at Auto - the area has an open edge, but no plan from the air: the plan ";

/// The note of a proved pre-drilled hole that a plan from the air does
/// not read.
const AUTO_AIR_HOLES: &str = "entry: pre-drilled entry not used here - Pass starts at Auto enters this area from the air past the open edge of the stock";

/// A path, and whether it is a zone plan from the air: its moves leave
/// the operation's region past its open edge, into the air beyond the
/// stock (the caller's verdicts must read that air as open; the plan's
/// own areas are not handed on, so the verdict does not take its word).
pub type WithAir = (Toolpath, bool);

/// The Outside side Auto is planned on: under Auto, off a part's band,
/// with a stock outline `air_stock` known; `None` keeps the Auto plan.
fn outside_of(side: &StartSide, air_stock: Option<&Region>) -> Option<StartSide> {
    let stock = air_stock.filter(|s| !s.is_empty())?;
    (side.start == PassStart::Auto && !side.around_part).then(|| StartSide { start: PassStart::Outside, stock: Some(stock.clone()), around_part: false })
}

/// The 2D Adaptive operation's Spiral plan of `region` (no rest pass, no
/// "Do not touch" items): `pocket_started_on` under `side`, except
/// that under Auto an area with an air side past `air_stock` (the stock
/// outline in the area's frame) is planned from the air as Outside plans
/// it, said by [`AUTO_FROM_AIR`]. Where that plan fails a gate, or any
/// step of it fails, the Auto plan stands, byte for byte, after one note
/// that says why ([`AUTO_AIR_NOT_USED`]). With no air side, or with
/// `air_stock` `None`, it is `pocket_started_on`, byte for byte. Under
/// Auto and Outside alike, a zone plan is said by `true`.
pub fn adaptive_op_spiral(
    region: &Region,
    p: &PocketParams,
    holes: &[PreHole],
    relief: &CornerRelief,
    side: &StartSide,
    air_stock: Option<&Region>,
) -> Result<WithAir, GenError> {
    let outside = outside_of(side, air_stock).filter(|_| p.strategy == PocketStrategy::Adaptive);
    let Some(outside) = outside else { return plain(region, p, holes, relief, side) };
    let r = 0.5 * p.tool_diameter;
    let why = match air_side_of(region, &outside, &Region::empty(), r, p.stock_to_leave, gate_reach(r)) {
        Ok(None) => return plain(region, p, holes, relief, side),
        // A refusal of the kernel cannot prove there is no air side: said.
        Err(e) => e.to_string(),
        Ok(Some(_)) => match spiral_from_air(region, p, holes, relief, &outside) {
            Ok(Ok(planned)) => return Ok(planned),
            Ok(Err(why)) => why,
            Err(e) => e.to_string(),
        },
    };
    let (mut path, air) = match plain(region, p, holes, relief, side) {
        Ok(planned) => planned,
        // Narrower than the tool inside the stock: the refusal says why
        // the plan from the air was not made either.
        Err(GenError::Invalid(m)) if m.starts_with(NARROWER_THAN_TOOL) && !m.contains(NO_AIR_PLAN) => return Err(GenError::Invalid(format!("{m}{NO_AIR_PLAN}{why}"))),
        Err(e) => return Err(e),
    };
    path.notes.insert(0, format!("adaptive: {AUTO_AIR_NOT_USED}{why}; the Auto order stands"));
    Ok((path, air))
}

/// `pocket_started_on` under `side`, `true` with a zone plan from the
/// air (an Outside plan).
fn plain(region: &Region, p: &PocketParams, holes: &[PreHole], relief: &CornerRelief, side: &StartSide) -> Result<WithAir, GenError> {
    let (path, open) = pocket_started_opened(region, p, holes, relief, side)?;
    Ok((path, open.is_some()))
}

/// The Spiral plan of `region` from the air on `outside`, posted as
/// Outside posts it, or why there is none.
fn spiral_from_air(region: &Region, p: &PocketParams, holes: &[PreHole], relief: &CornerRelief, outside: &StartSide) -> Result<Result<WithAir, String>, GenError> {
    p.validate()?;
    relief.validate()?;
    let Some(stock) = outside.stock.as_ref() else { return Ok(Err("has no stock outline".into())) };
    if region.is_empty() {
        return Ok(Err("has no area".into()));
    }
    let off = 0.5 * p.tool_diameter + p.stock_to_leave;
    let center = non_sliver_center(region, off)?;
    let mut said = vec![format!("adaptive: {AUTO_FROM_AIR}")];
    if p.links.approach.predrilled && holes.iter().any(PreHole::usable) {
        said.push(AUTO_AIR_HOLES.to_owned());
    }
    let seam = crate::machining3d::LevelSeam::default();
    if center.is_empty() {
        // #6102: narrower than the tool inside the stock, but open past
        // its edge: the zone plan stands the cutter in the air (every
        // edge inside the stock a wall at r + leave), or why not.
        return Ok(match narrow_seeded(region, p, relief, outside, AUTO_AIR_SEEDED)? {
            Ok((planned, open, reliefs)) => {
                let path = super::pocket_over::pocket_over_planned(region, &open, p, said, false, &[], &reliefs, outside, &seam, Some((planned, open.clone())))?;
                Ok((path, true))
            }
            Err(why) => Err(why.unwrap_or_else(|| "finds no room in the air past the open edge for its descent".into())),
        });
    }
    let (planned, open) = match from_air(region, &center, p, stock, outside)? {
        Ok(planned) => planned,
        Err(why) => return Ok(Err(why)),
    };
    // The zone plan's moves leave the region past its open edge; the
    // #1950 plan's keep to its centre area.
    let air = open.is_some();
    let plan = plan_corner_reliefs(region, &center, off, relief)?;
    let pre = (planned, open.unwrap_or_else(|| center.clone()));
    let path = super::pocket_over::pocket_over_planned(region, &center, p, said, false, &[], &plan.reliefs, outside, &seam, Some(pre))?;
    Ok(Ok((path, air)))
}

/// Outside's Adaptive plan of `center` on `stock` where it is from the
/// air, with the centre area its moves keep to: every piece planned from
/// the air (#1950, `hsm_judged` with `air_only`), else, where a piece has
/// no air start, the zone plan (`air_seeded`) with its open centre area;
/// or why there is none.
fn from_air(region: &Region, center: &Region, p: &PocketParams, stock: &Region, outside: &StartSide) -> Result<Result<(Planned, Option<Region>), String>, GenError> {
    Ok(match hsm_judged(center, p, Some(stock), true, None)? {
        Ok(planned) => Ok((planned, None)),
        Err(why) if why == NO_AIR_START => match air_seeded(region, p, outside, AUTO_AIR_SEEDED)? {
            Some(seeded) => seeded.map(|(planned, open)| (planned, Some(open))),
            None => Err("finds no room in the air past the open edge for its descent".into()),
        },
        Err(why) => Err(why),
    })
}

/// The 2D Adaptive operation's Trochoidal plan of `region` with no "Do
/// not touch" items: `adaptive_trochoidal_on` under `side`, except that
/// under Auto an area with an air side past `air_stock` is planned by
/// zones from the air as Outside plans it (`trochoidal_from_air`). Under
/// Auto and Outside alike, a zone plan is said by `true`.
pub fn adaptive_op_trochoidal(region: &Region, p: &PocketParams, t: &AdaptiveTrochParams, side: &StartSide, air_stock: Option<&Region>) -> Result<WithAir, GenError> {
    trochoidal_planned(region, p, t, None, side, air_stock)
}

/// The Trochoidal method's zone plan from the air under Auto, after the
/// method's own checks: `None` where `side` is not Auto or the area has
/// no air side (the bored lanes stand, byte for byte); the plan with its
/// [`AUTO_FROM_AIR`] note; or the note that says why the bored lanes
/// stand.
pub(super) fn trochoidal_from_air(region: &Region, p: &PocketParams, t: &AdaptiveTrochParams, side: &StartSide, air_stock: Option<&Region>) -> Option<Result<Toolpath, String>> {
    let outside = outside_of(side, air_stock)?;
    let why = match trochoidal(region, p, t, &outside, TROCH_AUTO_AIR_SEEDED) {
        Ok(None) => return None,
        Ok(Some(Ok(mut path))) => {
            path.notes.insert(0, format!("{TROCH_WHO}: {AUTO_FROM_AIR}"));
            return Some(Ok(path));
        }
        Ok(Some(Err(why))) => why,
        Err(e) => e.to_string(),
    };
    Some(Err(format!("{TROCH_WHO}: {AUTO_AIR_NOT_USED}{why}, so each lane enters by its own bore helix, as Auto plans it")))
}

#[cfg(test)]
#[path = "adaptive_auto_air_tests.rs"]
mod tests;
