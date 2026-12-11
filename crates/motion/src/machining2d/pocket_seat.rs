//! The 2D pocket entry points that take a start side and a level seam
//! (#3316, #3325); split from `pocket.rs` to keep it under 400 lines.
//! Provenance: our own design notes (ring order and seat picks).

use crate::cl::Toolpath;
use crate::geo2d::Region;
use crate::machining3d::LevelSeam;

use super::corner_relief::{CornerRelief, plan_corner_reliefs};
use super::face::GenError;
use super::pass_start::StartSide;
use super::pocket::{PocketParams, non_sliver_center};
use super::predrilled::PreHole;

/// [`super::pocket_started`] with the stock known: Inside and Outside walk
/// the level curves of one side (`level_rings`), each full-width cut named.
/// The Adaptive plan reads `side.stock` and `side.start` through
/// `pocket_hsm_start::adaptive_passes_from` (#3355).
pub fn pocket_started_on(
    region: &Region,
    p: &PocketParams,
    holes: &[PreHole],
    relief: &CornerRelief,
    side: &StartSide,
) -> Result<Toolpath, GenError> {
    pocket_seated_on(region, p, holes, relief, side, &LevelSeam::default())
}

/// [`pocket_started_on`] with each level's rings seated under the 2D
/// Offset's picks (#3325, `offset_picks`); an empty seam changes nothing.
pub(super) fn pocket_seated_on(
    region: &Region,
    p: &PocketParams,
    holes: &[PreHole],
    relief: &CornerRelief,
    side: &StartSide,
    seam: &LevelSeam,
) -> Result<Toolpath, GenError> {
    seated_opened(region, p, holes, relief, side, seam).map(|(path, _)| path)
}

/// [`pocket_started_on`] with the open centre area of a zone plan from
/// the air (`pocket_over_opened`): `Some` only where the plan leaves the
/// region past its open edge.
pub(super) fn pocket_started_opened(
    region: &Region,
    p: &PocketParams,
    holes: &[PreHole],
    relief: &CornerRelief,
    side: &StartSide,
) -> Result<(Toolpath, Option<Region>), GenError> {
    seated_opened(region, p, holes, relief, side, &LevelSeam::default())
}

fn seated_opened(
    region: &Region,
    p: &PocketParams,
    holes: &[PreHole],
    relief: &CornerRelief,
    side: &StartSide,
    seam: &LevelSeam,
) -> Result<(Toolpath, Option<Region>), GenError> {
    p.validate()?;
    relief.validate()?;
    if region.is_empty() {
        return Err(GenError::Empty("empty pocket region".into()));
    }
    let off = p.tool_diameter * 0.5 + p.stock_to_leave;
    let center = non_sliver_center(region, off)?;
    if center.is_empty() {
        // #6102: an Adaptive area open past the stock edge, narrower than
        // the tool, may still be planned by zones from the air: the
        // cutter stands past the stock edge, every edge inside the stock
        // stays a wall at r + leave. Else no legal tool position reaches
        // the material.
        let why = match narrow_from_air(region, p, relief, side)? {
            Ok((planned, open, reliefs)) => {
                return super::pocket_over::pocket_over_opened(region, &open, p, Vec::new(), false, &[], &reliefs, side, seam, Some((planned, open.clone())));
            }
            Err(why) => why,
        };
        return Err(narrower_than_tool(region, p, why.as_deref()));
    }
    let plan = plan_corner_reliefs(region, &center, off, relief)?;
    super::pocket_over::pocket_over_opened(region, &center, p, Vec::new(), false, holes, &plan.reliefs, side, seam, None)
}

/// The zone plan from the air of an Adaptive `region` under Outside whose
/// eroded centre is empty (#6102): the plan with its open centre area,
/// and its corner reliefs read on that area; or why there is none
/// (`None`: the area has no air side, or the plan is not Adaptive).
pub(super) type NarrowAir = (super::pocket_hsm::Planned, Region, Vec<super::corner_relief::ResolvedRelief>);

fn narrow_from_air(region: &Region, p: &PocketParams, relief: &CornerRelief, side: &StartSide) -> Result<Result<NarrowAir, Option<String>>, GenError> {
    if p.strategy != super::pocket::PocketStrategy::Adaptive {
        return Ok(Err(None));
    }
    narrow_seeded(region, p, relief, side, super::pocket_air_seat::AIR_SEEDED)
}

/// [`narrow_from_air`] for any Adaptive caller, its entry note's first
/// words `first`.
pub(super) fn narrow_seeded(region: &Region, p: &PocketParams, relief: &CornerRelief, side: &StartSide, first: &str) -> Result<Result<NarrowAir, Option<String>>, GenError> {
    Ok(match super::pocket_air_seat::air_seeded(region, p, side, first)? {
        Some(Ok((planned, open))) => {
            let off = p.tool_diameter * 0.5 + p.stock_to_leave;
            let plan = plan_corner_reliefs(region, &open, off, relief)?;
            Ok((planned, open, plan.reliefs))
        }
        Some(Err(why)) => Err(Some(why)),
        None => Err(None),
    })
}

/// The first words of the refusal of a pocket no legal tool position
/// reaches; callers that name the band of a stock margin match on them.
pub const NARROWER_THAN_TOOL: &str = "pocket is narrower than the tool";

/// The words that join why no plan from the air was made to that refusal.
pub(super) const NO_AIR_PLAN: &str = "; no plan from the air past the open edge: the plan ";

/// The refusal of a pocket no legal tool position reaches: the widest
/// piece of `region` (twice its largest inscribed radius) at the floor,
/// against the width the tool needs (its diameter and the stock left on
/// each wall); `air`: why the plan from the air was not made, where one
/// was tried.
pub(super) fn narrower_than_tool(region: &Region, p: &PocketParams, air: Option<&str>) -> GenError {
    let leave = p.stock_to_leave.max(0.0);
    let widest = match widest_piece(region, 0.5 * p.tool_diameter + leave) {
        Some(w) => format!("{w:.3} mm"),
        None => "not measured".to_owned(),
    };
    let needs = if leave > 0.0 {
        format!("the {:.3} mm the {:.3} mm tool needs with {leave:.3} mm left on each wall", p.tool_diameter + 2.0 * leave, p.tool_diameter)
    } else {
        format!("the {:.3} mm tool", p.tool_diameter)
    };
    let air = air.map(|why| format!("{NO_AIR_PLAN}{why}")).unwrap_or_default();
    GenError::Invalid(format!("{NARROWER_THAN_TOOL}: the widest piece at Z{:.3} is {widest}, narrower than {needs}{air}", p.bottom_z))
}

/// The width (mm) of the widest piece of `region`: twice the largest
/// inward offset that leaves any area, found by bisection up to `hi`
/// (the offset the caller already found empty). `None` where an offset
/// fails or a bound is not finite.
pub(super) fn widest_piece(region: &Region, hi: f64) -> Option<f64> {
    if !(hi.is_finite() && hi > 0.0) {
        return None;
    }
    let (mut lo, mut hi) = (0.0_f64, hi);
    for _ in 0..40 {
        if hi - lo < 1e-4 {
            break;
        }
        let mid = 0.5 * (lo + hi);
        if region.offset(-mid).ok()?.is_empty() {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    Some(2.0 * lo)
}
