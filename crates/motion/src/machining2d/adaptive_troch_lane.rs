//! The single-lane helpers of 2D Adaptive's trochoidal method (#1509),
//! moved out of `adaptive_troch` (the 400-line law) and kept for its
//! targeted tests: the lane of a cutter-centre area (its straightened
//! medial line, Blum 1967 / Held 1991, and the loop band's half-width)
//! and the lane cut by the measured-engagement ladder (Otkur & Lazoglu
//! 2007; Rauch, Duc & Hascoet 2009). Ours, no vendor material.

use crate::cl::Toolpath;
use crate::geo2d::{Point2, Region};

use super::adaptive::{Spine, medial_spine, widest_point};
use super::adaptive_troch::{AdaptiveTrochParams, REST_MAX, REST_NOTE, SPINE_TOL, WALL_MARGIN, WHO, confined, rename, renamed};
use super::adaptive_troch_lanes::{clearance, narrow_err, rest_share, straightened, trochoid_params};
use super::face::GenError;
use super::pocket::PocketParams;
use super::trochoid_slot::{MIN_BAND_PER_D, plan_lane};

/// The lane of `center`: its straightened medial line and the loop
/// band's half-width, kept for targeted tests of `cut_lane`.
#[cfg_attr(not(test), allow(dead_code))]
pub(super) fn lane(region: &Region, center: &Region, p: &PocketParams) -> Result<(Vec<Point2>, f64), GenError> {
    let (d, r) = (p.tool_diameter, 0.5 * p.tool_diameter);
    let other = |why: &str| {
        GenError::Invalid(format!("{WHO}: {why} - the trochoidal method loops along one channel; use the Spiral method for this region"))
    };
    let Some((_, widest)) = widest_point(center) else {
        return Err(narrow_err(0.0, p));
    };
    if widest - WALL_MARGIN <= MIN_BAND_PER_D * d {
        return Err(narrow_err(widest, p));
    }
    let (pts, half) = match medial_spine(center)? {
        Ok((Spine::Open(pts), half)) => (pts, half),
        Ok((Spine::Closed(_), _)) => return Err(other("the region closes round an island")),
        Err(why) => return Err(other(&why)),
    };
    let chain = straightened(&pts, SPINE_TOL * half);
    let b = clearance(center, &chain) - WALL_MARGIN;
    let reach = if p.stock_to_leave > 0.0 { region.offset(-p.stock_to_leave)? } else { region.clone() };
    let swept = Region::sweep(std::slice::from_ref(&chain), r + b)?;
    let rest = rest_share(&reach, &swept);
    if rest > REST_MAX {
        return Err(other(&format!(
            "loops along its medial line would leave {:.0} % of the region standing (at most {:.0} %)",
            rest * 100.0,
            REST_MAX * 100.0
        )));
    }
    Ok((chain, b))
}

/// The lane cut: loops of band half-width `b` along `chain`, planned by
/// the measured-engagement ladder, then held to `center` move by move.
#[cfg_attr(not(test), allow(dead_code))]
pub(super) fn cut_lane(center: &Region, chain: &[Point2], b: f64, p: &PocketParams, t: &AdaptiveTrochParams) -> Result<Toolpath, GenError> {
    let r = 0.5 * p.tool_diameter;
    let tp = trochoid_params(b, p, t);
    let mut path = plan_lane(chain, &tp, true).map_err(renamed)?.path;
    if let Some(at) = confined(&path, center)? {
        return Err(GenError::invalid_at(
            format!("{WHO}: a loop at ({:.3}, {:.3}) would leave the region - nothing is cut", at.x, at.y),
            at,
        )
        .with_ghost(&path));
    }
    for n in &mut path.notes {
        *n = rename(n);
    }
    let reach = center.offset(r)?;
    let b_used = t.loop_width.map_or(b, |w| (0.5 * w).min(b));
    let rest = rest_share(&reach, &Region::sweep(&[chain.to_vec()], r + b_used)?);
    if rest > REST_NOTE {
        path.notes.push(format!(
            "{WHO}: about {:.1} mm2 ({:.0} %) of the region is outside the loops' reach (its corners and wider parts) - a following operation must clear it",
            rest * reach.area(),
            rest * 100.0
        ));
    }
    if p.entry != crate::entry::Entry3D::Helix {
        path.notes.push(format!("{WHO}: the loops enter by their own bore helix at the lane's start - the Entry setting is not read"));
    }
    Ok(path)
}
