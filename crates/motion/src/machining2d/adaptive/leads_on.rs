//! The leads' own stock (`leads`): the level before its first pass, read
//! as the planners read theirs - the material the tool can reach on the
//! stock, air past the outline, the part a wall. Ours.

use crate::geo2d::{Loop, Point2, Region};
use crate::load::deg_at_rim;

use super::leads::{LeadAsk, Led, Plan, led};
use super::lift_link::Return;
use super::raster::Raster;
use super::{BITE_LOAD, GRID_PER_D, GenError};

/// The plan `walks`, `joins` in the legal centres `center` with the leads
/// `a`: cut by a tool of radius `r` on `stock` (`None`: material
/// everywhere), no lead over `load` (ae/D), its returns at
/// least `lift` over the floor. `orbit`, `column`: as
/// [`Plan`]'s.
#[allow(clippy::too_many_arguments)] // a plan, its area and stock, and what its leads are read with
pub(crate) fn lead_plan(
    walks: &[Vec<Point2>],
    joins: &[Option<Return>],
    center: &Region,
    stock: Option<&Region>,
    (r, load, lift): (f64, f64, f64),
    climb: bool,
    orbit: Option<(Point2, f64)>,
    column: &dyn Fn(Point2, Point2) -> bool,
    a: &LeadAsk,
) -> Result<Led, GenError> {
    let reach = center.offset(r)?;
    let mat = stock.map_or_else(|| Ok(reach.clone()), |s| reach.intersect(s))?;
    let (Some((lo, hi)), Some((mlo, mhi))) = (reach.bounds(), mat.bounds()) else {
        return Err(GenError::Empty("nothing to lead into".into()));
    };
    let d = 2.0 * r;
    // The grid covers every legal disc and its rim.
    let pad = (mlo.x - lo.x).max(mlo.y - lo.y).max(hi.x - mhi.x).max(hi.y - mhi.y).max(0.0) + d;
    let mut ras = Raster::from_region(&mat, d / GRID_PER_D, pad)?;
    if let Some(s) = stock {
        let m = pad + d;
        let pts = vec![Point2::new(mlo.x - m, mlo.y - m), Point2::new(mhi.x + m, mlo.y - m), Point2::new(mhi.x + m, mhi.y + m), Point2::new(mlo.x - m, mhi.y + m)];
        ras.open_air(&Region::new(vec![Loop::new(pts)?])?.difference(s)?);
    }
    let rim = crate::quality::rim_for(d, ras.h);
    let plan = Plan {
        walks,
        joins,
        legal: center,
        ras: &ras,
        climb,
        r,
        rim,
        step: r / 10.0,
        bound: deg_at_rim(load, d, rim),
        bite: deg_at_rim(BITE_LOAD, d, rim),
        // A larger arc is no lead to the verifier's crossing law.
        over_cut: [a.on, a.off].iter().flatten().filter_map(|s| s.arc).all(|l| l.radius <= crate::verify::LEAD_OVER_CUT_PER_D * d),
        trim: true,
        lift,
        stock,
        orbit,
        column: Some(column),
    };
    let with = led(&plan, a);
    // No walk is cut back where another one then reads more than the plan
    // without leads does, past the load.
    let mut bare = ras.clone();
    let planned = walks.iter().map(|w| bare.walk(w, r, rim, plan.step).0).fold(plan.bound, f64::max);
    Ok(if with.worst.0 > planned { led(&Plan { trim: false, ..plan }, a) } else { with })
}
