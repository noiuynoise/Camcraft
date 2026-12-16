//! The 3D Adaptive loop: every pass of the schedule is one call of the
//! Steered 2D Adaptive planner on a one-level job, with the area and the
//! stock this module's geometry gives it; the passes are joined with a
//! rapid link at the clearance plane.
//!
//! Provenance: our own design (the 3D adaptive roughing design, recorded in
//! docs/decisions/adaptive3d-motion-core.md). No vendor material consulted.

use crate::cl::Toolpath;
use crate::geo2d::{Point2, Region};
use crate::geometry::Triangle;
use crate::machining2d::{adaptive_op_steered, GenError, PocketParams, StartSide, SteerStop, SteeredOut};

use super::join::append;
use super::levels::schedule;
use super::region::{area_at, components, keep_out, stock_with_part};
use super::stock::{band_worth_cutting, carried, cleared, reachable, BAND_FLOOR_MM2};
use super::untangle::untangle;

/// How many times a fine pass that stopped short is planned again on the
/// stock it left.
pub const FINE_RETRIES: usize = 2;

/// A stop that leaves reachable stock (a straight vertical lead does not).
fn stopped_short(s: &SteerStop) -> bool {
    !matches!(s, SteerStop::LeadStraight { .. })
}

/// The parameters of a 3D Adaptive job.
#[derive(Clone, Copy, Debug)]
pub struct Adaptive3DParams {
    /// The Steered 2D Adaptive parameters every pass is planned with. Its
    /// `top_z`, `bottom_z` and `stepdown` are the coarse ladder; its
    /// `stock_to_leave` is the radial allowance (walls).
    pub level: PocketParams,
    /// The fine step of the levels that climb each slab; 0, or one at or
    /// over the coarse step, turns them off.
    pub fine_stepdown: f64,
    /// The axial allowance (floors): the keep-out is read this much under
    /// each cut plane.
    pub axial_stock_to_leave: f64,
}

/// What one posted pass was.
#[derive(Clone, Debug, PartialEq)]
pub struct PassReport {
    pub z: f64,
    pub slab_top: f64,
    pub fine: bool,
    /// Why the planner stopped short on this pass, if it did.
    pub stops: Vec<SteerStop>,
}

/// A lower level whose area met stock an upper coarse level left standing
/// (it would have collided): the lower level was held off that column.
#[derive(Clone, Debug, PartialEq)]
pub struct CarriedDown {
    /// The coarse level that left the piece.
    pub left_at_z: f64,
    /// About where the piece is (the middle of its box where it met the area).
    pub at: Point2,
    /// The lower level that was held off it.
    pub hit_z: f64,
}

/// The joined path and its account.
#[derive(Clone, Debug)]
pub struct Adaptive3DOut {
    pub path: Toolpath,
    /// Every pass found its way in from air.
    pub air: bool,
    /// The posted passes, in cut order.
    pub passes: Vec<PassReport>,
    /// Fine levels with no band worth cutting, not planned.
    pub skipped: usize,
    /// Lower levels held off stock an upper level left (each one is an
    /// advisory warning for the app).
    pub carried: Vec<CarriedDown>,
}

/// The planner one pass calls: (area, one-level params, stock) to a path.
pub type Planner<'a> = dyn FnMut(&Region, &PocketParams, &Region) -> Result<SteeredOut, GenError> + 'a;

/// 3D Adaptive with the Steered 2D Adaptive planner. `bodies` are every
/// mesh the job must not cut (the part, kept and neighbour parts);
/// `boundary` is the region the operation may machine (the stock outline
/// in the first version); `stock` is the stock outline or the declared
/// contour. `side` and `centre_cut` go to every pass as the Steered op
/// takes them (each pass's stock is its own).
pub fn adaptive3d(
    bodies: &[&[Triangle]],
    boundary: &Region,
    stock: &Region,
    p: &Adaptive3DParams,
    side: &StartSide,
    centre_cut: bool,
) -> Result<Adaptive3DOut, GenError> {
    let mut plan = |area: &Region, pp: &PocketParams, s: &Region| {
        let side = StartSide { start: side.start, stock: Some(s.clone()), around_part: side.around_part };
        adaptive_op_steered(area, pp, &side, s, centre_cut)
    };
    adaptive3d_with(bodies, boundary, stock, p, &mut plan)
}

fn refuse(why: impl std::fmt::Display) -> GenError {
    GenError::Invalid(format!("3D adaptive: {why}"))
}

/// [`adaptive3d`] with the planner as a parameter (tests bind a cheap
/// stand-in; a Spiral method could bind `adaptive_op_spiral`).
///
/// Per pass: the keep-out at its plane (every body, read the axial
/// allowance low, plus what upper coarse levels left), the area (boundary
/// minus keep-out), and the stock: the outline for a coarse pass, the
/// outline minus what the passes below it in the slab swept for a fine
/// pass, united with the keep-out either way. A fine pass whose band is
/// not worth cutting is skipped; one the planner refuses is dropped with a
/// note. A coarse pass the planner refuses fails the job with its Z.
/// Cancel is checked between passes; a cancel returns no path.
pub fn adaptive3d_with(
    bodies: &[&[Triangle]],
    boundary: &Region,
    stock: &Region,
    p: &Adaptive3DParams,
    plan: &mut Planner<'_>,
) -> Result<Adaptive3DOut, GenError> {
    let lv = &p.level;
    if stock.is_empty() {
        return Err(refuse("no stock outline"));
    }
    if boundary.is_empty() {
        return Err(refuse("the area to machine is empty"));
    }
    let r = 0.5 * lv.tool_diameter;
    if !(r.is_finite() && r > 0.0) {
        return Err(refuse(format!("the tool diameter is {} mm", lv.tool_diameter)));
    }
    let leave = lv.stock_to_leave;
    if !(leave.is_finite() && leave >= 0.0) {
        return Err(refuse(format!("the radial stock to leave is {leave} mm; it must be 0 or more")));
    }
    if !lv.clearance_z.is_finite() {
        return Err(refuse("the clearance plane is not finite"));
    }
    let passes = schedule(lv.top_z, lv.bottom_z, lv.stepdown, p.fine_stepdown)?;
    crate::progress::expect(passes.len());

    let mut path = Toolpath::new(Vec::new());
    let mut air = true;
    let mut reports = Vec::new();
    let mut skipped = 0usize;
    let mut replans = 0usize;
    let (mut trimmed, mut dropped_runs) = (0usize, 0usize);
    let mut dropped: Vec<String> = Vec::new();
    let mut hits = Vec::new();
    // Pieces an upper coarse level should have cut and did not, with its Z.
    let mut left: Vec<(Region, f64)> = Vec::new();
    // What the passes of this slab swept so far.
    let mut slab = Region::empty();

    for pass in passes {
        crate::cancel::check()?;
        let z = pass.z;
        if !pass.fine {
            slab = Region::empty();
        }
        let plain = keep_out(bodies, z, p.axial_stock_to_leave)?;
        let mut keep = plain.clone();
        let open = area_at(boundary, &plain)?;
        for (piece, at_z) in left.iter().filter(|(_, at_z)| *at_z > z) {
            let met = open.intersect(piece)?;
            if met.area() >= BAND_FLOOR_MM2 {
                let at = met.bounds().map_or(Point2::new(0.0, 0.0), |(a, b)| Point2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y)));
                hits.push(CarriedDown { left_at_z: *at_z, at, hit_z: z });
            }
            keep = keep.union(piece)?;
        }
        let area = area_at(boundary, &keep)?;
        let base = if pass.fine && !slab.is_empty() { stock.difference(&slab)? } else { stock.clone() };
        let given = stock_with_part(&base, &keep)?;

        if pass.fine {
            if !band_worth_cutting(&area, &given, r, leave)? {
                skipped += 1;
                continue;
            }
        } else if area.intersect(&given)?.area() < BAND_FLOOR_MM2 {
            dropped.push(format!("3D adaptive: the coarse level at Z {z:.3} has no stock to remove"));
            continue;
        }

        let mut pp = PocketParams { top_z: pass.slab_top, bottom_z: z, ..*lv };
        // The slab top is the material top of a one-level pass: a stock top
        // above it would make the slab top a level of its own (#2004) and
        // recut the level above under every lower pass.
        pp.links.approach.stock_top = None;
        let out = match plan(&area, &pp, &given) {
            Ok(out) => out,
            Err(GenError::Cancelled) => return Err(GenError::Cancelled),
            Err(e) if pass.fine => {
                dropped.push(format!("3D adaptive: the fine level at Z {z:.3} was dropped: {e}"));
                continue;
            }
            // A coarse level the planner refuses whole is planned piece by
            // piece; a piece it refuses too is left standing, and the
            // carry-down below keeps the lower levels off it.
            Err(e) => match by_pieces(&area, &pp, &given, r, leave, lv.clearance_z, plan)? {
                Some((out, refused)) => {
                    dropped.push(format!(
                        "3D adaptive: the coarse level at Z {z:.3} was planned piece by piece ({e}); {refused} piece(s) the planner refused too are left standing"
                    ));
                    out
                }
                None => return Err(refuse(format!("the coarse level at Z {z:.3}: {e}"))),
            },
        };
        let (mut cut, in_air) = out.path;
        let mut stops = out.stops;
        air &= in_air;
        let mut swept = cleared(&cut, z, r)?;
        // A fine pass that stopped short is planned again on what it left:
        // the planner starts afresh on a thin band where its first plan ran
        // out of starts. The stock stays read from the posted moves.
        let mut tries = 0;
        while pass.fine && tries < FINE_RETRIES && stops.iter().any(stopped_short) {
            let rest = stock_with_part(&base.difference(&swept)?, &keep)?;
            if !band_worth_cutting(&area, &rest, r, leave)? {
                break;
            }
            tries += 1;
            replans += 1;
            match plan(&area, &pp, &rest) {
                Ok(again) => {
                    let (more, more_air) = again.path;
                    // The replan does not know the walks already cut here:
                    // keep its runs clear of them (no crossing at a shared
                    // depth).
                    let (more, done) = untangle(&cut, more, z, pass.slab_top, lv.clearance_z, Some(lv.plunge_feed));
                    trimmed += done.trimmed;
                    dropped_runs += done.dropped;
                    air &= more_air;
                    swept = swept.union(&cleared(&more, z, r)?)?;
                    cut = append(cut, more, lv.clearance_z);
                    stops = again.stops;
                }
                Err(GenError::Cancelled) => return Err(GenError::Cancelled),
                Err(_) => break,
            }
        }
        if !pass.fine {
            let piece = carried(&area, &given, &swept, r, leave)?;
            if !piece.is_empty() {
                left.push((piece, z));
            }
        }
        slab = if slab.is_empty() { swept } else { slab.union(&swept)? };
        reports.push(PassReport { z, slab_top: pass.slab_top, fine: pass.fine, stops });
        path = append(path, cut, lv.clearance_z);
    }

    if reports.is_empty() {
        return Err(GenError::Empty("3D adaptive: no level has stock to remove".into()));
    }
    path.notes.extend(dropped);
    if replans > 0 {
        path.notes.push(format!("3D adaptive: fine passes that stopped short were planned again on what they left ({replans} more plan(s))"));
    }
    if trimmed + dropped_runs > 0 {
        path.notes.push(format!(
            "3D adaptive: {trimmed} replanned run(s) were cut from after their last crossing with a walk already cut at the level, and {dropped_runs} dropped"
        ));
    }
    if skipped > 0 {
        path.notes.push(format!("3D adaptive: {skipped} fine level(s) had no band worth cutting (a vertical wall) and were skipped"));
    }
    if !path.all_finite() {
        return Err(refuse("the path left the finite horizon"));
    }
    Ok(Adaptive3DOut { path, air, passes: reports, skipped, carried: hits })
}

/// A coarse level planned one connected piece of its reachable stock at a
/// time, each in the level's area within a tool diameter of the piece, the
/// pieces joined at `link_z`. `None` when there is one piece or none (the
/// whole-level refusal stands) or when no piece could be planned; else the
/// joined plan and how many pieces the planner refused.
fn by_pieces(
    area: &Region,
    pp: &PocketParams,
    given: &Region,
    r: f64,
    leave: f64,
    link_z: f64,
    plan: &mut Planner<'_>,
) -> Result<Option<(SteeredOut, usize)>, GenError> {
    let pieces: Vec<Region> = components(&reachable(area, given, r, leave)?)?.into_iter().filter(|c| c.area() >= BAND_FLOOR_MM2).collect();
    if pieces.len() < 2 {
        return Ok(None);
    }
    let mut joined: Option<SteeredOut> = None;
    let mut refused = 0usize;
    for piece in pieces {
        crate::cancel::check()?;
        let sub = area.intersect(&piece.offset(2.0 * r)?)?;
        match plan(&sub, pp, given) {
            Ok(out) => {
                joined = Some(match joined {
                    None => out,
                    Some(mut j) => {
                        let (path, in_air) = out.path;
                        j.path = (append(j.path.0, path, link_z), j.path.1 && in_air);
                        j.stops.extend(out.stops);
                        j
                    }
                });
            }
            Err(GenError::Cancelled) => return Err(GenError::Cancelled),
            Err(_) => refused += 1,
        }
    }
    Ok(joined.map(|j| (j, refused)))
}
