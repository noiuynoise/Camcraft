//! The 3D Adaptive arm of generation: builds the one-level planner
//! parameters the Steered arm builds, resolves the stock outline (or the
//! declared stock contour) and the bodies the operation must not cut, and
//! hands them to the motion core (`machining3d::adaptive3d`). The core's
//! findings come back on the path as notes and are read back here as
//! advisory warnings, the way the Steered arm's stops are.
//! Provenance: our own design ("3D adaptive roughing design", phase 3).

use crate::cl::{TiltedFrame, Toolpath};
use crate::geo2d::{Point2, Region};
use crate::geometry::Triangle;
use crate::machining2d::{self, PocketParams, PocketStrategy};
use crate::machining3d::Entry3D;
use crate::verify::Warning;

use super::GenError;

/// The motion core of 3D Adaptive, as phases 1 and 2 define it. Until that
/// core is in this build, a stand-in with the same names and signature
/// refuses by name; swapping it in is the one `use` line below.
mod core {
    use super::{GenError, Point2, Region, Toolpath, Triangle};
    use crate::machining2d::{PocketParams, StartSide, SteerStop};

    /// Tool, allowance, planes, feeds, entry, load, links and tune in
    /// `level` (`level.stock_to_leave` is the radial allowance); the fine
    /// stepdown and the axial allowance beside it.
    #[allow(dead_code)]
    pub struct Adaptive3DParams {
        pub level: PocketParams,
        pub fine_stepdown: f64,
        pub axial_stock_to_leave: f64,
    }

    /// One pass of the run, in cut order.
    #[allow(dead_code)]
    pub struct PassReport {
        pub z: f64,
        pub slab_top: f64,
        pub fine: bool,
        pub stops: Vec<SteerStop>,
    }

    /// A lower cut that would have collided with stock an upper level left.
    pub struct CarriedDown {
        pub left_at_z: f64,
        pub at: Point2,
        pub hit_z: f64,
    }

    #[allow(dead_code)]
    pub struct Adaptive3DOut {
        pub path: Toolpath,
        pub air: bool,
        pub passes: Vec<PassReport>,
        pub skipped: usize,
        pub carried: Vec<CarriedDown>,
    }

    /// The stand-in: refuses by name, never a silent empty path.
    pub fn adaptive3d(
        _bodies: &[&[Triangle]],
        _boundary: &Region,
        _stock: &Region,
        _p: &Adaptive3DParams,
        _side: &StartSide,
        _centre_cut: bool,
    ) -> Result<Adaptive3DOut, GenError> {
        Err(GenError::Invalid("3D Adaptive: the 3D Adaptive motion core is not in this build yet".into()))
    }
}

use self::core::{Adaptive3DOut, Adaptive3DParams, CarriedDown, adaptive3d};

/// The note a carried-down piece leaves on the path, and its reader below.
const CARRIED_NOTE: &str = "adaptive3d carried:";

fn carried_note(c: &CarriedDown) -> String {
    format!("{CARRIED_NOTE} {:.4} {:.4} {:.4} {:.4}", c.left_at_z, c.at.x, c.at.y, c.hit_z)
}

/// Each carried-down piece as an advisory warning (`Adaptive3DCarriedDown`).
#[must_use]
pub fn carried_down(path: &Toolpath) -> Vec<Warning> {
    let at = path.moves.iter().position(|m| m.kind != crate::cl::MoveKind::Rapid).unwrap_or(0);
    path.notes
        .iter()
        .filter_map(|n| n.strip_prefix(CARRIED_NOTE))
        .filter_map(|rest| {
            let v: Vec<f64> = rest.split_whitespace().filter_map(|t| t.parse().ok()).filter(|v: &f64| v.is_finite()).collect();
            match v.as_slice() {
                [left, x, y, hit] => Some(Warning::Adaptive3DCarriedDown { at, left_z_mm: *left, x_mm: *x, y_mm: *y, hit_z_mm: *hit }),
                _ => None,
            }
        })
        .collect()
}

/// The fields of the job and of the kind the arm reads.
pub(super) struct Arm<'a> {
    pub d: f64,
    pub links: crate::links::Links,
    pub clearance_z: f64,
    pub retract_z: Option<f64>,
    pub top_z: f64,
    pub bottom_z: f64,
    pub stepover: f64,
    pub stock_to_leave: f64,
    pub axial_stock_to_leave: f64,
    pub stepdown: f64,
    pub fine_stepdown: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub climb: bool,
    pub entry: Entry3D,
    pub helix_radius: f64,
    pub optimal_load: f64,
    pub tune: crate::links::AdaptiveTune,
    pub pass_start: machining2d::PassStart,
    /// The stock outline, or the declared contour (the job swapped the
    /// stock facets for its prism), in the generator's frame.
    pub stock: Option<Region>,
    /// The operation's own part, when it is kept (a model source).
    pub own: Option<&'a [Triangle]>,
    /// The setup's kept parts and the neighbours, world frame.
    pub keep_parts: &'a [Triangle],
    pub neighbour_parts: &'a [Triangle],
    pub frame: Option<&'a TiltedFrame>,
}

/// The arm's body: returns the verified region and the finished path.
pub(super) fn run(a: Arm<'_>) -> Result<(Region, Toolpath), GenError> {
    if a.frame.is_some() {
        return Err(GenError::Invalid("3D Adaptive does not take a 3+2 index in this version".into()));
    }
    let mut lk = a.links;
    lk.tune = a.tune;
    let pp = PocketParams {
        links: lk,
        tool_diameter: a.d,
        stepover: a.stepover,
        stock_to_leave: a.stock_to_leave,
        clearance_z: a.clearance_z,
        retract_z: a.retract_z,
        top_z: a.top_z,
        bottom_z: a.bottom_z,
        stepdown: a.stepdown,
        feed: a.feed,
        plunge_feed: a.plunge_feed,
        climb: a.climb,
        strategy: PocketStrategy::Adaptive,
        entry: a.entry,
        helix_radius: a.helix_radius,
        optimal_load: a.optimal_load,
        blend_turns: false,
        blend_radius: None,
    };
    pp.validate()?;
    if let Some(why) = lk.tune.refusal().or_else(|| lk.tune.lift_refusal(pp.clearance_z - pp.top_z)).or_else(|| lk.tune.radius_refusal(0.5 * a.d)) {
        return Err(GenError::Invalid(format!("3D Adaptive: {why}")));
    }
    let stock = a
        .stock
        .filter(|s| !s.is_empty())
        .ok_or_else(|| GenError::Invalid("3D Adaptive: the setup has no stock outline to plan the levels from - set up stock, or pick a stock contour".into()))?;
    let bodies: Vec<&[Triangle]> = a.own.into_iter().chain([a.keep_parts, a.neighbour_parts]).filter(|b| !b.is_empty()).collect();
    if bodies.is_empty() {
        return Err(GenError::Invalid("3D Adaptive: there is no part to keep - it machines down to a model".into()));
    }
    let p = Adaptive3DParams { level: pp, fine_stepdown: a.fine_stepdown, axial_stock_to_leave: a.axial_stock_to_leave };
    let side = machining2d::StartSide { start: a.pass_start, stock: Some(stock.clone()), around_part: false };
    // The boundary is the stock outline in the first version; a geometry
    // filter narrows it later and nothing else here changes.
    let Adaptive3DOut { mut path, carried, .. } = adaptive3d(&bodies, &stock, &stock, &p, &side, lk.approach.center_cutting)?;
    // Plan A8 (F18): no cut of the finished path turns tighter than the
    // minimum asked.
    if let Some(why) = a.tune.min_radius.and_then(|rho| machining2d::min_radius_refusal(&path, rho)) {
        return Err(GenError::Invalid(format!("3D Adaptive: {why}")).with_ghost(&path));
    }
    // Plan A9 (F34): the links at the link feed, on the finished path.
    lk.tune.feed_links(&mut path, a.feed);
    super::predrilled_entry::say(&mut path, carried.iter().map(carried_note).collect());
    // The verify region is the stock outline: every level's part comes
    // from the mesh by depth (the kind verifies with the model in hand).
    Ok((stock, path))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_carried_down_note_reads_back_as_its_warning() {
        let mut p = Toolpath::default();
        p.notes.push(carried_note(&CarriedDown { left_at_z: 10.0, at: Point2::new(1.5, -2.25), hit_z: 7.5 }));
        p.notes.push("adaptive3d carried: junk".into());
        let got = carried_down(&p);
        assert_eq!(got.len(), 1);
        assert!(matches!(got[0], Warning::Adaptive3DCarriedDown { left_z_mm, x_mm, y_mm, hit_z_mm, .. }
            if left_z_mm == 10.0 && x_mm == 1.5 && y_mm == -2.25 && hit_z_mm == 7.5));
    }
}
