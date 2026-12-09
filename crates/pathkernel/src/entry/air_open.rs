//! The entry from the air onto loops that start at an open edge (#6102,
//! slice A of #1587): the tool goes down in the air outside the stock -
//! its disc clear of the stock by the gap of [`crate::region_air`] - and
//! joins the first loop with one arc, tangent to the loop at its start, so
//! the cut has no corner where the lead meets it. The arc is a lead in the
//! plane at the depth of the cut and stays in the air side's centre area;
//! the descent is proved in air ([`Proof::InAir`]) and the whole entry is
//! built through the single gate [`Entry::led`]. Where no arc fits, the
//! caller keeps its own entry and names why.
//!
//! Provenance: the tangential arc lead-in of general machining practice
//! (RS-274 / ISO 6983 G17 G2/G3), entered from outside the stock as public
//! machining handbooks describe it; the tangent join of the approach and
//! the first loop as Waszczuk et al. 2019 (ASTRJ 13(3)) advise it; our own
//! design.

use super::air::arc_onto;
use super::proof::{Area, Entry, Lead, Proof};
use super::room::{ROOM_TOL, geo, unit};
use super::{EntryChoice, EntryKind};
use crate::frame::{PlanePoint, ToolShape};
use crate::region_air::AirSide;
use crate::verdict::Refusal;
use crate::{Point2, finite};

/// Reason (for a caller's note or fallback): no tangent arc from a place in
/// the air reaches the start of the first loop inside the centre area.
pub const NO_AIR_LEAD: &str = "no tangent arc from a descent in the air reaches the first loop inside the area";

/// The radii tried for the arc: the asked one, then halving.
const RADIUS_TRIES: usize = 6;
/// The sweep of the arc (radians): a quarter turn.
const SWEEP: f64 = std::f64::consts::FRAC_PI_2;

/// A checked entry from the air with its arc lead: the entry, and the
/// centre and the sense of the arc, so that a caller can post it as one
/// circular move.
#[derive(Clone, Debug, PartialEq)]
pub struct OpenLead {
    entry: Entry,
    center: Point2,
    ccw: bool,
    radius: f64,
}

impl OpenLead {
    /// The checked entry: the approach above the descent, the descent in
    /// air, and the arc lead onto the first loop.
    #[must_use]
    pub fn entry(&self) -> &Entry {
        &self.entry
    }
    /// The place of the descent.
    #[must_use]
    pub fn descent(&self) -> Option<Point2> {
        self.entry.descent().last().map(PlanePoint::at)
    }
    /// The points of the arc lead, the descent first, the loop start last.
    #[must_use]
    pub fn points(&self) -> Vec<Point2> {
        self.entry.lead().map_or_else(Vec::new, |l| l.pts().iter().map(PlanePoint::at).collect())
    }
    /// The centre of the arc lead.
    #[must_use]
    pub fn center(&self) -> Point2 {
        self.center
    }
    /// True when the arc lead turns counter-clockwise.
    #[must_use]
    pub fn ccw(&self) -> bool {
        self.ccw
    }
    /// The radius of the arc lead.
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.radius
    }
}

/// The entry from the air onto a cut that starts at `onto` with the unit
/// direction `tangent`: a quarter-turn arc of `radius` (or a smaller one,
/// halving) that ends at `onto` tangent to the cut, turning either way,
/// whose start is a descent clear of the stock ([`AirSide::clear`]) and
/// whose points stay in the centre area (grown by [`ROOM_TOL`]). `z` is the
/// depth of the cut and `above` the height of the approach, in the
/// caller's frame; `tool` is the cutter; `tol` the chord tolerance.
///
/// `Ok(None)`: no such arc ([`NO_AIR_LEAD`]).
pub fn open_lead(air: &AirSide, onto: Point2, tangent: Point2, radius: f64, (z, above): (f64, f64), tool: ToolShape, tol: f64) -> Result<Option<OpenLead>, Refusal> {
    let bad = || Refusal::new(crate::Stage::Entry, super::BAD_CHOICE);
    if !finite(&[onto.x, onto.y, radius, z, above, tol]) || radius <= 0.0 || tol <= 0.0 {
        return Err(bad());
    }
    let u = unit(tangent).ok_or_else(bad)?;
    let room = Area::new(geo(air.center().offset(ROOM_TOL))?)?;
    let zone = Area::new(air.zone().clone())?;
    let choice = EntryChoice::new(EntryKind::ArcLead, 0.0, Vec::new())?;
    let mut rad = radius;
    for _ in 0..RADIUS_TRIES {
        for ccw in [true, false] {
            let (a, c, pts) = arc_onto(onto, u, rad, SWEEP, ccw, tol)?;
            if !air.clear(a) {
                continue;
            }
            let Ok(depth) = pts.iter().map(|q| PlanePoint::new(*q, z)).collect::<Result<Vec<_>, _>>() else { continue };
            let Ok(lead) = Lead::new(depth, &room) else { continue };
            let (approach, descent) = (vec![PlanePoint::new(a, above)?], vec![PlanePoint::new(a, z)?]);
            if let Ok(entry) = Entry::led(EntryKind::ArcLead, approach, descent, Some(lead), Proof::InAir(zone.clone()), &choice, tool) {
                return Ok(Some(OpenLead { entry, center: c, ccw, radius: rad }));
            }
        }
        rad *= 0.5;
    }
    Ok(None)
}

#[cfg(test)]
#[path = "air_open_tests.rs"]
mod tests;
