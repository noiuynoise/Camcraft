//! The open-edge entry of 2D Adaptive's trochoidal method under "Pass
//! starts at" Outside (#6102, slice A of #1587): a thin adapter between
//! the old lane planner and the path kernel. The kernel decides - the air
//! side (`region_air`), the entry loops from the air onto a lane's start
//! (`load::open_loops`), their read against the stock edge
//! (`load::entry_load`) and the tangent arc from a descent in air
//! (`entry::open_lead`). This maps each lane's layout onto those calls,
//! names every lane that keeps its bore helix and why, and posts what the
//! kernel gives with the lane's own loop emitter. It goes away when the
//! kernel plans 2D Adaptive (#4895).
//! Provenance: our own design (`docs/decisions/6102-open-edge-air-entry.md`).

use crate::cl::{MoveKind, PathBuilder, lattice};
use crate::geo2d::{Point2, Region};
use crate::geometry::Point3;
use camcraft_pathkernel::ToolShape;
use camcraft_pathkernel::entry::{NO_AIR_LEAD, OpenLead, open_lead};
use camcraft_pathkernel::load::{LoopShape, entry_load, open_loops};
use camcraft_pathkernel::region_air::{AIR_GAP, AirSide};

use super::adaptive_troch::AdaptiveTrochParams;
use super::face::GenError;
use super::kernel_air::air_side_of;
use super::pass_start::{PassStart, StartSide};
use super::pocket::PocketParams;
use super::trochoid_level::emit_pieces;
use super::trochoid_loops::{El, Layout, Piece};
use super::trochoid_slot::LaneLayout;

const WHO: &str = "2D Adaptive (Trochoidal)";

/// The note of an Outside start with "Do not touch" items: the keep-out
/// planner keeps the bores (the air side is not read against a keep-out).
pub const TROCHOIDAL_AVOID_OUTSIDE_NOTE: &str =
    "2D Adaptive (Trochoidal): Pass starts at Outside - the entry from the air is not planned with \"Do not touch\" items, so each lane enters by its own bore helix";

/// The chord tolerance (mm) of the arc lead's proof.
const LEAD_TOL: f64 = 0.01;

/// One lane entered from the air: the kernel's arc lead, the entry loops
/// as the planner's pieces, the run they walk from the air onto the
/// lane's start, and the peak engagement they read (degrees).
pub(super) struct AirLane {
    lead: OpenLead,
    descent: Point2,
    pieces: Vec<Piece>,
    from: Point2,
    to: Point2,
    b: f64,
    peak_deg: f64,
}

/// The open-edge plan of one area: the air side, the entry of each lane
/// (`None`: its own bore helix) and why a lane keeps its bore.
#[derive(Default)]
pub(super) struct OpenEdge {
    air: Option<AirSide>,
    lanes: Vec<Option<AirLane>>,
    why: Vec<String>,
    asked: bool,
}

/// The widest loop band of any lane, in tool radii (the fast path's).
const MAX_BAND_PER_R: f64 = 2.2;

/// `chain` from its end nearer the air side `air` (an open lane is
/// entered at its start): reversed when its last point is nearer.
pub(super) fn toward_air(mut chain: Vec<Point2>, air: Option<&AirSide>) -> Vec<Point2> {
    let Some(air) = air else {
        return chain;
    };
    let far = |q: &Point2| if air.descend().contains(*q) { 0.0 } else { super::adaptive::boundary_dist(air.descend(), *q) };
    if let (Some(a), Some(b)) = (chain.first(), chain.last())
        && far(b) < far(a)
    {
        chain.reverse();
    }
    chain
}

/// The contact angle (degrees) of the radial engagement `ae` (ae/D).
fn degrees(ae: f64) -> f64 {
    (1.0 - 2.0 * ae.clamp(0.0, 1.0)).clamp(-1.0, 1.0).acos().to_degrees()
}

/// The lane's own run direction at its start, from the bore's wall axis
/// (the entry is on the wall `v = -b`, the point opposite on `v = b`).
fn run_dir(lay: &Layout) -> Option<Point2> {
    let (nx, ny) = (lay.opposite.x - lay.entry.x, lay.opposite.y - lay.entry.y);
    let len = nx.hypot(ny);
    if !(len.is_finite() && len > 1e-9) {
        return None;
    }
    let (nx, ny) = (nx / len, ny / len);
    Some(if lay.ccw { Point2::new(ny, -nx) } else { Point2::new(-ny, nx) })
}

impl OpenEdge {
    /// The air side of the pocket area `region` under `side`, before its
    /// lanes are planned (they start at the end nearer the air,
    /// [`toward_air`]). Only Outside asks for it; Auto and Inside get the
    /// empty plan, every Outside the kernel cannot read a named one.
    pub(super) fn side(region: &Region, side: &StartSide, p: &PocketParams) -> Result<Self, GenError> {
        if side.start != PassStart::Outside {
            return Ok(Self::default());
        }
        let mut out = Self { asked: true, ..Self::default() };
        let whole = |why: &str| format!("{WHO}: Pass starts at Outside - {why}, so each lane enters by its own bore helix");
        if side.around_part {
            out.why.push(whole("the area surrounds the part (the band of an Outside start has no open edge of its own)"));
            return Ok(out);
        }
        if side.stock.as_ref().is_none_or(Region::is_empty) {
            out.why.push(whole("no stock outline is known here"));
            return Ok(out);
        }
        let r = 0.5 * p.tool_diameter;
        // The reach of the widest loop any lane lays (a band of at most
        // MAX_BAND_PER_R tool radii, its circle 10 deg wider): the loop
        // disc of the first entry loop has room in the air.
        let rho = MAX_BAND_PER_R * r / super::trochoid_loops::END_DEG.to_radians().cos();
        let reach = 2.0 * r + p.stock_to_leave + AIR_GAP + 2.0 * rho + r;
        out.air = air_side_of(region, side, &Region::empty(), r, p.stock_to_leave, reach)?;
        if out.air.is_none() {
            out.why.push(whole("the area has no open edge past the stock outline"));
        }
        Ok(out)
    }

    /// The air side, when the area has one.
    pub(super) fn air(&self) -> Option<&AirSide> {
        self.air.as_ref()
    }

    /// The open-edge entries of the lanes `layouts` of the pocket area
    /// `region`: each lane that the kernel can enter from the air gets
    /// one; every other keeps its bore, said by name.
    pub(super) fn plan(mut self, region: &Region, layouts: &[LaneLayout], p: &PocketParams, t: &AdaptiveTrochParams) -> Result<Self, GenError> {
        self.lanes = layouts.iter().map(|_| None).collect();
        let Some(air) = self.air.take() else {
            return Ok(self);
        };
        let mut out = self;
        let r = 0.5 * p.tool_diameter;
        let tool = ToolShape::disc(r, 0.0, false, (p.top_z - p.bottom_z).max(r)).map_err(|e| GenError::Invalid(format!("{WHO}: {e}")))?;
        let kernel = |e: camcraft_pathkernel::Refusal| GenError::Invalid(format!("{WHO}: open-edge entry: {e}"));
        for (li, lane) in layouts.iter().enumerate() {
            let keep = |why: &str| format!("{WHO}: lane {} keeps its bore helix - {why}", li + 1);
            let lay = &lane.lay;
            let Some(dir) = run_dir(lay).filter(|_| !lane.closed) else {
                out.why.push(keep("it runs round a closed spine, which has no end at the open edge"));
                continue;
            };
            let shape = LoopShape { b: lay.b, rho: lay.rho, fillet: lane.tp.smoothing, spacing: lay.spacing, ccw: lay.ccw };
            let loops = match open_loops(&air, lay.c0, dir, shape).map_err(kernel)? {
                Ok(l) => l,
                Err(why) => {
                    out.why.push(keep(why));
                    continue;
                }
            };
            let Some((first, tangent)) = loops.loops.first().and_then(|f| f.tangent().map(|t| (f, t))) else {
                out.why.push(keep(NO_AIR_LEAD));
                continue;
            };
            let lead = open_lead(&air, first.start, tangent, lay.b, (p.bottom_z, p.clearance_z), tool, LEAD_TOL).map_err(kernel)?;
            let Some((lead, descent)) = lead.and_then(|l| l.descent().map(|d| (l, d))) else {
                out.why.push(keep(NO_AIR_LEAD));
                continue;
            };
            let (ae, at) = entry_load(&air, region, &lead.points(), &loops.loops).map_err(kernel)?;
            let peak_deg = degrees(ae);
            if peak_deg > t.max_engagement {
                out.why.push(keep(&format!(
                    "its entry loops from the air read {peak_deg:.1} deg at ({:.3}, {:.3}), over the {:.1} deg limit",
                    at.x, at.y, t.max_engagement
                )));
                continue;
            }
            let pieces = loops
                .loops
                .iter()
                .map(|l| Piece { start: l.start, cut: l.cut.iter().map(|a| El::Arc { center: a.center, to: a.to, ccw: a.ccw }).collect() })
                .collect();
            if let Some(slot) = out.lanes.get_mut(li) {
                *slot = Some(AirLane { lead, descent, pieces, from: loops.from, to: lay.c0, b: lay.b, peak_deg });
            }
        }
        out.air = Some(air);
        Ok(out)
    }

    /// True when a lane enters from the air.
    pub(super) fn any(&self) -> bool {
        self.lanes.iter().any(Option::is_some)
    }

    /// The same plan with every lane on its bore, and the refusal `e` of
    /// the path with the air entries named as the reason.
    pub(super) fn dropped(&self, e: &GenError) -> Self {
        let mut why = self.why.clone();
        why.push(format!("{WHO}: the entry from the air is dropped and each lane enters by its own bore helix - the path with it was refused: {e}"));
        Self { air: None, lanes: self.lanes.iter().map(|_| None).collect(), why, asked: self.asked }
    }

    /// How the loops enter, for the note that the Entry setting is not read.
    pub(super) fn entry_words(&self) -> &'static str {
        match (self.any(), self.lanes.iter().all(Option::is_some)) {
            (true, true) => "from the air at the open edge by a tangent arc",
            (true, false) => "from the air at the open edge where a lane reaches it, else by their own bore helix at the lane's start",
            _ => "by their own bore helix at the lane's start",
        }
    }

    /// Where lane `li` is entered from above: its descent in air, or its
    /// bore's start.
    pub(super) fn start(&self, li: usize, lay: &LaneLayout) -> Point2 {
        self.lanes.get(li).and_then(Option::as_ref).map_or(lay.entry, |a| a.descent)
    }

    /// `used` (the lanes' tool-centre area) and `cleared` (what they cut)
    /// with the runs of the entry loops, so that the clean-up plans round
    /// them.
    pub(super) fn grown(&self, used: &Region, cleared: &Region, r: f64) -> Result<(Region, Region), GenError> {
        let (mut u, mut c) = (used.clone(), cleared.clone());
        // A lane that starts in the air has no run: its own sweep holds it.
        for a in self.lanes.iter().flatten().filter(|a| (a.to.x - a.from.x).hypot(a.to.y - a.from.y) > 1e-6) {
            let run = vec![a.from, a.to];
            u = u.union(&Region::sweep(std::slice::from_ref(&run), a.b)?)?;
            c = c.union(&Region::sweep(&[run], a.b + r)?)?;
        }
        Ok((u, c))
    }

    /// The area every cutting move stays in: the pocket's centre area, and
    /// the air side's where a lane enters from the air.
    pub(super) fn check_area(&self, center: &Region) -> Result<Region, GenError> {
        match &self.air {
            Some(air) if self.any() => Ok(center.union(air.center())?),
            _ => Ok(center.clone()),
        }
    }

    /// Post lane `li` at `z` from the air, the tool standing above its
    /// descent at `from`: down in the air, the tangent arc onto the first
    /// entry loop, the entry loops, then the lane's own loops. `false`
    /// when the lane has no air entry (the caller bores it).
    pub(super) fn emit(&self, b: &mut PathBuilder, li: usize, lane: &LaneLayout, z: f64) -> bool {
        let Some(a) = self.lanes.get(li).and_then(Option::as_ref) else {
            return false;
        };
        let p3 = |q: Point2, zz: f64| Point3::new(lattice(q.x), lattice(q.y), lattice(zz));
        let tp = &lane.tp;
        b.push(MoveKind::Feed, p3(a.descent, z), Some(tp.plunge_feed));
        if let Some(onto) = a.pieces.first().map(|pc| pc.start) {
            b.push_arc(MoveKind::Feed, p3(onto, z), Some(tp.feed), a.lead.center(), a.lead.ccw());
        }
        let pieces = a.pieces.iter().chain(&lane.lay.pieces).cloned().collect();
        emit_pieces(b, &Layout { pieces, ..lane.lay.clone() }, tp, z, true);
        true
    }

    /// The notes: the entry of each level, the peak engagement of each
    /// lane's entry loops, and why a lane keeps its bore.
    pub(super) fn notes(&self, zs: &[f64]) -> Vec<String> {
        if !self.asked {
            return Vec::new();
        }
        let mut out = self.why.clone();
        if !self.any() {
            return out;
        }
        let levels = zs.iter().map(|z| format!("{z:.3}")).collect::<Vec<_>>().join(", ");
        let each = self
            .lanes
            .iter()
            .enumerate()
            .map(|(i, a)| match a {
                Some(a) => format!("lane {} from the air at ({:.3}, {:.3}) by a tangent arc, no bore", i + 1, a.descent.x, a.descent.y),
                None => format!("lane {} by its own bore helix", i + 1),
            })
            .collect::<Vec<_>>()
            .join("; ");
        out.push(format!("{WHO}: the entry on each level (Z {levels}): {each}"));
        for (i, a) in self.lanes.iter().enumerate() {
            if let Some(a) = a {
                out.push(format!(
                    "{WHO}: lane {} enters from the open edge - {} entry loop(s) over {:.3} mm from the air, peak engagement {:.1} deg on the stock edge",
                    i + 1,
                    a.pieces.len(),
                    (a.to.x - a.from.x).hypot(a.to.y - a.from.y),
                    a.peak_deg
                ));
            }
        }
        out
    }
}

#[cfg(test)]
#[path = "adaptive_troch_air_tests.rs"]
mod tests;
