//! The steered mapper's decision and proof of each vertical lead (see
//! `vlead`): on the replayed grid, the stock standing when the move runs,
//! an entry arc's rapid column is a clear disc at the arc's top and its
//! run-in a clear capsule (as `ramp_in` proves its ramp), an exit's run-out
//! likewise, and both stay inside the legal centres. A lead that does not
//! fit is a straight descent, counted and named - never a smaller arc.
//! Provenance: our own design (.notes/design-entries.md).

use crate::geo2d::{Point2, Region};

use super::adaptive::steer::grid::Grid;
use super::adaptive::steer::link::{GOUGE_TOL, LINK_FIT};
use super::vlead::{VArc, VLead};

/// The radii asked and what did not fit so far.
pub(super) struct Decider<'a> {
    pub r_in: f64,
    pub r_out: f64,
    pub tool_r: f64,
    pub open: &'a Region,
    /// The floor points where an arc did not fit and the descent is straight.
    pub misfit: Vec<Point2>,
}

/// The unit direction `a` -> `b`; `None` for a zero-length or non-finite one.
pub(super) fn unit(a: Point2, b: Point2) -> Option<Point2> {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let len = dx.hypot(dy);
    (len.is_finite() && len > 1e-9).then(|| Point2::new(dx / len, dy / len))
}

/// Segments `s` and `t` run along one line and share more than a point: the
/// post's crossing law reads that as a crossing when their z bands meet.
pub(super) fn overlaps(s: (Point2, Point2), t: (Point2, Point2)) -> bool {
    const ON_LINE: f64 = 1e-3;
    let Some(d) = unit(s.0, s.1) else { return false };
    let len = (s.1.x - s.0.x).hypot(s.1.y - s.0.y);
    let at = |p: Point2| {
        let (x, y) = (p.x - s.0.x, p.y - s.0.y);
        (x * d.x + y * d.y, (x * d.y - y * d.x).abs())
    };
    let (u0, w0) = at(t.0);
    let (u1, w1) = at(t.1);
    w0 <= ON_LINE && w1 <= ON_LINE && u0.max(u1).min(len) - u0.min(u1).max(0.0) > ON_LINE
}

impl Decider<'_> {
    /// An arc that would run over an earlier move is a straight descent too.
    pub(super) fn demote(&mut self, at: Point2) -> VLead {
        self.misfit.push(at);
        VLead::Straight
    }

    fn side(&self) -> f64 {
        self.tool_r - GOUGE_TOL - LINK_FIT
    }

    /// The entry lead onto `at` moving along `dir` (`None`: no heading).
    pub(super) fn entry(&mut self, g: &Grid, at: Point2, dir: Option<Point2>) -> VLead {
        let r = self.r_in;
        if !(r.is_finite() && r > 0.0) {
            return VLead::Straight;
        }
        let arc = dir.map(|dir| VArc { at, dir, r, xy: None });
        let fits = arc.is_some_and(|a| {
            let s = a.run_end(-1.0);
            g.clear(s, s, self.tool_r) && g.clear(s, at, self.side()) && super::chord_clear::chord_clears_on_lattice(self.open, s, at)
        });
        match arc {
            Some(a) if fits => VLead::Arc(a),
            _ => {
                self.misfit.push(at);
                VLead::Straight
            }
        }
    }

    /// The exit lead leaving `at` along `dir`.
    pub(super) fn exit(&mut self, g: &Grid, at: Point2, dir: Option<Point2>) -> VLead {
        let r = self.r_out;
        if !(r.is_finite() && r > 0.0) {
            return VLead::Straight;
        }
        let arc = dir.map(|dir| VArc { at, dir, r, xy: None });
        let fits = arc.is_some_and(|a| {
            let e = a.run_end(1.0);
            g.clear(at, e, self.side()) && g.clear(e, e, self.tool_r) && super::chord_clear::chord_clears_on_lattice(self.open, at, e)
        });
        match arc {
            Some(a) if fits => VLead::Arc(a),
            _ => {
                self.misfit.push(at);
                VLead::Straight
            }
        }
    }

    /// Does a straight drop at `at` stand in no stock (the fallback's proof)?
    pub(super) fn straight_ok(&self, g: &Grid, at: Point2) -> bool {
        g.clear(at, at, self.side())
    }

    /// The notes: a zero radius, and the places that did not fit.
    pub(super) fn notes(&self) -> Vec<String> {
        let mut out = Vec::new();
        if self.r_in <= 0.0 || self.r_out <= 0.0 {
            out.push("adaptive (steered): vertical lead radius 0: straight descents".to_string());
        }
        if !self.misfit.is_empty() {
            let at: Vec<String> = self.misfit.iter().take(6).map(|p| format!("({:.2}, {:.2})", p.x, p.y)).collect();
            let more = if self.misfit.len() > 6 { ", ..." } else { "" };
            out.push(format!(
                "adaptive (steered): {} vertical leads do not fit: straight at {}{more}",
                self.misfit.len(),
                at.join(", ")
            ));
        }
        out
    }
}
