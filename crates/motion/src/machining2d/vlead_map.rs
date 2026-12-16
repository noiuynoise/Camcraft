//! The steered mapper's decision and proof of each vertical lead (see
//! `vlead`): on the replayed grid, the stock standing when the move runs,
//! an entry arc's rapid column is a clear disc at the arc's top and its
//! run-in a clear capsule (as `ramp_in` proves its ramp), an exit's run-out
//! likewise, and both stay inside the legal centres. A lead that does not
//! fit is a straight descent, counted and named - never a smaller arc.
//! Provenance: our own design (.notes/design-entries.md).

use crate::geo2d::{Point2, Region};

use super::adaptive::steer::link::{GOUGE_TOL, LINK_FIT};
use super::adaptive::steer::overlap::Cutter;
use super::adaptive::steer::stock::Stock;
use super::adaptive_steered::{Seg, hit};
use super::chord_clear::chord_clears_on_lattice;
use super::vlead::{VArc, VLead, XyArc};

/// The radii asked and what did not fit so far.
pub(super) struct Decider<'a> {
    pub r_in: f64,
    pub r_out: f64,
    /// The XY lead radius (0: no XY arcs).
    pub xy_r: f64,
    pub tool_r: f64,
    /// The most radial engagement (of D) an XY lead may cut (the planner's limit).
    pub load: f64,
    /// The replay grid's cell: the stations of the engagement read are at most this far apart.
    pub cell: f64,
    pub open: &'a Region,
    /// The floor points where an arc did not fit and the descent is straight.
    pub misfit: Vec<Point2>,
    /// The pass points where no XY arc fit (the vertical lead is at the pass).
    pub xy_misfit: Vec<Point2>,
    /// The chords of every XY arc accepted so far.
    pub xy_chords: Vec<Seg>,
}

/// What an XY lead must keep clear of besides the stock: every planar cut of
/// the plan but the one touching pass segment `skip`, and `ran`, which says
/// the vertical run of the lead (the segment) runs over an earlier move.
pub(super) struct Around<'a> {
    pub cuts: &'a [Seg],
    pub skip: Option<usize>,
    /// The first `earlier` of `cuts` run before the lead in path order: a Lead may cross them (DE).
    pub earlier: usize,
    pub ran: &'a dyn Fn(Seg) -> bool,
}

/// Cut an XY lead's chords out of the replayed grid (nothing for another lead).
pub(super) fn cut_lead(g: &mut impl Stock, l: &VLead, r: f64) {
    if let VLead::Arc(VArc { xy: Some(x), .. }) = l {
        for (p, q) in x.chords() {
            g.cut(p, q, r);
        }
    }
}

/// How near (mm) an XY lead's chord may pass a segment it must not cross: the
/// emitter posts cuts as fitted arcs, off the planned polylines by up to the
/// fit tolerance, so a near-touch of the planned geometry can cross as posted.
pub(super) const CROSS_MARGIN: f64 = 0.01;
/// The part of the lead's own pass segment near the pass point (the tangent
/// join) where the margin test is not made.
const JOIN_REACH: f64 = 0.1;

/// The distance from `p` to the segment `s`.
fn point_seg(p: Point2, s: Seg) -> f64 {
    let (dx, dy) = (s.1.x - s.0.x, s.1.y - s.0.y);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 1e-24 { (((p.x - s.0.x) * dx + (p.y - s.0.y) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (p.x - (s.0.x + t * dx)).hypot(p.y - (s.0.y + t * dy))
}

/// The least distance between segments `s` and `t` (0 where they cross).
pub(super) fn seg_dist(s: Seg, t: Seg) -> f64 {
    if hit(s, t) {
        return 0.0;
    }
    point_seg(s.0, t).min(point_seg(s.1, t)).min(point_seg(t.0, s)).min(point_seg(t.1, s))
}

/// Does `c` pass within [`CROSS_MARGIN`] of `t` at a place farther than
/// [`JOIN_REACH`] from `pass`?
fn near_off_join(c: Seg, t: Seg, pass: Point2) -> bool {
    let len = (c.1.x - c.0.x).hypot(c.1.y - c.0.y);
    let n = (len / (0.25 * CROSS_MARGIN)).ceil().clamp(1.0, 4000.0) as usize;
    (0..=n).any(|k| {
        let f = k as f64 / n as f64;
        let q = Point2::new(c.0.x + f * (c.1.x - c.0.x), c.0.y + f * (c.1.y - c.0.y));
        (q.x - pass.x).hypot(q.y - pass.y) > JOIN_REACH && point_seg(q, t) <= CROSS_MARGIN
    })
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

    /// The entry arc onto `at` along `dir` if its drop and run-in fit.
    fn entry_arc(&self, g: &impl Stock, at: Point2, dir: Point2, xy: Option<XyArc>) -> Option<VArc> {
        let r = self.r_in;
        let arc = VArc { at, dir, r, xy };
        let s = arc.run_end(-1.0);
        (g.clear(s, s, self.tool_r) && g.clear(s, at, self.side()) && chord_clears_on_lattice(self.open, s, at)).then_some(arc)
    }

    /// The exit arc off `at` along `dir` if its run-out and top fit.
    fn exit_arc(&self, g: &impl Stock, at: Point2, dir: Point2, xy: Option<XyArc>) -> Option<VArc> {
        let r = self.r_out;
        let arc = VArc { at, dir, r, xy };
        let e = arc.run_end(1.0);
        (g.clear(at, e, self.side()) && g.clear(e, e, self.tool_r) && chord_clears_on_lattice(self.open, at, e)).then_some(arc)
    }

    /// The entry lead onto `at` moving along `dir` (`None`: no heading).
    pub(super) fn entry(&mut self, g: &impl Stock, at: Point2, dir: Option<Point2>) -> VLead {
        if !(self.r_in.is_finite() && self.r_in > 0.0) {
            return VLead::Straight;
        }
        match dir.and_then(|d| self.entry_arc(g, at, d, None)) {
            Some(a) => VLead::Arc(a),
            None => {
                self.misfit.push(at);
                VLead::Straight
            }
        }
    }

    /// The exit lead leaving `at` along `dir`.
    pub(super) fn exit(&mut self, g: &impl Stock, at: Point2, dir: Option<Point2>) -> VLead {
        if !(self.r_out.is_finite() && self.r_out > 0.0) {
            return VLead::Straight;
        }
        match dir.and_then(|d| self.exit_arc(g, at, d, None)) {
            Some(a) => VLead::Arc(a),
            None => {
                self.misfit.push(at);
                VLead::Straight
            }
        }
    }

    /// Does the cutter on the chord `p -> q` meet standing stock of at most
    /// the load at every station (a step of at most the stock's read pitch,
    /// heading along the chord)?
    fn chord_load_ok(&self, g: &impl Stock, cutter: &Cutter, p: Point2, q: Point2) -> bool {
        let Some(u) = unit(p, q) else { return false };
        let len = (q.x - p.x).hypot(q.y - p.y);
        let n = (len / g.pitch()).ceil().max(1.0);
        if !n.is_finite() || n > 1e6 {
            return false;
        }
        (0..=n as usize).all(|k| {
            let t = len * k as f64 / n;
            cutter.upto(g, Point2::new(p.x + u.x * t, p.y + u.y * t), u, self.load) <= self.load
        })
    }

    /// Is the XY arc cutting at most the load on the standing stock, inside
    /// the legal centres, and across no planar cut of the plan that runs
    /// after it nor an XY arc accepted before?
    fn xy_fits(&self, g: &impl Stock, x: &XyArc, pass: Point2, ar: &Around) -> bool {
        let m = x.r + 2.0 * CROSS_MARGIN;
        let (lo, hi) = (Point2::new(x.c.x - m, x.c.y - m), Point2::new(x.c.x + m, x.c.y + m));
        let near = |t: &Seg| t.0.x.max(t.1.x) >= lo.x && t.0.x.min(t.1.x) <= hi.x && t.0.y.max(t.1.y) >= lo.y && t.0.y.min(t.1.y) <= hi.y;
        let cuts: Vec<Seg> = ar.cuts.iter().enumerate().filter(|(k, t)| Some(*k) != ar.skip && *k >= ar.earlier && near(t)).map(|(_, &t)| t).collect();
        let own: Option<Seg> = ar.skip.and_then(|k| ar.cuts.get(k).copied());
        let others: Vec<Seg> = self.xy_chords.iter().copied().filter(near).collect();
        let crosses = |c: Seg| {
            cuts.iter().chain(others.iter()).any(|&t| hit(c, t) || overlaps(c, t) || seg_dist(c, t) <= CROSS_MARGIN)
                || own.is_some_and(|t| hit(c, t) || near_off_join(c, t, pass))
        };
        let chords = x.chords();
        if !(self.cell.is_finite() && self.cell > 0.0 && self.load.is_finite() && self.load >= 0.0 && self.tool_r > 0.0) {
            return false;
        }
        let cutter = Cutter::new(self.tool_r, self.cell);
        !chords.is_empty() && chords.iter().all(|&(p, q)| self.chord_load_ok(g, &cutter, p, q) && chord_clears_on_lattice(self.open, p, q) && !crosses((p, q)))
    }

    /// Try the XY arc on each side (left of the pass first), the vertical
    /// arc proved at its far end. Counts an XY misfit where none fits.
    fn xy_lead(&mut self, g: &impl Stock, pass: Point2, d: Point2, inn: bool, ar: &Around) -> Option<VLead> {
        let (rv, ry) = if inn { (self.r_in, self.xy_r) } else { (self.r_out, self.xy_r) };
        if !(rv.is_finite() && rv > 0.0 && ry.is_finite() && ry > 0.0) {
            return None;
        }
        for left in [true, false] {
            let x = if inn { XyArc::lead_in(pass, d, ry, left) } else { XyArc::lead_out(pass, d, ry, left) };
            let far = if inn { x.from } else { x.to };
            let t = x.tangent(far);
            let arc = if inn { self.entry_arc(g, far, t, Some(x)) } else { self.exit_arc(g, far, t, Some(x)) };
            let Some(arc) = arc else { continue };
            let run = if inn { (arc.run_end(-1.0), far) } else { (far, arc.run_end(1.0)) };
            if (ar.ran)(run) || !self.xy_fits(g, &x, pass, ar) {
                continue;
            }
            self.xy_chords.extend(x.chords());
            return Some(VLead::Arc(arc));
        }
        self.xy_misfit.push(pass);
        None
    }

    /// The entry lead onto the pass start `b` (the pass leaves along `din`):
    /// by an XY arc and a vertical arc at its far end where they fit, else
    /// the vertical lead at `b` as [`Decider::entry`].
    pub(super) fn entry_led(&mut self, g: &impl Stock, b: Point2, din: Option<Point2>, ar: &Around) -> VLead {
        match din.and_then(|d| self.xy_lead(g, b, d, true, ar)) {
            Some(l) => l,
            None => self.entry(g, b, din),
        }
    }

    /// The exit lead off the cut end `a` (reached along `dout`), as [`Decider::entry_led`].
    pub(super) fn exit_led(&mut self, g: &impl Stock, a: Point2, dout: Option<Point2>, ar: &Around) -> VLead {
        match dout.and_then(|d| self.xy_lead(g, a, d, false, ar)) {
            Some(l) => l,
            None => self.exit(g, a, dout),
        }
    }

    /// Does a straight drop at `at` stand in no stock (the fallback's proof)?
    pub(super) fn straight_ok(&self, g: &impl Stock, at: Point2) -> bool {
        g.clear(at, at, self.side())
    }

    /// The notes: a zero radius, and the places that did not fit.
    pub(super) fn notes(&self) -> Vec<String> {
        let mut out = Vec::new();
        if self.r_in <= 0.0 || self.r_out <= 0.0 {
            out.push("adaptive (steered): vertical lead radius 0: straight descents".to_string());
        }
        if self.xy_r <= 0.0 {
            out.push("adaptive (steered): XY lead radius 0: no XY arcs".to_string());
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
        if !self.xy_misfit.is_empty() {
            let at: Vec<String> = self.xy_misfit.iter().take(6).map(|p| format!("({:.2}, {:.2})", p.x, p.y)).collect();
            let more = if self.xy_misfit.len() > 6 { ", ..." } else { "" };
            out.push(format!("adaptive (steered): {} XY leads do not fit: none at {}{more}", self.xy_misfit.len(), at.join(", ")));
        }
        out
    }
}
