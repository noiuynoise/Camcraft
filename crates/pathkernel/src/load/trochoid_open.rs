//! The first trochoidal loops of a lane entered from an open edge (#6102,
//! slice A of #1587). Where the area is open to the air past the stock
//! ([`crate::region_air`]), a lane needs no bore at its start: its first
//! loops start in the air, at a place whose loop disc is clear of the
//! stock, and walk a straight run onto the lane's start. The material they
//! meet is the stock edge, cut front arc by front arc. Each loop is a front
//! arc of the lane's own shape (band half-width, circle radius, fillet off
//! the wall, sense) about a point of the run, so along a straight run the
//! entry loops are translates of one another and of the lane's first loop:
//! they do not cross. The run and every loop stay in the air side's centre
//! area; the loops are read against the stock outline with the one law of
//! the load stage ([`super::law`]), and the peak is given to the caller.
//!
//! Provenance: trochoidal milling entered from outside the stock (Zhou et
//! al. 2023, Appl. Sci. 13, 6550: the slot test enters and leaves outside
//! the stock); the loop as a front arc whose step is the radial engagement
//! (Otkur & Lazoglu 2007, Int. J. Mach. Tools Manuf. 47; Rauch, Duc &
//! Hascoet 2009, Int. J. Mach. Tools Manuf. 49); our own design.

use super::StockRead;
use super::law::{Stock, Walk, read_walk};
use crate::region_air::{AirSide, NARROW_MOUTH};
use crate::verdict::{Refusal, Stage};
use crate::{KERNEL_TOL, Point2, Region, finite, in_area, to_loops};
use camcraft_geometry::geo2d::arc_points;

/// Refusal reason: a loop shape or a run that is not usable numbers.
pub const BAD_OPEN_LOOPS: &str =
    "the open-edge loops need finite numbers: a band above 0, a circle radius of at least the band, a fillet of 0 or more, a spacing above 0 and a direction";
/// Refusal reason: an arc of the open-edge loops could not be sampled.
pub const OPEN_LOOPS_GEOMETRY: &str = "the open-edge loops could not be sampled from their geometry";
/// Reason (for a caller's note or fallback): the run back from the lane's
/// start meets a wall, or leaves the area, before it reaches the air.
pub const NO_WAY_IN: &str =
    "no straight way from the air onto the start of the loops: the run back from the lane's start meets a wall before a place in the air has room for the loops";

/// The most samples of the search back along the run.
const MAX_STEPS: usize = 100_000;
/// The chord tolerance (mm) of the arc samples of the checks and the read.
const SAMPLE_TOL: f64 = 0.01;

/// The shape of a lane's loops: the band half-width `b` (the tool centre
/// stays within `b` of the run), the loop circle's radius `rho` (at least
/// `b`), the fillet off the wall into the arc (0: none), the most spacing
/// of the loops along the run, and the sense (counter-clockwise when `ccw`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoopShape {
    pub b: f64,
    pub rho: f64,
    pub fillet: f64,
    pub spacing: f64,
    pub ccw: bool,
}

/// One arc of a loop, from where the tool stands: its centre, its end and
/// its sense.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoopArc {
    pub center: Point2,
    pub to: Point2,
    pub ccw: bool,
}

/// One entry loop: its start on the wall `v = -b` of the band, and its cut
/// (the fillet, if any, then the front arc), which ends on the wall `v = b`.
#[derive(Clone, Debug, PartialEq)]
pub struct OpenLoop {
    pub start: Point2,
    pub cut: Vec<LoopArc>,
}

impl OpenLoop {
    /// The unit direction of travel at the start of the cut.
    #[must_use]
    pub fn tangent(&self) -> Option<Point2> {
        let a = self.cut.first()?;
        let (vx, vy) = (self.start.x - a.center.x, self.start.y - a.center.y);
        let t = if a.ccw { Point2::new(-vy, vx) } else { Point2::new(vy, -vx) };
        let len = t.x.hypot(t.y);
        (len.is_finite() && len > KERNEL_TOL).then(|| Point2::new(t.x / len, t.y / len))
    }

    /// The points of the cut, the start first, at most `tol` off the arcs.
    pub fn points(&self, tol: f64) -> Result<Vec<Point2>, Refusal> {
        let mut out = vec![self.start];
        let mut at = self.start;
        for a in &self.cut {
            out.extend(arc_between(at, *a, tol)?.into_iter().skip(1));
            at = a.to;
        }
        Ok(out)
    }
}

/// The entry loops of one lane: `from` is the place in the air where the
/// first loop is laid (its loop disc is clear of the stock), `run` the
/// length of the straight run from it to the lane's start, and `loops` the
/// loops in cut order; the last one is laid about the lane's start.
#[derive(Clone, Debug, PartialEq)]
pub struct OpenLoops {
    pub from: Point2,
    pub run: f64,
    pub loops: Vec<OpenLoop>,
}

/// The points of the arc `a` from `at`, `at` first and `a.to` last.
fn arc_between(at: Point2, a: LoopArc, tol: f64) -> Result<Vec<Point2>, Refusal> {
    let (a0, a1) = ((at.y - a.center.y).atan2(at.x - a.center.x), (a.to.y - a.center.y).atan2(a.to.x - a.center.x));
    let tau = std::f64::consts::TAU;
    let sweep = if a.ccw { (a1 - a0).rem_euclid(tau) } else { -(a0 - a1).rem_euclid(tau) };
    if sweep.abs() <= KERNEL_TOL {
        return Ok(vec![at, a.to]);
    }
    let mut pts = arc_points(a.center, at, sweep, tol).map_err(|_| Refusal::new(Stage::Load, OPEN_LOOPS_GEOMETRY))?;
    if let Some(last) = pts.last_mut() {
        *last = a.to;
    }
    Ok(pts)
}

/// The front arc of `shape` about `c` for the run direction `t`: from the
/// wall `v = -b` (by the fillet, when it has one) to the wall `v = b`; `n`
/// is the side of the band the arc ends on.
fn front(c: Point2, t: Point2, shape: &LoopShape) -> OpenLoop {
    let n = if shape.ccw { Point2::new(-t.y, t.x) } else { Point2::new(t.y, -t.x) };
    let at = |u: f64, v: f64| Point2::new(c.x + u * t.x + v * n.x, c.y + u * t.y + v * n.y);
    let (b, rho, ccw) = (shape.b, shape.rho, shape.ccw);
    let u = (rho * rho - b * b).max(0.0).sqrt();
    let end = at(u, b);
    let rf = shape.fillet.min(0.9 * b).max(0.0);
    if rf <= 1e-6 || rho - b <= 1e-9 {
        return OpenLoop { start: at(u, -b), cut: vec![LoopArc { center: c, to: end, ccw }] };
    }
    // The fillet circle: tangent to the wall `v = -b` and, from inside, to
    // the loop circle (its centre `rho - rf` from `c`).
    let fx = ((rho - rf).powi(2) - (b - rf).powi(2)).max(0.0).sqrt();
    let (cu, cv) = (fx, -b + rf);
    let k = rho / (rho - rf);
    OpenLoop {
        start: at(fx, -b),
        cut: vec![LoopArc { center: at(cu, cv), to: at(cu * k, cv * k), ccw }, LoopArc { center: c, to: end, ccw }],
    }
}

/// The entry loops of a lane that starts at `start` and runs on along the
/// unit direction `dir`, with the loops of `shape`, entered from the air
/// side `air`.
///
/// The run goes back from `start` against `dir` until the loop disc
/// (radius `rho`) about it is clear of the stock ([`AirSide::clear_by`]);
/// the band (`b`) about each place of the run stays in the centre area.
/// The loops are laid evenly on the run, no farther apart than the
/// spacing, the last about `start`. Each point of their cuts and of the
/// wall leads between them is in the centre area.
///
/// `Ok(Err(reason))` names why there is no entry from the air: the open
/// edge is too narrow for the band ([`NARROW_MOUTH`]), or the run meets a
/// wall first ([`NO_WAY_IN`]). The caller then keeps its bore and says so.
pub fn open_loops(air: &AirSide, start: Point2, dir: Point2, shape: LoopShape) -> Result<Result<OpenLoops, &'static str>, Refusal> {
    let LoopShape { b, rho, fillet, spacing, .. } = shape;
    let len = dir.x.hypot(dir.y);
    if !finite(&[start.x, start.y, dir.x, dir.y, b, rho, fillet, spacing]) || b <= KERNEL_TOL || rho < b || fillet < 0.0 || spacing <= KERNEL_TOL || len <= KERNEL_TOL
    {
        return Err(Refusal::new(Stage::Load, BAD_OPEN_LOOPS));
    }
    let t = Point2::new(dir.x / len, dir.y / len);
    if !air.passes(b)? {
        return Ok(Err(NARROW_MOUTH));
    }
    let center = air.center();
    let Some((lo, hi)) = center.bounds() else {
        return Ok(Err(NO_WAY_IN));
    };
    let most = (hi.x - lo.x).hypot(hi.y - lo.y);
    let h = 0.5 * spacing.min(b);
    let band = |q: Point2| in_area(center, q) && to_loops(q, center.loops()) >= b * (1.0 - 1e-3);
    let mut run = None;
    for k in 0..MAX_STEPS {
        let l = k as f64 * h;
        if l > most {
            break;
        }
        let q = Point2::new(start.x - l * t.x, start.y - l * t.y);
        if !band(q) {
            break;
        }
        if air.clear_by(q, rho) {
            run = Some(l);
            break;
        }
    }
    let Some(l) = run else {
        return Ok(Err(NO_WAY_IN));
    };
    let m = if l > KERNEL_TOL { (l / spacing).ceil().max(1.0) as usize } else { 0 };
    let step = if m > 0 { l / m as f64 } else { 0.0 };
    let loops: Vec<OpenLoop> = (0..=m)
        .rev()
        .map(|k| front(Point2::new(start.x - k as f64 * step * t.x, start.y - k as f64 * step * t.y), t, &shape))
        .collect();
    // The proof: each point of each cut and of each wall lead is in the
    // centre area.
    let mut prev: Option<Point2> = None;
    for lp in &loops {
        let lead = prev.map_or_else(Vec::new, |p| vec![p, lp.start]);
        if !lead.iter().chain(lp.points(SAMPLE_TOL)?.iter()).all(|q| in_area(center, *q)) {
            return Ok(Err(NO_WAY_IN));
        }
        prev = Some(lp.start);
    }
    let from = Point2::new(start.x - l * t.x, start.y - l * t.y);
    Ok(Ok(OpenLoops { from, run: l, loops }))
}

/// Material where the stock outline and the area both are.
struct OnStock<'a> {
    stock: &'a Region,
    area: &'a Region,
}

impl StockRead for OnStock<'_> {
    fn material_at(&self, p: Point2) -> Option<bool> {
        Some(self.stock.contains(p) && self.area.contains(p))
    }
}

/// The peak radial engagement ae/D of an entry from the air, and where it
/// is read: the lead `lead` (tool-centre points, may be empty), then each
/// loop of `loops` with the wall lead from the loop before, walked in that
/// order on the stock that stands where the stock outline of `air` and the
/// pocket area `area` both are, with the one law of the load stage. The
/// tool radius is the air side's.
pub fn entry_load(air: &AirSide, area: &Region, lead: &[Point2], loops: &[OpenLoop]) -> Result<(f64, Point2), Refusal> {
    let mut lines = Vec::new();
    if lead.len() >= 2 {
        lines.push(Walk { line: lead.to_vec(), link: true });
    }
    let mut prev: Option<Point2> = None;
    for lp in loops {
        if let Some(p) = prev {
            lines.push(Walk { line: vec![p, lp.start], link: true });
        }
        lines.push(Walk { line: lp.points(SAMPLE_TOL)?, link: true });
        prev = Some(lp.start);
    }
    let pts: Vec<Point2> = lines.iter().flat_map(|w| w.line.iter().copied()).collect();
    let Some(first) = pts.first().copied() else {
        return Ok((0.0, Point2::new(0.0, 0.0)));
    };
    let (lo, hi) = pts.iter().fold((first, first), |(lo, hi), p| {
        (Point2::new(lo.x.min(p.x), lo.y.min(p.y)), Point2::new(hi.x.max(p.x), hi.y.max(p.y)))
    });
    let r = air.radius();
    let stock = Stock::over(lo, hi, &OnStock { stock: air.stock(), area }, r)?;
    let peak = read_walk(&stock, &lines, r).into_iter().fold((0.0_f64, first), |(m, at), rd| if rd.load > m { (rd.load, rd.at) } else { (m, at) });
    Ok(peak)
}

#[cfg(test)]
#[path = "trochoid_open_tests.rs"]
mod tests;
