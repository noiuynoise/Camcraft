//! The shape of a trochoidal lane's loops (`troch`): a front arc across
//! the lane's band and the way back through the crescent it cut. A front
//! arc of fixed radius advancing along a centre line is the front half of
//! the trochoid (Otkur & Lazoglu 2007, "Trochoidal milling", IJMTM 47).
//! Where the walls spread or close in, the front is the edge of the
//! largest disc between them, from the one wall it touches to the other
//! (Elber, Cohen & Drake 2005, "MATHSM: medial axis transform toward high
//! speed machining of pockets", Comput.-Aided Des. 37(2)). The way back
//! on the floor is our own design.

use crate::geo2d::Point2;

use super::super::medial::Line;

/// The angle (degrees) a front arc meets the band's wall at.
const END_DEG: f64 = 10.0;
/// A front arc is walked in chords of this many degrees at most ...
const ARC_STEP_DEG: f64 = 10.0;
/// ... which stand off it by this (mm) at most: on a wide arc a chord's
/// turn to the next is itself a bite.
const ARC_SAG: f64 = 0.005;
/// Chords an arc at most.
const MAX_STEPS: f64 = 720.0;
/// The end angle falls to 0 (tangent) as the walls come to spread or
/// close in by this much (mm a mm of the lane).
const SPREAD: f64 = 0.2;
/// The steepest spread a front follows: past it the walls fall away.
const STEEPEST: f64 = 0.95;

/// `p` on the output's 1e-6 mm lattice: a link lands on its lattice point,
/// so a loop's walk starts exactly where its link ends (a shared vertex,
/// not one a rounding to one side of it).
fn on_lattice(p: Point2) -> Point2 {
    let g = |v: f64| if v.is_finite() { (v * 1e6).round() / 1e6 } else { v };
    Point2::new(g(p.x), g(p.y))
}

/// One front arc of a lane: its points from the wall it starts on to the
/// other, the advance's direction there, and what its way back is made of:
/// the chord between its ends, its height over it, and what it cut ahead.
#[derive(Clone, Debug)]
pub(super) struct Front {
    pub pts: Vec<Point2>,
    pub dir: Point2,
    /// Where its chord stands along the lane.
    pub foot: f64,
    half: f64,
    sag: f64,
    bite: f64,
    shape: Shape,
}

/// The shape of a lane's front arcs: the band's half-width and how fast
/// it grows along the lane, the side the arc turns to (climb: from the
/// wall right of the advance to the one left of it, the material
/// outside), and, under a minimum cutting radius, the arc's tolerance:
/// the arc is then tangent to the walls it starts and ends on.
#[derive(Clone, Copy, Debug)]
pub(super) struct Shape {
    b: f64,
    slope: f64,
    sense: f64,
    round: Option<f64>,
}

impl Shape {
    pub(super) fn new(b: f64, climb: bool) -> Self {
        Shape { b, slope: 0.0, sense: if climb { 1.0 } else { -1.0 }, round: None }
    }

    /// This shape between walls that spread by `slope` along the lane.
    pub(super) fn spread(self, slope: f64) -> Self {
        Shape { slope: slope.clamp(-STEEPEST, STEEPEST), ..self }
    }

    /// This shape tangent to its walls, drawn within `tol`.
    pub(super) fn round(self, tol: Option<f64>) -> Self {
        Shape { round: tol, ..self }
    }

    /// This shape in `share` of the band.
    pub(super) fn narrowed(&self, share: f64) -> Self {
        Shape { b: self.b * share, ..*self }
    }

    /// Where the front's chord stands ahead of the lane's point, its half
    /// length and the front's height over it.
    fn chord(&self) -> (f64, f64, f64) {
        // Between parallel walls the arc meets them at the end angle; the
        // disc touches spreading ones further round from the advance.
        let flat = if self.round.is_some() { 0.0 } else { (1.0 - self.slope.abs() / SPREAD).max(0.0) };
        let end = END_DEG.to_radians() * flat;
        let rho = self.b / end.cos();
        let to = std::f64::consts::FRAC_PI_2 - end + self.slope.asin();
        (rho * to.cos(), rho * to.sin(), rho * (1.0 - to.cos()))
    }

    /// The arc over the chord of half length `h` at `foot` (its middle, the
    /// advance along `t`), `sag` high ahead of it: from its start wall to
    /// its end one. A flat one is the chord.
    fn arc(&self, foot: Point2, t: Point2, h: f64, sag: f64) -> Vec<Point2> {
        // The side unit: left of the advance for climb.
        let n = Point2::new(-t.y * self.sense, t.x * self.sense);
        let at = |x: f64, y: f64| on_lattice(Point2::new(foot.x + x * t.x + y * n.x, foot.y + x * t.y + y * n.y));
        if sag <= 1e-3 * h {
            return vec![at(0.0, -h), at(0.0, h)];
        }
        let rad = (h * h + sag * sag) / (2.0 * sag);
        let half = h.atan2(rad - sag);
        let step = (2.0 * (1.0 - self.round.unwrap_or(ARC_SAG) / rad).clamp(-1.0, 1.0).acos()).min(ARC_STEP_DEG.to_radians());
        let steps = (2.0 * half / step).ceil().clamp(2.0, MAX_STEPS) as usize;
        (0..=steps)
            .map(|i| {
                let phi = half * (2.0 * i as f64 / steps as f64 - 1.0);
                at(rad * phi.cos() - (rad - sag), rad * phi.sin())
            })
            .collect()
    }

    /// The front arc whose centre is `u` along `line`, made by an advance
    /// `adv`; its direction is read over `win` each way.
    pub(super) fn front(&self, line: &Line, u: f64, win: f64, adv: f64) -> Option<Front> {
        let (ahead, h, sag) = self.chord();
        let (t, c) = (line.dir(u, win)?, line.at(u));
        let foot = Point2::new(c.x + ahead * t.x, c.y + ahead * t.y);
        Some(Front { pts: self.arc(foot, t, h, sag), dir: t, foot: u + ahead, half: h, sag, bite: adv * (1.0 + self.slope.max(0.0)), shape: *self })
    }

    /// Where a front `share` as high with the same tip has its chord, for
    /// the disc centred `u` along the lane, and its height.
    pub(super) fn flatter(&self, u: f64, share: f64) -> (f64, f64) {
        let (ahead, _, sag) = self.chord();
        (u + ahead + (1.0 - share) * sag, share * sag)
    }

    /// The front `sag` high over the chord of half length `h` at `foot`
    /// along `line`.
    pub(super) fn flat(&self, line: &Line, (foot, h, sag): (f64, f64, f64), win: f64, adv: f64) -> Option<Front> {
        let (t, c) = (line.dir(foot, win)?, line.at(foot));
        Some(Front { pts: self.arc(c, t, h, sag), dir: t, foot, half: h, sag, bite: adv, shape: *self })
    }
}

impl Front {
    /// The way back from its end to its start: an arc over the same chord,
    /// half of what it cut ahead less high, so it runs through the crescent this
    /// front cut and meets neither it nor the front before it.
    pub(super) fn back(&self) -> Vec<Point2> {
        let (Some(&s), Some(&e)) = (self.pts.first(), self.pts.last()) else { return Vec::new() };
        let foot = Point2::new(0.5 * (s.x + e.x), 0.5 * (s.y + e.y));
        let mut pts = self.shape.arc(foot, self.dir, self.half, (self.sag - 0.5 * self.bite).max(0.0));
        pts.reverse();
        // Its ends are the front's own vertices.
        if let Some(p) = pts.first_mut() {
            *p = e;
        }
        if let Some(p) = pts.last_mut() {
            *p = s;
        }
        pts
    }
}
