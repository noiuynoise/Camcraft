//! The shape of a trochoidal lane's loops (`troch`): a front arc across
//! the lane's band and the way back through the crescent it cut. A front
//! arc of fixed radius advancing along a centre line is the front half of
//! the trochoid (Otkur & Lazoglu 2007, "Trochoidal milling", IJMTM 47);
//! the way back on the floor is our own design.

use crate::geo2d::Point2;

use super::super::medial::Line;

/// The angle (degrees) a front arc meets the band's wall at.
const END_DEG: f64 = 10.0;
/// A front arc is walked in chords of this many degrees at most.
const ARC_STEP_DEG: f64 = 10.0;

/// `p` on the output's 1e-6 mm lattice: a link lands on its lattice point,
/// so a loop's walk starts exactly where its link ends (a shared vertex,
/// not one a rounding to one side of it).
pub(super) fn on_lattice(p: Point2) -> Point2 {
    let g = |v: f64| if v.is_finite() { (v * 1e6).round() / 1e6 } else { v };
    Point2::new(g(p.x), g(p.y))
}

/// One front arc of a lane: its points from the wall it starts on to the
/// other, the advance's direction there and the advance that made it.
#[derive(Clone, Debug)]
pub(super) struct Front {
    pub pts: Vec<Point2>,
    pub dir: Point2,
    pub adv: f64,
}

/// The shape of a lane's front arcs: the band's half-width, the arc's
/// radius and its sagitta, and the side it turns to (climb: from the wall
/// right of the advance to the one left of it, the material outside).
#[derive(Clone, Copy, Debug)]
pub(super) struct Shape {
    b: f64,
    pub rho: f64,
    sag: f64,
    sense: f64,
}

impl Shape {
    pub(super) fn new(b: f64, climb: bool) -> Self {
        let end = END_DEG.to_radians();
        let rho = b / end.cos();
        Shape { b, rho, sag: rho * (1.0 - end.sin()), sense: if climb { 1.0 } else { -1.0 } }
    }

    /// The arc over the band's chord at `foot` (the chord's middle, the
    /// advance along `t`), `sag` high ahead of it: from its start wall to
    /// its end one. A flat one is the chord.
    fn arc(&self, foot: Point2, t: Point2, sag: f64) -> Vec<Point2> {
        // The side unit: left of the advance for climb.
        let n = Point2::new(-t.y * self.sense, t.x * self.sense);
        let at = |x: f64, y: f64| on_lattice(Point2::new(foot.x + x * t.x + y * n.x, foot.y + x * t.y + y * n.y));
        if sag <= 1e-3 * self.b {
            return vec![at(0.0, -self.b), at(0.0, self.b)];
        }
        let rad = (self.b * self.b + sag * sag) / (2.0 * sag);
        let half = self.b.atan2(rad - sag);
        let steps = ((2.0 * half / ARC_STEP_DEG.to_radians()).ceil() as usize).clamp(2, 36);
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
        let (t, c) = (line.dir(u, win)?, line.at(u));
        let h = self.rho - self.sag;
        let foot = Point2::new(c.x + h * t.x, c.y + h * t.y);
        Some(Front { pts: self.arc(foot, t, self.sag), dir: t, adv })
    }

    /// The way back from the end of `f` to its start: an arc over the same
    /// chord, half an advance less high, so it runs through the crescent
    /// `f` cut and meets neither `f` nor the front before it.
    pub(super) fn back(&self, f: &Front) -> Vec<Point2> {
        let (Some(&s), Some(&e)) = (f.pts.first(), f.pts.last()) else { return Vec::new() };
        let foot = Point2::new(0.5 * (s.x + e.x), 0.5 * (s.y + e.y));
        let mut pts = self.arc(foot, f.dir, (self.sag - 0.5 * f.adv).max(0.0));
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
