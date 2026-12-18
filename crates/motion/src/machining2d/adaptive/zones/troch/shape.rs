//! The shape of a trochoidal lane's loops (`troch`): a front arc across
//! the lane's band and the way back through the crescent it cut. A front
//! arc of fixed radius advancing along a centre line is the front half of
//! the trochoid (Otkur & Lazoglu 2007, "Trochoidal milling", IJMTM 47);
//! the way back on the floor is our own design.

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

/// `p` on the output's 1e-6 mm lattice: a link lands on its lattice point,
/// so a loop's walk starts exactly where its link ends (a shared vertex,
/// not one a rounding to one side of it).
fn on_lattice(p: Point2) -> Point2 {
    let g = |v: f64| if v.is_finite() { (v * 1e6).round() / 1e6 } else { v };
    Point2::new(g(p.x), g(p.y))
}

/// One front arc of a lane: its points from the wall it starts on to the
/// other, the advance's direction there, the advance that made it and the
/// shape it has.
#[derive(Clone, Debug)]
pub(super) struct Front {
    pub pts: Vec<Point2>,
    pub dir: Point2,
    adv: f64,
    shape: Shape,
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

    /// This shape in `share` of the band.
    pub(super) fn narrowed(&self, share: f64) -> Self {
        Shape { b: self.b * share, rho: self.rho * share, sag: self.sag * share, sense: self.sense }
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
        let step = (2.0 * (1.0 - ARC_SAG / rad).clamp(-1.0, 1.0).acos()).min(ARC_STEP_DEG.to_radians());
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
        let (t, c) = (line.dir(u, win)?, line.at(u));
        let h = self.rho - self.sag;
        let foot = Point2::new(c.x + h * t.x, c.y + h * t.y);
        Some(Front { pts: self.arc(foot, t, self.sag), dir: t, adv, shape: *self })
    }
}

impl Front {

    /// The way back from its end to its start: an arc over the same chord,
    /// half an advance less high, so it runs through the crescent this
    /// front cut and meets neither it nor the front before it.
    pub(super) fn back(&self) -> Vec<Point2> {
        let (Some(&s), Some(&e)) = (self.pts.first(), self.pts.last()) else { return Vec::new() };
        let foot = Point2::new(0.5 * (s.x + e.x), 0.5 * (s.y + e.y));
        let mut pts = self.shape.arc(foot, self.dir, (self.shape.sag - 0.5 * self.adv).max(0.0));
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
