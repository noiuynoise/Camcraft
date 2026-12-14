//! The vertical arc of a 2D Adaptive lead (DD6): it stands in the
//! vertical plane of the horizontal arc's end tangent and runs out level
//! at the cut exactly where the horizontal arc starts (a lead-in), or
//! leaves the level where it ends (the mirror, a lead-out), so that the
//! tool neither stops nor turns at a corner between them. Kept as a value
//! (its end on the plane, its direction, its radius); [`Rise::points`] is
//! the one place that turns it into lines: G2 / G3 run in the XY, XZ and
//! YZ planes only (RS-274, ISO 6983), and this plane is any vertical one.
//! Provenance: the vertical radius of a tangential approach in machining
//! handbooks; elementary geometry of the circle. Our own design.

use crate::cl::lattice;
use crate::geo2d::Point2;

/// The most a posted line stands off the vertical arc (mm): the Adaptive
/// walks' own fit tolerance.
pub(crate) const RISE_SAG: f64 = super::arcs::ARC_FIT_TOL * 0.25;

/// The most lines of one vertical arc.
const MAX_LINES: f64 = 256.0;

/// The vertical arc: its end on the cut plane, the unit direction of the
/// motion there, and its radius (mm). Its centre stands `radius` over the
/// end. A lead-in comes to `at` along `dir`; a lead-out leaves it so.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Rise {
    pub at: Point2,
    pub dir: Point2,
    pub radius: f64,
    /// A lead-in: the tool comes down it.
    pub down: bool,
}

impl Rise {
    /// The XY length the arc covers to the height `h` (mm).
    pub(crate) fn run(&self, h: f64) -> f64 {
        let h = h.clamp(0.0, self.radius);
        (h * (2.0 * self.radius - h)).max(0.0).sqrt()
    }

    /// The point at XY distance `s` from the end on the plane.
    fn on(&self, s: f64) -> Point2 {
        let s = if self.down { -s } else { s };
        Point2::new(self.at.x + self.dir.x * s, self.at.y + self.dir.y * s)
    }

    /// Where the tool stands at the height `h`: over the arc for a height
    /// past its radius.
    pub(crate) fn top(&self, h: f64) -> Point2 {
        self.on(self.run(h))
    }

    /// The posted vertices from the height `h` to the plane (a lead-out:
    /// from the plane to it), each with its height, both ends included: the
    /// arc's last part where `h` is under the radius, and a straight drop
    /// onto the whole arc where it is over. Every line is a chord of the
    /// arc, so it stands on the arc's inside, over the plane.
    pub(crate) fn points(&self, h: f64) -> Vec<(Point2, f64)> {
        let rho = self.radius;
        let snap = |p: Point2| Point2::new(lattice(p.x), lattice(p.y));
        let end = (snap(self.at), 0.0);
        let mut out = vec![end];
        if rho > RISE_SAG && h > 0.0 && rho.is_finite() && h.is_finite() {
            let sweep = (1.0 - h.min(rho) / rho).clamp(-1.0, 1.0).acos();
            let most = 2.0 * (1.0 - RISE_SAG / rho).clamp(-1.0, 1.0).acos();
            let k = (sweep / most).ceil().clamp(1.0, MAX_LINES);
            for i in 1..=k as usize {
                let t = sweep * i as f64 / k;
                let z = if i as f64 == k { h.min(rho) } else { rho * (1.0 - t.cos()) };
                out.push((snap(self.on(rho * t.sin())), lattice(z)));
            }
        }
        if h > rho {
            out.push((snap(self.on(rho.max(0.0))), lattice(h)));
        }
        if self.down {
            out.reverse();
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rise(down: bool) -> Rise {
        Rise { at: Point2::new(3.0, -2.0), dir: Point2::new(0.6, 0.8), radius: 1.0, down }
    }

    /// Every vertex stands on the circle, no line off it by more than the
    /// tolerance, and the last line runs level to within the chord's own
    /// half step.
    #[test]
    fn the_lines_stand_on_the_arc_and_run_out_level() {
        for (down, h) in [(true, 1.0), (false, 1.0), (true, 0.3), (false, 0.3)] {
            let r = rise(down);
            let pts = r.points(h);
            let s = |p: Point2| ((p.x - r.at.x) * r.dir.x + (p.y - r.at.y) * r.dir.y).abs();
            for &(p, z) in &pts {
                assert!((s(p).hypot(z - 1.0) - 1.0).abs() < 1e-5, "{p:?} {z}");
            }
            for w in pts.windows(2) {
                let mid = (0.5 * (s(w[0].0) + s(w[1].0))).hypot(0.5 * (w[0].1 + w[1].1) - 1.0);
                assert!(1.0 - mid <= RISE_SAG + 1e-6, "off the arc by {}", 1.0 - mid);
            }
            let (on, up) = if down { (pts.len() - 1, 0) } else { (0, pts.len() - 1) };
            assert_eq!((pts[on].1, pts[up].1), (0.0, h), "down {down}");
            let near = if down { pts[on - 1] } else { pts[1] };
            let slope = near.1 / s(near.0);
            assert!(slope <= (RISE_SAG * 2.0f64).sqrt() + 1e-3, "the last line is {slope} off level");
        }
    }

    /// A lift under the radius takes the last part of the arc only: it
    /// covers less floor and starts at a slope. One over it drops straight.
    #[test]
    fn a_short_lift_takes_the_end_of_the_arc() {
        let r = rise(true);
        assert!((r.run(0.3) - 0.51f64.sqrt()).abs() < 1e-12, "{}", r.run(0.3));
        assert_eq!(r.run(1.0), r.run(5.0));
        let pts = r.points(5.0);
        assert_eq!((pts[0].0, pts[0].1, pts[1].1), (pts[1].0, 5.0, 1.0), "straight down onto the arc");
        assert!(r.points(0.3)[1].1 < 0.3 && r.points(0.3).len() > 2);
    }
}
