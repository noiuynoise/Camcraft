//! The sizes of 2D Adaptive's arc leads (decision DG,
//! `docs/decisions/adaptive-arc-leads.md`): the defaults, and the sizes
//! that fit beside every wall by construction.
//!
//! The legal centres of a plan with a minimum cutting radius R are the
//! union of discs of that radius. A pass that starts or ends along a wall
//! has such a disc tangent to it there, so a horizontal arc of a radius r
//! under R, tangent at that point, stays in the disc. Behind the arc's free
//! end the disc still holds a straight run: with d = R - r and the sweep a,
//! d sin a + sqrt((d sin a)^2 + 2 r d (1 - cos a)). A vertical arc that
//! covers no more than that run is clear of the walls too. Stock, load and
//! later passes are judged for each lead.
//! Provenance: elementary geometry of the circle; our own design.

use crate::links::Approach;

/// The horizontal and the vertical radius where no minimum cutting radius
/// is set, per tool diameter.
pub const LEAD_PER_D: f64 = 0.1;

/// The horizontal radius under a minimum cutting radius, per that radius:
/// a little under it, so that a small error of the pass's direction costs
/// nothing.
pub const LEAD_PER_MIN_RADIUS: f64 = 0.9;

/// The vertical radius under a minimum cutting radius, per that radius: in
/// the run that [`LEAD_PER_MIN_RADIUS`] leaves at a quarter turn (0.536).
pub const RISE_PER_MIN_RADIUS: f64 = 0.5;

/// One lead's numbers: the horizontal radius (mm) and sweep (degrees), and
/// the vertical radius (mm, 0: no vertical arc).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LeadSize {
    pub radius: f64,
    pub sweep: f64,
    pub rise: f64,
}

impl LeadSize {
    /// The lead-in of `a` (`onto`) or its lead-out, its unset numbers filled
    /// in for a tool of diameter `d` and the minimum cutting radius `min`.
    #[must_use]
    pub fn of(a: &Approach, onto: bool, d: f64, min: Option<f64>) -> LeadSize {
        let (radius, sweep, rise) = if onto { (a.arc_radius, a.arc_sweep, a.arc_rise) } else { (a.arc_out_radius, a.arc_out_sweep, a.arc_out_rise) };
        let radius = if radius > 0.0 { radius } else { min.map_or(LEAD_PER_D * d, |m| LEAD_PER_MIN_RADIUS * m) };
        let sweep = if sweep > 0.0 { sweep.min(90.0) } else { 90.0 };
        let rise = rise.unwrap_or_else(|| min.map_or(LEAD_PER_D * d, |m| (RISE_PER_MIN_RADIUS * m).min(run_in(m, radius, sweep).unwrap_or(f64::INFINITY))));
        LeadSize { radius, sweep, rise }
    }

    /// Why this lead is not sure to fit beside a wall under the minimum
    /// cutting radius `min`; `None` where it is.
    #[must_use]
    pub fn unsure(&self, min: f64) -> Option<String> {
        match run_in(min, self.radius, self.sweep) {
            None => Some(format!("an arc radius of {:.3} mm or more is not sure to fit beside a wall", min)),
            Some(run) if self.rise > run + 1e-9 => Some(format!("a vertical radius over {run:.3} mm is not sure to fit beside a wall")),
            Some(_) => None,
        }
    }
}

/// The straight run (mm) behind a horizontal arc of `radius` (mm) and
/// `sweep` (degrees) that stays in the tangent disc of radius `min`;
/// `None` where the arc itself does not stay inside.
#[must_use]
pub fn run_in(min: f64, radius: f64, sweep: f64) -> Option<f64> {
    let d = min - radius;
    if !(d > 0.0 && radius > 0.0 && sweep.is_finite()) {
        return None;
    }
    let a = sweep.to_radians();
    let s = d * a.sin();
    Some(s + (s * s + 2.0 * radius * d * (1.0 - a.cos())).max(0.0).sqrt())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The free end of the arc and the point `run` behind it, on the disc
    /// of radius `min` about the origin, the pass tangent at (0, -min).
    fn far(min: f64, r: f64, sweep: f64, run: f64) -> f64 {
        let a = sweep.to_radians();
        let (cx, cy) = (0.0, r - min);
        // The lead-in comes from behind: its free end is `a` back, its
        // direction there is turned by the same angle.
        let (x, y) = (cx - r * a.sin(), cy - r * a.cos());
        (x - run * a.cos()).hypot(y + run * a.sin())
    }

    #[test]
    fn the_run_ends_on_the_tangent_disc() {
        for (r, sweep) in [(0.9, 90.0), (0.9, 45.0), (0.5, 90.0), (0.8, 60.0)] {
            let Some(run) = run_in(1.0, r, sweep) else { panic!("{r}") };
            assert!((far(1.0, r, sweep, run) - 1.0).abs() < 1e-12, "{r} {sweep}: {run}");
            assert!(far(1.0, r, sweep, 0.0) <= 1.0, "the arc's end is inside");
        }
        assert!(run_in(1.0, 0.9, 90.0).is_some_and(|v| (v - 0.5359).abs() < 1e-4));
        assert_eq!(run_in(1.0, 1.0, 90.0), None, "an arc of the radius itself leaves no margin");
    }

    #[test]
    fn unset_numbers_follow_the_minimum_radius_or_the_tool() {
        let a = Approach::DEFAULT;
        assert_eq!(LeadSize::of(&a, true, 10.0, None), LeadSize { radius: 1.0, sweep: 90.0, rise: 1.0 });
        let m = LeadSize::of(&a, false, 10.0, Some(2.0));
        assert_eq!(m, LeadSize { radius: 1.8, sweep: 90.0, rise: 1.0 });
        assert_eq!(m.unsure(2.0), None, "the defaults are sure to fit");
        let flat = LeadSize::of(&Approach { arc_sweep: 30.0, ..a }, true, 10.0, Some(2.0));
        assert!(flat.rise < 1.0 && flat.unsure(2.0).is_none(), "a short sweep leaves less run: {flat:?}");
        let own = LeadSize::of(&Approach { arc_radius: 3.0, arc_rise: Some(0.0), ..a }, true, 10.0, Some(2.0));
        assert_eq!((own.radius, own.rise), (3.0, 0.0), "what is asked stands");
        assert!(own.unsure(2.0).is_some());
        assert!(LeadSize { rise: 1.5, ..m }.unsure(2.0).is_some_and(|w| w.contains("1.072")));
    }
}
