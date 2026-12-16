//! The settings of 2D Adaptive that belong to no one planner (2D Adaptive
//! plan A8, A9: F18, F33, F34): the smallest radius a cutting walk may
//! turn at, the lift of a floor link and the feed of the links that cut
//! nothing. Each unset is the path every earlier file cut, byte
//! for byte. Provenance: our own design; a lifted, faster return is the
//! non-cutting loop of trochoidal milling (Otkur & Lazoglu 2007, Int. J.
//! Mach. Tools Manuf. 47).

use crate::cl::{MoveKind, MoveRole, Toolpath};

/// The lift of a floor link where none is asked (mm): clear of the grid
/// crumbs and the cusp of the cut, far under any stepdown.
pub const DEFAULT_FLOOR_LIFT: f64 = 0.3;

/// The least lift that can be asked (mm): the planner lets a lifted disc
/// graze standing stock by this much sideways (`lift_link::GRAZE`), so a
/// lower lift would ride on the cusps of the floor.
pub const MIN_FLOOR_LIFT: f64 = 0.05;

/// Two links that cross in plan take different heights: the highest of
/// them runs at this many times the lift.
pub const LIFT_RUNGS: f64 = 5.0;

/// The least smoothing tolerance that can be asked (mm): the step of the
/// posted words.
pub const MIN_SMOOTHING: f64 = 0.001;

/// The least minimum cutting radius that can be asked (mm): under it the
/// posted words (0.001 mm) no longer draw an arc.
pub const MIN_CUTTING_RADIUS: f64 = 0.02;

/// 2D Adaptive's settings over every strategy; see the module.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AdaptiveTune {
    /// No cutting walk turns tighter than this (mm, on the cutter's centre
    /// line); a lead has a radius of its own. `None` keeps each planner's own corners.
    pub min_radius: Option<f64>,
    /// The lift of a floor link over the floor (mm); `None` is
    /// [`DEFAULT_FLOOR_LIFT`]. Read by the Spiral method; the Trochoidal
    /// loops have their own Return.
    pub microlift: Option<f64>,
    /// The feed of the links between walks (mm/min): their rise, their
    /// route and their plain landing ramp. `None` is the cut feed.
    pub link_feed: Option<f64>,
    /// The radius of the vertical lead-in arc (mm); `None` is the default of [`AdaptiveTune::vlead`].
    pub vlead_in: Option<f64>,
    /// The radius of the vertical lead-out arc (mm); `None` as for the lead-in.
    pub vlead_out: Option<f64>,
    /// The radius of the XY lead arcs at the cut plane, in and out (mm);
    /// `None` is the default of [`AdaptiveTune::xy_lead`].
    pub xy_lead: Option<f64>,
    /// The optimal load as a length: the radial width ae of the cut (mm).
    /// `None` keeps the operation's own `optimal_load` ratio (ae/D) - every
    /// earlier file. See [`AdaptiveTune::load`].
    pub load_width: Option<f64>,
    /// The smoothing tolerance of the posted cutting walk (mm): the most
    /// the smoothing may change the width of cut (`machining2d::smooth`).
    /// `None` is each planner's own output: the steered plan smooths at
    /// its default, every other plan posts as ever.
    pub smoothing: Option<f64>,
    /// The steered plan posts without the smoothing fit (its walk as the
    /// arc fit leaves it). `false`, every earlier file, smooths.
    pub smoothing_off: bool,
}

impl AdaptiveTune {
    /// Nothing set: every earlier file.
    pub const NONE: AdaptiveTune = AdaptiveTune { min_radius: None, microlift: None, link_feed: None, vlead_in: None, vlead_out: None, xy_lead: None, load_width: None, smoothing: None, smoothing_off: false };

    /// The lift of a floor link (mm).
    #[must_use]
    pub fn lift(&self) -> f64 {
        self.microlift.unwrap_or(DEFAULT_FLOOR_LIFT)
    }

    /// The load (ae/D) a tool of diameter `tool_d` (mm) cuts at: the set
    /// width over the diameter, else the operation's own `ratio`.
    #[must_use]
    pub fn load(&self, ratio: f64, tool_d: f64) -> f64 {
        self.load_width.map_or(ratio, |w| w / tool_d)
    }

    /// The vertical lead radii (in, out) for a tool of diameter `tool_d` (mm):
    /// each set value, else 0.1 D, or half the minimum cutting radius when one is set.
    #[must_use]
    pub fn vlead(&self, tool_d: f64) -> (f64, f64) {
        let d = self.min_radius.map_or(0.1 * tool_d, |r| 0.5 * r);
        (self.vlead_in.unwrap_or(d), self.vlead_out.unwrap_or(d))
    }

    /// The XY lead radius (in and out) for a tool of diameter `tool_d` (mm):
    /// the set value, else 0.1 D, or 0.9 of the minimum cutting radius when
    /// one is set (a lead a little under it always fits the legal centres).
    #[must_use]
    pub fn xy_lead(&self, tool_d: f64) -> f64 {
        self.xy_lead.unwrap_or_else(|| self.min_radius.map_or(0.1 * tool_d, |r| 0.9 * r))
    }

    /// Why a setting cannot be cut, whatever the tool; `None` where each
    /// is unset or in its range.
    #[must_use]
    pub fn refusal(&self) -> Option<String> {
        if let Some(v) = self.min_radius.filter(|v| !(v.is_finite() && *v >= MIN_CUTTING_RADIUS)) {
            return Some(format!("minimum cutting radius must be a number of at least {MIN_CUTTING_RADIUS} mm, not {v}"));
        }
        if let Some(v) = self.microlift.filter(|v| !(v.is_finite() && *v >= MIN_FLOOR_LIFT)) {
            return Some(format!("microlift height must be a number of at least {MIN_FLOOR_LIFT} mm, not {v}"));
        }
        if let Some(v) = self.link_feed.filter(|v| !(v.is_finite() && *v > 0.0)) {
            return Some(format!("link feed must be a number above 0, not {v}"));
        }
        if let Some(v) = self.vlead_in.filter(|v| !(v.is_finite() && *v >= 0.0)) {
            return Some(format!("vertical lead-in radius must be a number of at least 0 mm, not {v}"));
        }
        if let Some(v) = self.vlead_out.filter(|v| !(v.is_finite() && *v >= 0.0)) {
            return Some(format!("vertical lead-out radius must be a number of at least 0 mm, not {v}"));
        }
        if let Some(v) = self.xy_lead.filter(|v| !(v.is_finite() && *v >= 0.0)) {
            return Some(format!("XY lead radius must be a number of at least 0 mm, not {v}"));
        }
        if let Some(v) = self.load_width.filter(|v| !(v.is_finite() && *v > 0.0)) {
            return Some(format!("optimal load must be a width above 0 mm, not {v}"));
        }
        let max = crate::machining2d::SMOOTH_WIDTH_ERR_MAX;
        if let Some(v) = self.smoothing.filter(|v| !(v.is_finite() && *v >= MIN_SMOOTHING && *v <= max)) {
            return Some(format!("smoothing tolerance must be a number from {MIN_SMOOTHING} to {max} mm, not {v}"));
        }
        None
    }

    /// Why the asked smoothing tolerance cannot be cut with `stock_to_leave`
    /// (mm) on the walls: a walk smoothed wider than the fit's own budget
    /// may stand that much nearer the part, so it needs four times that in
    /// stock to leave (the quarter rule of the fit budget). `None` where
    /// unset or within the fit's own budget.
    #[must_use]
    pub fn smoothing_refusal(&self, stock_to_leave: f64) -> Option<String> {
        let tol = self.smoothing.filter(|t| *t > crate::machining2d::SMOOTH_TOL + 1e-12)?;
        (4.0 * tol > stock_to_leave + 1e-9).then(|| {
            format!(
                "a {tol:.4} mm smoothing tolerance needs at least {:.4} mm of stock to leave (it has {stock_to_leave:.4} mm): the smoothed walk may stand that tolerance nearer the wall - at most {:.4} mm fits here",
                4.0 * tol,
                (0.25 * stock_to_leave).max(crate::machining2d::SMOOTH_TOL)
            )
        })
    }

    /// Why the asked lift cannot be flown with `room` mm between the cut
    /// top and the clearance plane: links that cross step up to
    /// [`LIFT_RUNGS`] times it, all of them feeds.
    #[must_use]
    pub fn lift_refusal(&self, room: f64) -> Option<String> {
        let h = self.microlift?;
        (LIFT_RUNGS * h > room + 1e-9).then(|| {
            format!(
                "a {h:.3} mm microlift height lifts links that cross to {:.3} mm, above the clearance plane - at most {:.3} mm (a fifth of the clearance above the top) fits",
                LIFT_RUNGS * h,
                (room / LIFT_RUNGS).max(0.0)
            )
        })
    }

    /// Why the minimum cutting radius cannot be held by a tool of radius
    /// `r` (mm): the tool rolls round an outside corner of the part at its
    /// own radius, the widest turn that still reaches the wall.
    #[must_use]
    pub fn radius_refusal(&self, r: f64) -> Option<String> {
        let rho = self.min_radius?;
        (rho > r + 1e-9).then(|| {
            format!("the {rho:.3} mm minimum cutting radius is over the tool's own radius ({r:.3} mm), which is the turn round an outside corner of the part - ask at most {r:.3} mm")
        })
    }

    /// Why an arc called `what` that the operation puts into a cut, of
    /// radius `radius` (mm), is refused under the minimum cutting radius.
    /// Not for a lead: a little under the minimum is its normal radius
    /// (decision DG). `None` where no minimum is asked or the arc holds it.
    #[must_use]
    pub fn arc_under_min_radius(&self, what: &str, radius: f64) -> Option<String> {
        let rho = self.min_radius?;
        (!(radius.is_finite() && radius >= rho - 1e-9)).then(|| {
            format!("the {what} of {radius:.3} mm is tighter than the {rho:.3} mm minimum cutting radius - raise it to at least {rho:.3} mm, or lower the minimum")
        })
    }

    /// Run the links of `path` at the link feed: every fed move whose role
    /// is a floor or away link and that the planner left at the cut feed
    /// `cut`. A link with a feed of its own (the Return feed of a
    /// trochoidal loop) keeps it; cuts, leads and descents are never
    /// touched, and nothing is where no link feed is set.
    pub fn feed_links(&self, path: &mut Toolpath, cut: f64) {
        let Some(feed) = self.link_feed else { return };
        for s in path.roles.iter().filter(|s| matches!(s.role, MoveRole::FloorLink | MoveRole::AwayLink)) {
            for m in path.moves.iter_mut().take(s.last.saturating_add(1)).skip(s.first) {
                if m.kind != MoveKind::Rapid && m.feed.is_some_and(|f| f.to_bits() == cut.to_bits()) {
                    m.feed = Some(feed);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cl::PathBuilder;
    use crate::geometry::Point3;

    #[test]
    fn a_load_width_reads_over_the_tool_diameter_and_none_keeps_the_ratio() {
        let t = AdaptiveTune { load_width: Some(1.5), ..AdaptiveTune::NONE };
        assert!((t.load(0.2, 10.0) - 0.15).abs() < 1e-12);
        assert_eq!(AdaptiveTune::NONE.load(0.2, 10.0).to_bits(), 0.2f64.to_bits());
        for v in [0.0, -1.0, f64::NAN] {
            let t = AdaptiveTune { load_width: Some(v), ..AdaptiveTune::NONE };
            assert!(t.refusal().is_some_and(|w| w.contains("optimal load")), "{v}");
        }
    }

    #[test]
    fn nothing_set_is_never_refused_and_reads_as_before() {
        let t = AdaptiveTune::default();
        assert_eq!(t, AdaptiveTune::NONE);
        assert_eq!((t.refusal(), t.lift_refusal(0.0)), (None, None));
        assert_eq!((t.lift(), LIFT_RUNGS * t.lift()), (0.3, 1.5));
    }

    /// The smoothing tolerance: its own range, then the stock to leave it
    /// needs once it is wider than the fit's own budget.
    #[test]
    fn a_smoothing_tolerance_is_held_to_its_range_and_to_the_stock_to_leave() {
        let t = |v: f64| AdaptiveTune { smoothing: Some(v), ..AdaptiveTune::NONE };
        for v in [f64::NAN, 0.0, -0.01, 0.0005, 0.06] {
            assert!(t(v).refusal().is_some_and(|w| w.starts_with("smoothing tolerance")), "{v}");
        }
        assert_eq!(t(0.001).refusal(), None);
        assert_eq!(t(0.05).refusal(), None);
        // The fit's own budget needs no stock to leave; unset asks nothing.
        assert_eq!(t(0.0025).smoothing_refusal(0.0), None);
        assert_eq!(AdaptiveTune::NONE.smoothing_refusal(0.0), None);
        // Wider needs four times it.
        assert!(t(0.01).smoothing_refusal(0.0).is_some_and(|w| w.contains("at least 0.0400 mm of stock to leave") && w.contains("at most 0.0025 mm")));
        assert!(t(0.01).smoothing_refusal(0.03).is_some_and(|w| w.contains("at most 0.0075 mm")));
        assert_eq!(t(0.01).smoothing_refusal(0.04), None);
    }

    #[test]
    fn nonsense_is_refused_by_the_name_of_its_setting() {
        for v in [f64::NAN, f64::INFINITY, 0.0, -1.0] {
            let says = |t: AdaptiveTune, word: &str| assert!(t.refusal().is_some_and(|w| w.starts_with(word)), "{t:?}");
            says(AdaptiveTune { min_radius: Some(v), ..AdaptiveTune::NONE }, "minimum cutting radius");
            says(AdaptiveTune { microlift: Some(v), ..AdaptiveTune::NONE }, "microlift height");
            says(AdaptiveTune { link_feed: Some(v), ..AdaptiveTune::NONE }, "link feed");
        }
        let t = AdaptiveTune { min_radius: Some(2.0), microlift: Some(1.0), link_feed: Some(3000.0), ..AdaptiveTune::NONE };
        assert_eq!(t.refusal(), None);
        assert_eq!(t.lift_refusal(5.0), None, "five rungs just fit");
        assert!(t.lift_refusal(4.9).is_some_and(|w| w.contains("at most 0.980 mm")));
        assert_eq!(t.radius_refusal(2.0), None, "the tool's own radius is held");
        assert!(t.radius_refusal(1.9).is_some_and(|w| w.contains("over the tool's own radius")));
        assert_eq!(t.arc_under_min_radius("corner arc", 2.0), None);
        assert!(t.arc_under_min_radius("corner arc", 1.5).is_some_and(|w| w.starts_with("the corner arc of 1.500 mm")));
        assert!(t.arc_under_min_radius("corner arc", f64::NAN).is_some());
    }

    #[test]
    fn vlead_defaults_and_refusal() {
        assert_eq!(AdaptiveTune::NONE.vlead(10.0), (1.0, 1.0));
        let t = AdaptiveTune { min_radius: Some(2.0), ..AdaptiveTune::NONE };
        assert_eq!(t.vlead(10.0), (1.0, 1.0));
        let t = AdaptiveTune { vlead_in: Some(0.0), vlead_out: Some(3.0), ..AdaptiveTune::NONE };
        assert_eq!((t.vlead(10.0), t.refusal()), ((0.0, 3.0), None));
        for v in [f64::NAN, f64::INFINITY, -0.5] {
            let i = AdaptiveTune { vlead_in: Some(v), ..AdaptiveTune::NONE };
            assert!(i.refusal().is_some_and(|w| w.starts_with("vertical lead-in radius")));
            let o = AdaptiveTune { vlead_out: Some(v), ..AdaptiveTune::NONE };
            assert!(o.refusal().is_some_and(|w| w.starts_with("vertical lead-out radius")));
        }
    }

    #[test]
    fn xy_lead_defaults_and_refusal() {
        assert!((AdaptiveTune::NONE.xy_lead(10.0) - 1.0).abs() < 1e-12, "0.1 D");
        let t = AdaptiveTune { min_radius: Some(2.0), ..AdaptiveTune::NONE };
        assert!((t.xy_lead(10.0) - 1.8).abs() < 1e-12, "0.9 of the minimum radius");
        let t = AdaptiveTune { min_radius: Some(2.0), xy_lead: Some(0.0), ..AdaptiveTune::NONE };
        assert_eq!((t.xy_lead(10.0), t.refusal()), (0.0, None));
        for v in [f64::NAN, f64::INFINITY, -0.5] {
            let t = AdaptiveTune { xy_lead: Some(v), ..AdaptiveTune::NONE };
            assert!(t.refusal().is_some_and(|w| w.starts_with("XY lead radius")));
        }
    }

    #[test]
    fn only_links_at_the_cut_feed_take_the_link_feed() {
        let at = |x: f64| Point3::new(x, 0.0, 0.0);
        let mut b = PathBuilder::new(at(0.0));
        let rows = [
            (None, 500.0, 500.0),
            (Some(MoveRole::Cut), 500.0, 500.0),
            (Some(MoveRole::Lead), 500.0, 500.0),
            (Some(MoveRole::FloorLink), 500.0, 3000.0),
            (Some(MoveRole::AwayLink), 500.0, 3000.0),
            (Some(MoveRole::FloorLink), 900.0, 900.0),
            (Some(MoveRole::Descent { in_air: false }), 500.0, 500.0),
        ];
        for (k, &(role, feed, _)) in rows.iter().enumerate() {
            b.set_role(role);
            b.push(MoveKind::Feed, at(k as f64 + 1.0), Some(feed));
        }
        let before = b.finish();
        let mut same = before.clone();
        AdaptiveTune::NONE.feed_links(&mut same, 500.0);
        assert_eq!(format!("{same:?}"), format!("{before:?}"), "no link feed, no change");
        let mut path = before;
        AdaptiveTune { link_feed: Some(3000.0), ..AdaptiveTune::NONE }.feed_links(&mut path, 500.0);
        let got: Vec<_> = path.moves.iter().map(|m| m.feed).collect();
        assert_eq!(got, rows.iter().map(|r| Some(r.2)).collect::<Vec<_>>());
    }
}
