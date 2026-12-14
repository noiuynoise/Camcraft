//! Where a run of a zone pass is landed on (`post`), in order: a lifted
//! link onto its start; onto its air lead before the start, the rest of the
//! lead walked at the floor (the pass was planned on cells, so a film may
//! stand on the last of its lead: walked, it is cut like any stock); onto a
//! chord or a few past the start, which leaves material standing, so never
//! past all the run cuts; and last the link over the retract plane onto the
//! same spots. Where links lift over what stands in their way (the default,
//! `WhenBlocked::Lift`), each spot is tried low and then over the top before
//! the next. A run is left uncut only where none of them is proved. Our
//! own design.

use crate::geo2d::Point2;

use super::clear::Shop;
use super::path::{densify, dist};
use super::post::chain;
use super::{FloorRouter, LoadOracle};

/// The chords along a run its link may land past, at most.
const LAND_TRIES: usize = 6;

/// How far back along its lead a run may start, in tool radii, and the step
/// between the starts tried, in tool radii: each next one lies half as far
/// again, as the stretch added is walked at the floor.
const EARLY_RADII: f64 = 4.0;
const EARLY_STEP: f64 = 0.05;

impl<O: LoadOracle, F: FloorRouter<O>> Shop<'_, O, F> {
    /// The link from `at` onto the run `pts` with the air `lead`, and the
    /// run as it is then cut (`cutting`: a run that must cut); `None` where
    /// no link is proved.
    pub(super) fn land(&mut self, at: Point2, pts: &[Point2], lead: &[Point2], cutting: bool) -> Option<(Vec<Point2>, F::Link)> {
        if let Some(link) = self.router.link(self.stock, at, &self.tail, lead, pts) {
            return Some((pts.to_vec(), link));
        }
        let lifts = self.router.lifts_first();
        if lifts && let Some(link) = self.router.over(self.stock, at, lead, pts) {
            return Some((pts.to_vec(), link));
        }
        // The air of the chords landed past joins the lead: a run past a
        // dropped chord may start where no link lands.
        let past = (1..pts.len().saturating_sub(1).min(LAND_TRIES)).take_while(|&j| !cutting || self.cuts(&pts[j..])).map(|j| (chain(lead, &pts[..=j]), pts[j..].to_vec()));
        let spots: Vec<_> = self.early(pts, lead).into_iter().chain(past).collect();
        for (lead, run) in &spots {
            if let Some(link) = self.router.link(self.stock, at, &self.tail, lead, run) {
                return Some((run.clone(), link));
            }
            if lifts && let Some(link) = self.router.over(self.stock, at, lead, run) {
                return Some((run.clone(), link));
            }
        }
        if lifts {
            return None;
        }
        std::iter::once((lead.to_vec(), pts.to_vec())).chain(spots).find_map(|(lead, run)| self.router.over(self.stock, at, &lead, &run).map(|link| (run, link)))
    }

    /// `pts` started back along its `lead`, nearest first, with the lead left
    /// before it: those that cross no posted walk and hold the load.
    fn early(&self, pts: &[Point2], lead: &[Point2]) -> Vec<(Vec<Point2>, Vec<Point2>)> {
        let lead = densify(lead, EARLY_STEP * self.ask.r);
        let last = lead.len().saturating_sub(1);
        let mut out = Vec::new();
        let (mut back, mut at, mut run) = (1usize, last, 0.0);
        while back <= last {
            while at > last - back {
                run += dist(lead[at - 1], lead[at]);
                at -= 1;
            }
            if run > EARLY_RADII * self.ask.r {
                break;
            }
            back += (back / 2).max(1);
            let mut walk = chain(&lead[at..], pts);
            let runs = self.router.uncrossed(&mut walk);
            // The stretch added is a cut: it keeps the load limit.
            let holds = || self.stock.clone().walk(&lead[at..]).iter().all(|x| x.0 <= self.ask.limit);
            if runs == [(0, walk.len().saturating_sub(1))] && holds() {
                out.push((lead[..=at].to_vec(), walk));
            }
        }
        out
    }
}
