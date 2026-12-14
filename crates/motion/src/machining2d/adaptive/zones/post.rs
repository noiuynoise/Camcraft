//! Posting a zone pass (`zones`): each walk of the trial is cut for real
//! on the stock, run on from the last walk or reached by a floor link,
//! and kept to the caller's crossing law: a chord that would cross a
//! walk already posted is not cut, its walk goes on as a new run past
//! it, and the chord's air joins the link between the runs. The swept
//! material leaves the standing region. Our own design.

use crate::geo2d::{Point2, Region};

use super::clear::{Shop, Stretch, Trial, Walk};
use super::path::{dist, simplify};
use super::{FloorRouter, LoadOracle, ZoneError, refuse};

/// Material thinner than this (mm) along a pass is a sliver, not standing.
const SLIVER: f64 = 0.01;
/// Dust (mm^2) dropped from the standing material.
const DUST: f64 = 1e-3;
/// The standing material's boundary is thinned to this (mm).
const THIN: f64 = 0.005;

/// The chords along a run its link may land past, at most.
const LAND_TRIES: usize = 6;

/// Where a run's start takes no link, it moves back along its air lead by
/// these (in tool radii): a run that begins beside its own material has no
/// place to land there, but the lead behind it has. Tried before the landings past the
/// start, which leave material standing.
const BACK_PER_R: [f64; 4] = [0.5, 1.0, 2.0, 4.0];

/// `lead` cut `back` (mm) before its end: what stays lead, and what is
/// walked; `None` where it is not that long.
fn cut_back(lead: &[Point2], back: f64) -> Option<(&[Point2], &[Point2])> {
    let mut run = 0.0;
    for k in (1..lead.len()).rev() {
        run += dist(lead[k - 1], lead[k]);
        if run >= back {
            return Some((&lead[..k], &lead[k - 1..]));
        }
    }
    None
}

/// `a` then `b` from its second point (`b` starts where `a` ends).
fn chain(a: &[Point2], b: &[Point2]) -> Vec<Point2> {
    let mut out = a.to_vec();
    out.extend(b.iter().skip(usize::from(!a.is_empty())).copied());
    out
}

impl<O: LoadOracle, F: FloorRouter<O>> Shop<'_, O, F> {
    /// Cut the trial's walks for real: each run on, or reached by a floor
    /// link; returns the links taken.
    pub(super) fn commit(&mut self, mut sts: Vec<Stretch>, t: Trial, label: &str) -> Result<usize, ZoneError> {
        let mut links = 0;
        let last = t.walks.last().map(|w| w.i);
        if let Some(spot) = t.entry {
            self.enter(spot, label);
        }
        for Walk { pts, on, lead, tail, .. } in t.walks {
            links += self.post_cutting(pts, on, &lead, &tail, true)?;
        }
        if let Some(why) = self.router.spent() {
            return refuse(format!("{label}: {why}"));
        }
        // A walk ending on a whole ring: the next ring may run on from it.
        self.prev = last.and_then(|i| sts.get_mut(i)).and_then(|st| st.ring.take());
        Ok(links)
    }

    /// The level's one descent, at `spot`.
    pub(super) fn enter(&mut self, spot: Point2, label: &str) {
        self.spot = Some(spot);
        self.router.entered(spot, self.ask.helix_r);
        self.notes.push(format!("{label}: one descent in the air at ({:.2}, {:.2}), lead-in from the open side", spot.x, spot.y));
    }

    /// Post the walk `pts` (`on`: it runs on from the last walk; `lead`
    /// and `tail`: its air before and after) run by run, each run's chords
    /// crossing no posted walk; returns the links taken.
    pub(super) fn post_runs(&mut self, pts: Vec<Point2>, on: bool, lead: &[Point2], tail: &[Point2]) -> Result<usize, ZoneError> {
        self.post_cutting(pts, on, lead, tail, false)
    }

    /// [`Shop::post_runs`]; with `cutting`, less the runs that cut nothing
    /// (not a lane's: its loops run on from one another).
    fn post_cutting(&mut self, mut pts: Vec<Point2>, on: bool, lead: &[Point2], tail: &[Point2], cutting: bool) -> Result<usize, ZoneError> {
        let mut links = 0;
        // The runs whose chords cross no posted walk; the air between
        // them rides the links.
        let mut runs = self.router.uncrossed(&mut pts);
        // A run cut off by a crossing that reads no stock is air too.
        if runs.len() > 1 && !self.walks.is_empty() {
            let mut fork = self.stock.clone();
            runs.retain(|&(a, b)| fork.walk(&pts[a..=b]).iter().any(|m| m.0 > self.ask.bite));
        }
        let n = runs.len();
        for (k, &(a, b)) in runs.iter().enumerate() {
            let run = &pts[a..=b];
            // What the snap or a crossing leaves of it that cuts nothing is
            // not walked (the trial's law for a stretch).
            if cutting && !(on && k == 0) && !self.walks.is_empty() && !self.cuts(run) {
                continue;
            }
            let lead = if k == 0 { chain(lead, &pts[..=a]) } else { pts[runs[k - 1].1..=a].to_vec() };
            let tail = if k + 1 == n { chain(&pts[b..], tail) } else { pts[b..=runs[k + 1].0].to_vec() };
            // A run no link reaches is left standing: the next pass
            // meets its material again, the rest reads what stays.
            let Some(l) = self.post(run, on && k == 0 && a == 0, &lead, cutting)? else {
                self.unlinked += 1;
                continue;
            };
            links += l;
            self.tail = tail;
        }
        self.prev = None;
        Ok(links)
    }

    /// Does the walk `pts` cut anything of the stock as it stands?
    fn cuts(&self, pts: &[Point2]) -> bool {
        self.stock.clone().walk(pts).iter().any(|m| m.0 > self.ask.bite)
    }

    /// Post the run `pts` (`on`: it runs on from the last walk; `lead`:
    /// its air before it); returns the links taken (0 or 1), `None` where
    /// no floor link reaches it (nothing posted).
    fn post(&mut self, pts: &[Point2], on: bool, lead: &[Point2], cutting: bool) -> Result<Option<usize>, ZoneError> {
        let mut links = 0;
        let mut longer: Option<Vec<Point2>> = None;
        let mut pts = pts;
        match self.walks.last().and_then(|w| w.last()).copied() {
            None => {
                self.walks.push(pts.to_vec());
                self.joins.push(None);
            }
            Some(at) if on || dist(at, pts[0]) <= 1e-9 => {
                if let Some(w) = self.walks.last_mut() {
                    w.extend(pts.iter().skip(1).copied());
                }
            }
            Some(at) => {
                // Landed on its start, else a chord or a few on (their air
                // joins the lead: a run past a dropped chord may start
                // where no link lands).
                let mut landed = self.router.link(self.stock, at, &self.tail, lead, pts).map(|l| (0, l));
                for b in BACK_PER_R {
                    if landed.is_some() {
                        break;
                    }
                    let Some((before, ridden)) = cut_back(lead, b * self.ask.r) else { break };
                    let mut run = chain(ridden, pts);
                    // Its chords cross no posted walk, as the run's own.
                    let whole = self.router.uncrossed(&mut run);
                    if whole.len() != 1 || whole[0] != (0, run.len() - 1) {
                        break;
                    }
                    landed = self.router.link(self.stock, at, &self.tail, &chain(before, &run[..1]), &run).map(|l| (0, l));
                    if landed.is_some() {
                        longer = Some(run);
                    }
                }
                if let Some(run) = &longer {
                    pts = run;
                }
                for j in 1..pts.len().saturating_sub(1).min(LAND_TRIES) {
                    // Not past all it cuts: that is not reached.
                    if landed.is_some() || (cutting && !self.cuts(&pts[j..])) {
                        break;
                    }
                    if let Some(link) = self.router.link(self.stock, at, &self.tail, &chain(lead, &pts[..=j]), &pts[j..]) {
                        landed = Some((j, link));
                        break;
                    }
                }
                let Some((j, link)) = landed else { return Ok(None) };
                pts = &pts[j..];
                links += 1;
                self.walks.push(pts.to_vec());
                self.joins.push(Some(link));
            }
        }
        self.router.keep(pts);
        for (load, at) in self.stock.walk(pts) {
            if load > self.worst.0 {
                self.worst = (load, at);
            }
        }
        // Swept a hair wide: the slivers the sweep's tessellation leaves
        // along a wall it rode are not material a pass must reach (the
        // stock reads what truly stands).
        let swept = Region::sweep(&[pts.to_vec()], self.ask.r + SLIVER)?;
        self.standing = simplify(&self.standing.difference(&swept)?.without_slivers(DUST), THIN)?;
        Ok(Some(links))
    }
}
