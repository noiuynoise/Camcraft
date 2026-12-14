//! The depth along a pass (`clear`): the full step wherever the load
//! allows, less only round the spots a trial reads over the load, eased
//! back to the step in levels either side. The standing material is grown
//! less far the deeper the pass, so a spot is eased by growing the
//! material near it further; the opening fairs the levels into one curve.
//! Offsets of the in-process stock (Held 1991), a local offset distance;
//! our own design.

use super::*;

/// Each level of depth is this share of the one before it.
const LEVEL: f64 = 0.9;
/// A spot's own level covers the material within this many tool radii of
/// the tool centre that read over the load ...
const CORE_PER_R: f64 = 1.0;
/// ... and each level up to the step this much (tool radii) further.
const RAMP_PER_R: f64 = 0.2;
/// Readings over the load this close (tool radii) are one spot.
pub(super) const SPOT_PER_R: f64 = 0.5;
/// The most levels one trial takes a spot down.
const DROP_MAX: usize = 6;
/// The levels deeper the next pass tries a spot.
const RELAX: usize = 2;
/// The trials eased before the whole pass is made shallower instead (the
/// last resort, counted in the notes).
const ROUNDS: usize = 10;
/// The share of its depth the whole pass keeps then.
const SHRINK: f64 = 0.7;

/// The spots eased, each a tool centre and its level, and the counts.
#[derive(Default)]
pub(in crate::machining2d::adaptive::zones) struct Eased {
    spots: Vec<(Point2, usize)>,
    trials: usize,
    shrunk: usize,
}

impl Eased {
    /// A new zone: its own spots and counts.
    pub(super) fn start(&mut self) {
        *self = Self::default();
    }

    /// What the zone `label` took, for the notes.
    pub(super) fn note(&self, label: &str) -> Option<String> {
        (self.trials > 0).then(|| format!("{label}: {} trials, {} times the whole pass made shallower", self.trials, self.shrunk))
    }

    /// The level at the tool centre `p`.
    fn level(&self, p: Point2, r: f64) -> usize {
        let up = |q: Point2| ((dist(p, q) - CORE_PER_R * r).max(0.0) / (RAMP_PER_R * r)).ceil() as usize;
        self.spots.iter().map(|&(q, l)| l.saturating_sub(up(q))).max().unwrap_or(0)
    }

    /// Ease the spot `at`, read `by` times the limit.
    fn ease(&mut self, at: Point2, by: f64, r: f64) -> usize {
        let drop = ((by.ln() / -LEVEL.ln()).ceil() as usize).clamp(1, DROP_MAX);
        let level = self.level(at, r) + drop;
        self.spots.retain(|&(q, l)| l > level || dist(q, at) > SPOT_PER_R * r);
        self.spots.push((at, level));
        level
    }

    /// The next pass tries each spot one level deeper.
    fn relax(&mut self) {
        for s in &mut self.spots {
            s.1 = s.1.saturating_sub(RELAX);
        }
        self.spots.retain(|s| s.1 > 0);
    }
}

impl Trial {
    /// Note `load` over the limit at `at`: one spot for readings within
    /// `near` of the last.
    pub(super) fn spot(&mut self, load: f64, at: Point2, near: f64) {
        match self.over.last_mut() {
            Some(s) if dist(s.1, at) <= near => {
                if load > s.0 {
                    *s = (load, at);
                }
            }
            _ => self.over.push((load, at)),
        }
    }
}

/// The opening of `free` by `fil`, kept inside what it opened (the
/// offsets' arcs may bulge past it by their tolerance). Grown a hair
/// first, so where it rides the edge of the free centres it is that edge,
/// vertex for vertex: every pass rides a wall on the same chords, and no
/// two cross by a rounding.
fn opening(free: Region, fil: f64) -> Result<Region, ZoneError> {
    if fil > 0.0 { Ok(free.offset(-fil)?.offset(fil + SNAP)?.intersect(&free)?) } else { Ok(free) }
}

impl<O: LoadOracle, F: FloorRouter<O>> Shop<'_, O, F> {
    /// The standing material grown by `grow` (by `offset`), further round
    /// the spots eased.
    pub(in crate::machining2d::adaptive::zones) fn grown(&self, grow: f64, offset: impl Fn(&Region, f64) -> Result<Region, ZoneError>) -> Result<Region, ZoneError> {
        let mut out = offset(&self.standing, grow)?;
        let (r, spots) = (self.ask.r, &self.eased.spots);
        let depth = r - grow;
        for k in 1..=spots.iter().map(|s| s.1).max().unwrap_or(0) {
            let mut round = Region::empty();
            for up in 0..=spots.iter().map(|s| s.1).max().unwrap_or(0) - k {
                let at: Vec<Vec<Point2>> = spots.iter().filter(|s| s.1 == k + up).map(|s| vec![s.0]).collect();
                if !at.is_empty() {
                    round = round.union(&Region::sweep(&at, r * (CORE_PER_R + RAMP_PER_R * up as f64))?)?;
                }
            }
            let near = self.standing.intersect(&round)?;
            if !near.is_empty() {
                out = out.union(&offset(&near, r - depth * LEVEL.powi(k as i32))?)?;
            }
        }
        Ok(out)
    }

    /// The free centres of a pass: the legal centres less the standing
    /// material grown by `grow`, less the spots held, opened by `fil`.
    pub(super) fn free(&self, grow: f64, fil: f64) -> Result<Region, ZoneError> {
        let mut free = self.inner.difference(&self.grown(grow, |g, by| Ok(g.offset(by)?))?)?;
        if !self.holds.is_empty() {
            free = free.difference(&self.holds)?;
        }
        free = opening(free, fil)?;
        let strips = self.trails(&free, fil)?;
        if !strips.is_empty() {
            free = opening(free.difference(&strips)?, fil)?;
        }
        Ok(free)
    }

    /// The pass at fillet `fil` that holds the load: the full step deep,
    /// less round the spots over it, holding the tool off each spot no
    /// depth holds; `None` when no pass cuts.
    #[allow(clippy::type_complexity)] // the stretches and their trial
    pub(super) fn choose(&mut self, m: &Region, fil: f64) -> Result<Option<(Vec<Stretch>, Trial)>, ZoneError> {
        let r = self.ask.r;
        let (near, bite) = (self.standing.offset(r + NEAR)?, m.offset(r - BITE)?);
        self.eased.relax();
        let least = MIN_DEPTH_PER_R * r;
        let (mut depth, mut rounds) = (self.ask.step, 0usize);
        loop {
            let sts = self.stretches((&near, &bite), depth, fil)?;
            if sts.is_empty() {
                return Ok(None);
            }
            let t = self.trial(&sts)?;
            self.eased.trials += 1;
            if t.worst.0 <= self.ask.limit {
                self.depth = depth;
                return Ok(Some((sts, t)));
            }
            rounds += 1;
            if rounds > ROUNDS && depth * SHRINK >= least {
                rounds = 0;
                depth *= SHRINK;
                self.eased.shrunk += 1;
                self.eased.spots.clear();
                continue;
            }
            for &(load, at) in &t.over {
                let level = self.eased.ease(at, load / self.ask.limit, r);
                if depth * LEVEL.powi(level as i32) >= least {
                    continue;
                }
                // No depth holds here: the tool is held off the spot (its
                // corner crumb is left).
                if self.nholds >= MAX_HOLDS {
                    return refuse(format!("cannot hold the load near ({:.2}, {:.2}) after {MAX_HOLDS} held spots", at.x, at.y));
                }
                self.nholds += 1;
                self.holds = self.holds.union(&Region::sweep(&[vec![at]], (HOLD_PER_R * r).max(self.ask.tune.min_radius.unwrap_or(0.0)))?)?;
                self.eased.spots.retain(|s| dist(s.0, at) > SPOT_PER_R * r);
            }
        }
    }
}
