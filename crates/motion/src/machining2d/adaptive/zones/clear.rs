//! Clearing one zone (`zones`): each pass is the edge of the free
//! centres - the legal centres less the standing material grown by the
//! tool radius less the pass depth, opened by a staged fillet - walked
//! climb, cut only where its disc meets the zone's material. Each pass is
//! walked on a clone of the stock first; over the load its depth shrinks
//! and it is tried again; where no depth holds, the tool centre is held
//! off the spot (the corner crumb is left, never overloaded). Closed
//! rings run on as one spiral (`turn`); every other pass is reached by a floor
//! link. A pass keeps to the tool's front: a stretch the tool reaches
//! only round standing material or out of the legal centres stands for a
//! later pass. Offset pocketing from the in-process stock (Held 1991; Stori &
//! Wright 2000), the opening of Serra 1982; our own design.

use crate::geo2d::{Point2, Region, RingClip};

mod rate;
use rate::{bites, projected, trim};
use super::path::{Ring, densify, dist, length, nearest_on};
use super::{Ask, FloorRouter, LoadOracle, Map, ZoneError, refuse};

/// The fillet stages, in tool radii: big first (the corners held back),
/// none last.
const FILLETS: [f64; 5] = [1.5, 1.0, 0.5, 0.15, 0.0];
/// A depth over the load is tried again this much smaller ...
const SHRINK: f64 = 0.7;
/// ... down to this share of the tool radius (at a low load a pass into
/// the concave front a bigger fillet left holds only a few hundredths of
/// a millimetre deep).
const MIN_DEPTH_PER_R: f64 = 0.01;
/// A pass's ends stand this far (mm) past the tool radius off the
/// standing material: its rim reads none there.
const NEAR: f64 = 0.3;
/// A pass cuts the zone where its disc reaches within this (mm) of it.
const BITE: f64 = 0.02;
/// Air on a ring shorter than this many radii is ridden at the floor.
const RIDE_PER_R: f64 = 1.0;
/// The air lead and tail (mm) a link lands on and leaves along.
const LEAD: f64 = 3.0;
/// Air (mm) a trimmed pass keeps before and after its biting run.
const PAD: f64 = 0.5;
/// The opening is grown this much (mm, past the offsets' arc
/// tolerance) before it is cut back to the free centres.
const SNAP: f64 = 0.02;
/// The longest segment of a pass (mm).
pub(super) const SEG: f64 = 1.0;
/// Caps: passes a zone, spots held off a zone (never hang).
const MAX_PASSES: usize = 400;
const MAX_HOLDS: usize = 120;
/// A zone's clearing rate is read over this many passes of one fillet
/// stage; a zone whose projected passes stay over [`OVER_CAP`] times the
/// cap for this many passes in a row is refused then, not walked to the
/// cap (a ring round an island entered from one side clears a sliver a
/// pass: it ran for minutes, projected to leave 40 to 60% of the ring at
/// the cap, #6102).
const RATE_PASSES: usize = 8;
/// The projection is the passes so far plus the material standing over
/// the rate. Measured (4 mm tool, default load): a 15 x 100 mm channel
/// entered from its end peaks at 1.18 x the cap and is cleared within
/// it; a 15 x 200 mm channel stays over 2.28 x and leaves 58% at the
/// cap; the ring round an island reads 1.9 to 3.6 x once the front is in
/// its arms (1.9 to 2.2 x in the app's run). A projection is not a
/// bound: the bar sits about 25 to 30% from the readings on each side.
const OVER_CAP: f64 = 1.5;
/// ... and not where less than this share of the zone stands (the
/// crumbs of its corners, which no pass takes).
const LEFT_SHARE: f64 = 0.02;
/// A held spot's radius, in tool radii.
const HOLD_PER_R: f64 = 0.3;
/// Material under this (mm^2) is cleared; a pass taking less makes no
/// progress.
const DONE_AREA: f64 = 0.05;
const PROGRESS: f64 = 0.01;
/// One stretch of a pass: its walk, the air before and after it, and
/// its ring when it is a whole closed ring.
pub(super) struct Stretch {
    pub pts: Vec<Point2>,
    lead: Vec<Point2>,
    tail: Vec<Point2>,
    pub ring: Option<Ring>,
}

/// One walk of a pass on trial: its points, whether it runs on from the
/// last ring, its stretch, and the air before and after it.
pub(super) struct Walk {
    pub pts: Vec<Point2>,
    pub on: bool,
    pub i: usize,
    pub lead: Vec<Point2>,
    pub tail: Vec<Point2>,
}

/// A pass on trial: its walks in cut order, the worst load and where.
pub(super) struct Trial {
    pub walks: Vec<Walk>,
    pub worst: (f64, Point2),
    pub entry: Option<Point2>,
    pub dbg: Vec<Vec<(f64, f64, f64)>>,
}

/// The zone plan's state: the stock, the router, the material standing,
/// the walks so far.
pub(super) struct Shop<'a, O, F: FloorRouter<O>> {
    pub map: &'a Map,
    pub ask: &'a Ask,
    pub stock: &'a mut O,
    pub router: &'a mut F,
    pub standing: Region,
    pub room: Region,
    /// The legal centres a micron inside their edge: every pass point is
    /// strictly legal, not on the edge by the offsets' rounding.
    pub inner: Region,
    pub holds: Region,
    pub nholds: usize,
    /// The lanes posted: each one's line as far as its loops went, and its
    /// band's half-width.
    pub slots: Vec<(Vec<Point2>, f64)>,
    /// Runs no floor link reached: left standing (the rest reads them).
    pub unlinked: usize,
    /// The depth the last pass held (mm).
    pub depth: f64,
    pub walks: Vec<Vec<Point2>>,
    pub joins: Vec<Option<F::Link>>,
    pub spot: Option<Point2>,
    pub tail: Vec<Point2>,
    pub prev: Option<Ring>,
    pub worst: (f64, Point2),
    pub notes: Vec<String>,
}

impl<O: LoadOracle, F: FloorRouter<O>> Shop<'_, O, F> {
    fn at(&self) -> Option<Point2> {
        self.walks.last().and_then(|w| w.last()).copied()
    }

    /// The free centres of a pass: the legal centres less the standing
    /// material grown by `grow`, less the spots held, opened by `fil`.
    fn free(&self, grow: f64, fil: f64) -> Result<Region, ZoneError> {
        let mut free = self.inner.difference(&self.standing.offset(grow)?)?;
        if !self.holds.is_empty() {
            free = free.difference(&self.holds)?;
        }
        if fil > 0.0 {
            // The opening, kept inside what it opened (the offsets' arcs
            // may bulge past it by their tolerance). Grown a hair first,
            // so where it rides the edge of the free centres it is that
            // edge, vertex for vertex: every pass rides a wall on the same
            // chords, and no two cross by a rounding.
            free = free.offset(-fil)?.offset(fil + SNAP)?.intersect(&free)?;
        }
        Ok(free)
    }

    /// The stretches of the pass `depth` off the standing material with
    /// fillet `fil`, that cut the zone material `m`.
    fn stretches(&self, (near, bite): (&Region, &Region), depth: f64, fil: f64) -> Result<Vec<Stretch>, ZoneError> {
        let r = self.ask.r;
        let free = match self.ask.tune.min_radius {
            Some(rho) => self.free_round(r - depth, fil, rho)?,
            None => self.free(r - depth, fil)?,
        };
        let mut out = Vec::new();
        for l in free.loops() {
            // Free on the left: the material on the right, climb.
            let mut pts = l.points().to_vec();
            if !self.ask.climb {
                pts.reverse();
            }
            let Some(ring) = Ring::new(&pts) else { continue };
            match near.clip_ring(&pts, true)? {
                RingClip::Whole => {
                    if bites(bite, &pts)? {
                        out.push(Stretch { pts: Vec::new(), lead: Vec::new(), tail: Vec::new(), ring: Some(ring) });
                    }
                }
                RingClip::Pieces(ps) => self.open(&ring, &ps, bite, &mut out)?,
            }
        }
        Ok(out)
    }

    /// The open stretches of `ring` (its pieces `ps` near the material),
    /// short air between them ridden, each with its lead and tail.
    fn open(&self, ring: &Ring, ps: &[Vec<Point2>], bite: &Region, out: &mut Vec<Stretch>) -> Result<(), ZoneError> {
        let l = ring.len();
        let mut iv: Vec<(f64, f64)> = ps.iter().filter(|p| p.len() >= 2).map(|p| (ring.param(p[0]), length(p))).map(|(s, n)| (s, s + n)).collect();
        iv.sort_by(|a, b| a.0.total_cmp(&b.0));
        let ride = RIDE_PER_R * self.ask.r;
        let mut merged: Vec<(f64, f64)> = Vec::new();
        for (s0, s1) in iv {
            match merged.last_mut() {
                Some(last) if s0 - last.1 < ride => last.1 = last.1.max(s1),
                _ => merged.push((s0, s1)),
            }
        }
        if merged.len() > 1
            && let (Some(&first), Some(&last)) = (merged.first(), merged.last())
            && first.0 + l - last.1 < ride
        {
            merged.pop();
            merged[0] = (last.0, first.1 + l);
        }
        let n = merged.len();
        for (k, &(s0, s1)) in merged.iter().enumerate() {
            let before = if n == 1 { l - (s1 - s0) } else { s0 - merged[(k + n - 1) % n].1 };
            let after = if n == 1 { l - (s1 - s0) } else { merged[(k + 1) % n].0 - s1 };
            let (before, after) = (before.rem_euclid(l).min(LEAD), after.rem_euclid(l).min(LEAD));
            let pts = densify(&ring.sub(s0, s1), SEG);
            if pts.len() < 2 || !bites(bite, &pts)? {
                continue;
            }
            out.push(Stretch { pts, lead: ring.sub(s0 - before, s0), tail: ring.sub(s1, s1 + after), ring: None });
        }
        Ok(())
    }

    /// Walk the stretches on a clone of the stock, nearest first.
    fn trial(&self, sts: &[Stretch]) -> Result<Trial, ZoneError> {
        let mut fork = self.stock.clone();
        let mut t = Trial { walks: Vec::new(), worst: (0.0, Point2::default()), entry: None, dbg: Vec::new() };
        let mut here = self.at();
        let mut prev = self.prev.as_ref();
        let mut todo: Vec<usize> = (0..sts.len()).collect();
        let near = if sts.iter().any(|s| s.ring.is_some()) { Some(self.standing.offset(self.ask.r + NEAR)?) } else { None };
        while !todo.is_empty() {
            // Nearest the tool; before the descent, nearest the air.
            let key = |i: usize| {
                let s = &sts[i];
                let p0 = s.ring.as_ref().map_or_else(|| s.pts[0], |r| here.map_or(r.at(0.0), |h| r.at(r.param(h))));
                match here {
                    Some(h) => dist(h, p0),
                    None if self.room.contains(p0) => 0.0,
                    None => nearest_on(&self.room, p0).map_or(f64::INFINITY, |q| dist(q, p0)),
                }
            };
            // A stretch on another front than the tool (`far`) is taken
            // only as a pass's first walk, when no stretch near the tool
            // is left; else it stands for a later pass (bug 3, #6102).
            let mut near_ks = Vec::with_capacity(todo.len());
            for (k, &i) in todo.iter().enumerate() {
                let far = match here {
                    Some(h) if sts[i].ring.is_none() => self.far(h, sts[i].pts[0])?,
                    _ => false,
                };
                if !far {
                    near_ks.push(k);
                }
            }
            let pick = |ks: &mut dyn Iterator<Item = usize>| ks.min_by(|&a, &b| key(todo[a]).total_cmp(&key(todo[b])));
            let k = match pick(&mut near_ks.iter().copied()) {
                Some(k) => k,
                None if t.walks.is_empty() => pick(&mut (0..todo.len())).unwrap_or(0),
                None => break,
            };
            let i = todo.remove(k);
            // A whole ring runs on from the last one where the tool is on it.
            let turned = match (prev, &sts[i].ring, here) {
                (Some(p), Some(ring), Some(h)) => self.run_on(&fork, p, ring, h)?,
                _ => None,
            };
            let on = turned.is_some();
            let mut pts = match turned {
                Some(pts) => pts,
                None => match self.walk_of(&sts[i], here, near.as_ref())? {
                    Some(pts) => pts,
                    None => continue,
                },
            };
            if self.spot.is_none() && t.entry.is_none() {
                // The level's descent, in the air nearest this pass.
                let (spot, led) = self.first(&fork, &sts[i], near.as_ref(), pts)?;
                pts = led;
                t.entry = Some(spot);
            }
            let marks = fork.walk(&pts);
            t.dbg.push(pts.iter().skip(1).zip(&marks).map(|(p, m)| (p.x, p.y, m.0)).collect());
            for &(load, at) in &marks {
                if load > t.worst.0 {
                    t.worst = (load, at);
                }
            }
            let mut w = Walk { pts, on, i, lead: sts[i].lead.clone(), tail: sts[i].tail.clone() };
            if sts[i].ring.is_none() && !(self.spot.is_none() && t.walks.is_empty()) && !trim(&mut w, &marks, self.ask.bite) {
                // It cuts nothing: not walked.
                continue;
            }
            let pts = &w.pts;
            here = pts.last().copied();
            // Only the pass's first walk runs on from the last ring.
            prev = None;
            t.walks.push(w);
        }
        Ok(t)
    }

    /// Clear the zone `z` (`label` names it in the notes).
    pub(super) fn clear(&mut self, z: &Region, label: &str) -> Result<(), ZoneError> {
        let (r, mut fi, mut passes, mut links) = (self.ask.r, 0usize, 0usize, 0usize);
        let widest = self.widest_fillet(z)?;
        while fi + 1 < FILLETS.len() && FILLETS[fi] * r > widest {
            fi += 1;
        }
        self.depth = self.ask.step;
        // Spots held are the zone's own: its crumbs, left to the zones
        // after it (a spot held at a neck's end would close the neck).
        self.holds = Region::empty();
        let area = z.area();
        // The material each pass of this fillet stage took (mm^2).
        let mut taken: Vec<f64> = Vec::new();
        // The passes in a row whose projection was over the cap.
        let mut over = 0usize;
        for _ in 0..MAX_PASSES {
            let m = z.intersect(&self.standing)?;
            let before = m.area();
            if before < DONE_AREA || fi >= FILLETS.len() {
                break;
            }
            let Some((sts, t)) = self.choose(&m, FILLETS[fi] * r)? else {
                fi += 1;
                (taken, over) = (Vec::new(), 0);
                continue;
            };
            passes += 1;
            links += self.commit(sts, t, label)?;
            let after = z.intersect(&self.standing)?.area();
            if before - after < PROGRESS {
                fi += 1;
                (taken, over) = (Vec::new(), 0);
                continue;
            }
            taken.push(before - after);
            over = match projected(&taken, after, area, passes) {
                Some(p) if p.0 > OVER_CAP * MAX_PASSES as f64 => over + 1,
                _ => 0,
            };
            if over >= RATE_PASSES
                && let Some((total, rate)) = projected(&taken, after, area, passes)
            {
                return refuse(format!(
                    "would need about {total:.0} passes to clear {label}, over {OVER_CAP} x its cap of {MAX_PASSES} ({after:.0} mm^2 stands after {passes} passes, at {rate:.1} mm^2 a pass over the last {RATE_PASSES})"
                ));
            }
        }
        self.notes.push(format!("{label}: {passes} passes, {links} floor links between them"));
        Ok(())
    }

    /// The deepest pass at fillet `fil` that holds the load, holding the
    /// tool off each spot no depth holds; `None` when no pass cuts.
    #[allow(clippy::type_complexity)] // the stretches and their trial
    fn choose(&mut self, m: &Region, fil: f64) -> Result<Option<(Vec<Stretch>, Trial)>, ZoneError> {
        let r = self.ask.r;
        let (near, bite) = (self.standing.offset(r + NEAR)?, m.offset(r - BITE)?);
        // One step deeper than the last pass held, at most the step.
        let mut depth = (self.depth / SHRINK).min(self.ask.step);
        {
            let sts = self.stretches((&near, &bite), self.ask.step, fil)?;
            if !sts.is_empty() {
                let t = self.trial(&sts)?;
                let st: Vec<Vec<(f64, f64)>> = self.standing.loops().iter().map(|l| l.points().iter().map(|p| (p.x, p.y)).collect()).collect();
                eprintln!("VDBG {{\"fil\":{fil},\"last\":{},\"start\":{depth},\"st\":{},\"w\":{}}}", self.depth, format!("{st:?}").replace('(', "[").replace(')', "]"), format!("{:?}", t.dbg).replace('(', "[").replace(')', "]"));
            }
        }
        loop {
            let sts = self.stretches((&near, &bite), depth, fil)?;
            if sts.is_empty() {
                return Ok(None);
            }
            let t = self.trial(&sts)?;
            if t.worst.0 <= self.ask.limit {
                self.depth = depth;
                eprintln!("VDBG {{\"held\":{depth},\"hold\":{}}}", self.nholds);
                return Ok(Some((sts, t)));
            }
            if depth * SHRINK >= MIN_DEPTH_PER_R * r {
                depth *= SHRINK;
                continue;
            }
            // No depth holds here: the tool is held off the spot (its
            // corner crumb is left), tried again at this depth.
            let at = t.worst.1;
            if self.nholds >= MAX_HOLDS {
                return refuse(format!("cannot hold the load near ({:.2}, {:.2}) after {MAX_HOLDS} held spots", at.x, at.y));
            }
            self.nholds += 1;
            self.holds = self.holds.union(&Region::sweep(&[vec![at]], (HOLD_PER_R * r).max(self.ask.tune.min_radius.unwrap_or(0.0)))?)?;
        }
    }
}
