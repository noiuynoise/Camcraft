//! Clearing one zone (`zones`): each pass is the edge of the free
//! centres - the legal centres less the standing material grown by the
//! tool radius less the pass depth, opened by a staged fillet - walked
//! climb, cut only where its disc meets the zone's material. Each pass is
//! walked on a clone of the stock first; over the load its depth shrinks
//! and it is tried again; where no depth holds, the tool centre is held
//! off the spot (the corner crumb is left, never overloaded). Closed
//! rings morph into one spiral; every other pass is reached by a floor
//! link. Offset pocketing from the in-process stock (Held 1991; Stori &
//! Wright 2000), the opening of Serra 1982; our own design.

use crate::geo2d::{Point2, Region, RingClip};

use super::path::{Ring, densify, dist, length, morph, nearest_on};
use super::{Ask, FloorRouter, LoadOracle, Map, ZoneError, entry, refuse};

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
const SEG: f64 = 1.0;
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
/// A closed ring reached by a link is approached from inside the free
/// centres: this many starts tried, stepping this far (mm), this often.
const APPROACH_STARTS: usize = 16;
const APPROACH_STEP: f64 = 0.25;
const APPROACH_STEPS: usize = 40;

/// One stretch of a pass: its walk, the air before and after it, and
/// its ring when it is a whole closed ring.
pub(super) struct Stretch {
    pts: Vec<Point2>,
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

    /// The stretches of the pass `depth` off the standing material with
    /// fillet `fil`, that cut the zone material `m`.
    fn stretches(&self, (near, bite): (&Region, &Region), depth: f64, fil: f64) -> Result<Vec<Stretch>, ZoneError> {
        let r = self.ask.r;
        let mut free = self.inner.difference(&self.standing.offset(r - depth)?)?;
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

    /// The walk of stretch `st` from `here` (the last ring `prev` when the
    /// tool is on it): a closed ring from its point nearest the tool,
    /// morphed out of the last ring where the walk runs on from it, else
    /// entered from an approach point inside the free centres whose rim
    /// is clear of the material (`near`: the material grown past the rim);
    /// `None` where no approach is (a free pocket enclosed by material).
    fn walk_of(&self, st: &Stretch, here: Option<Point2>, prev: Option<&Ring>, near: Option<&Region>) -> Result<Option<(Vec<Point2>, bool)>, ZoneError> {
        let Some(ring) = &st.ring else { return Ok(Some((st.pts.clone(), false))) };
        let Some(h) = here else { return Ok(Some((densify(&ring.sub(0.0, ring.len()), SEG), false))) };
        if let Some(p) = prev {
            // The turn blends two rings point by point: where both ride a
            // wall's arc at different places its chords cut the arc, so a
            // turn that leaves the legal centres is not taken (the ring is
            // approached and linked instead).
            let turn = densify(&morph(p, ring, h), SEG);
            if entry::within(&self.map.legal, &turn)? {
                return Ok(Some((turn, true)));
            }
        }
        let Some(near) = near else { return Ok(None) };
        let s0 = ring.param(h);
        let n = APPROACH_STARTS;
        for k in 0..n {
            // Starts tried from the nearest the tool, both ways round.
            let off = k.div_ceil(2) as f64 * ring.len() / n as f64 * if k % 2 == 0 { 1.0 } else { -1.0 };
            let s = s0 + off;
            let (p, a, b) = (ring.at(s), ring.at(s - 0.05), ring.at(s + 0.05));
            let t = dist(a, b);
            if t <= 1e-9 {
                continue;
            }
            // Free on the left of the ring.
            let nrm = Point2::new(-(b.y - a.y) / t, (b.x - a.x) / t);
            for j in 1..=APPROACH_STEPS {
                let q = Point2::new(p.x + nrm.x * APPROACH_STEP * j as f64, p.y + nrm.y * APPROACH_STEP * j as f64);
                if !self.map.legal.contains(q) || self.holds.contains(q) || !entry::inside(&self.map.legal, q, p)? {
                    break;
                }
                if !near.contains(q) {
                    let mut pts = vec![q];
                    pts.extend(ring.sub(s, s + ring.len()));
                    return Ok(Some((densify(&pts, SEG), false)));
                }
            }
        }
        // Else from anywhere in the free centres clear of the material:
        // the shortest straight approach (a ring in a narrow lane, whose
        // normals meet its far side first).
        let mut clear = self.inner.difference(&near.offset(APPROACH_STEP)?)?;
        if !self.holds.is_empty() {
            clear = clear.difference(&self.holds)?;
        }
        if let Some((q, s)) = entry::approach(ring, &clear, &self.map.legal)? {
            let mut pts = vec![q];
            pts.extend(ring.sub(s, s + ring.len()));
            return Ok(Some((densify(&pts, SEG), false)));
        }
        // Enclosed by material: not reached yet.
        Ok(None)
    }

    /// Walk the stretches on a clone of the stock, nearest first.
    fn trial(&self, sts: &[Stretch]) -> Result<Trial, ZoneError> {
        let mut fork = self.stock.clone();
        let mut t = Trial { walks: Vec::new(), worst: (0.0, Point2::default()), entry: None };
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
            let k = (0..todo.len()).min_by(|&a, &b| key(todo[a]).total_cmp(&key(todo[b]))).unwrap_or(0);
            let i = todo.remove(k);
            let Some((mut pts, on)) = self.walk_of(&sts[i], here, prev, near.as_ref())? else { continue };
            if self.spot.is_none() && t.entry.is_none() {
                // The level's descent, in the air nearest this pass.
                let Some((spot, start)) = entry::descent(&self.room, self.ask, pts[0]) else {
                    return refuse("has no room for the descent in the air near its first pass");
                };
                if !entry::inside(&self.map.legal, start, pts[0])? {
                    return refuse(format!("cannot lead in straight from the descent at ({:.2}, {:.2})", spot.x, spot.y));
                }
                pts.insert(0, start);
                t.entry = Some(spot);
            }
            let marks = fork.walk(&pts);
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
        loop {
            let sts = self.stretches((&near, &bite), depth, fil)?;
            if sts.is_empty() {
                return Ok(None);
            }
            let t = self.trial(&sts)?;
            if t.worst.0 <= self.ask.limit {
                self.depth = depth;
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
            self.holds = self.holds.union(&Region::sweep(&[vec![at]], HOLD_PER_R * r)?)?;
        }
    }
}

/// The passes a zone of `area` would take in all, after `passes` with
/// `left` (mm^2) standing, at the mean material a pass took over the
/// last [`RATE_PASSES`] of `taken`, with that rate; `None` before that
/// many passes, or with less than [`LEFT_SHARE`] of the zone standing.
fn projected(taken: &[f64], left: f64, area: f64, passes: usize) -> Option<(f64, f64)> {
    let last = taken.get(taken.len().checked_sub(RATE_PASSES)?..)?;
    let rate = last.iter().sum::<f64>() / RATE_PASSES as f64;
    (left > LEFT_SHARE * area && rate > 0.0).then(|| (passes as f64 + left / rate, rate))
}

/// Does `pts` come within the bite region anywhere?
fn bites(bite: &Region, pts: &[Point2]) -> Result<bool, ZoneError> {
    if pts.iter().any(|&p| bite.contains(p)) {
        return Ok(true);
    }
    Ok(!bite.clip_polyline(pts, true)?.is_empty())
}

/// Trim the open walk `w` to its biting run (`marks`: its segments'
/// loads; over `bite` cuts) and [`PAD`] of air either side; the air cut
/// off joins its lead and tail. `false` where nothing of it bites.
fn trim(w: &mut Walk, marks: &[(f64, Point2)], bite: f64) -> bool {
    let (Some(first), Some(last)) = (marks.iter().position(|m| m.0 > bite), marks.iter().rposition(|m| m.0 > bite)) else { return false };
    let mut a = first;
    while a > 0 && length(&w.pts[a..=first]) < PAD {
        a -= 1;
    }
    let mut b = last + 1;
    while b + 1 < w.pts.len() && length(&w.pts[last + 1..=b]) < PAD {
        b += 1;
    }
    if a > 0 {
        if w.lead.is_empty() {
            w.lead = w.pts[..=a].to_vec();
        } else {
            w.lead.extend_from_slice(&w.pts[1..=a]);
        }
    }
    if b + 1 < w.pts.len() {
        let mut tail = w.pts[b..].to_vec();
        tail.extend(w.tail.iter().skip(1).copied());
        w.tail = tail;
    }
    w.pts = w.pts[a..=b].to_vec();
    true
}

#[cfg(test)]
mod projection_tests {
    use super::*;

    /// The readings of #6102 (a 4 mm tool at the default load): the
    /// 15 x 100 mm channel at pass 8, near its peak (it is cleared within
    /// the cap), is under the bar; the 15 x 200 mm channel (58% standing
    /// at the cap) and the ring round an island in the app's run are
    /// over it.
    #[test]
    fn the_projection_bar_sits_between_the_cleared_and_the_stranded_zones() {
        let bar = OVER_CAP * MAX_PASSES as f64;
        let read = |rate: f64, left: f64, area: f64, passes: usize| projected(&[rate; RATE_PASSES], left, area, passes).map(|p| p.0);
        assert!(read(3.2, 1471.0, 1500.0, 8).is_some_and(|p| p < bar), "the cleared channel");
        assert!(read(3.15, 2974.2, 3000.0, 8).is_some_and(|p| p > bar), "the stranded channel");
        assert!(read(5.7, 4300.0, 5694.0, 85).is_some_and(|p| p > bar), "the ring");
        assert_eq!(read(0.01, 10.0, 5694.0, 300), None, "corner crumbs");
        assert_eq!(projected(&[3.2; RATE_PASSES - 1], 1471.0, 1500.0, 7), None, "too few passes");
    }
}
