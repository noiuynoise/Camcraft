//! Trochoidal lanes of a zone (`zones`, the Trochoidal method): where the
//! zone's cutter centres form a channel, its medial line is a lane (the
//! centres offset inward by most of their half-width leave a thin strip
//! about it: the grassfire picture, Blum 1967; Held 1991, "On the
//! Computational Geometry of Pocket Machining"). Loops advance along the
//! lane from its open end, each a front arc across the lane's band cut
//! climb (Otkur & Lazoglu 2007, "Trochoidal milling", IJMTM 47), then
//! back on the floor through the crescent it cleared to the next. Each
//! loop takes the largest advance that holds the load on the stock the
//! loops before it left, as a pass's depth does (Rauch, Duc & Hascoet
//! 2009, IJMTM 49: the advance as a process constraint); a loop in
//! cleared space is not walked. At a mouth posted passes run across, a
//! loop is the part of its arc ahead of them, reached by a floor link.
//! What the lane leaves is cleared by the zone's passes after it. Our own
//! design.

use crate::geo2d::{Point2, Region};

use super::clear::Shop;
use super::medial::{Line, SAMPLE, WALL, clearance, medial};
use super::map::pieces;
use super::path::{densify, dist, length, nearest_on, thinned};
use super::{FloorRouter, LoadOracle, ZoneError, entry};

mod shape;
use shape::{Front, Shape, on_lattice};

/// The medial line is straightened within this share of its half-width.
const STRAIGHT: f64 = 0.05;
/// A lane shorter than this many tool radii is no lane.
const MIN_LANE_PER_R: f64 = 1.0;
/// A lane end this many tool radii (and its band) from cleared space is
/// open: its run-in reaches there (the lane keeps a radius off the zone's
/// ends, and a radius more past them is clear of the zone).
const OPEN_PER_R: f64 = 2.0;
/// A neck's lane takes the centres this many tool radii off it.
const NECK_REACH: f64 = 0.98;
/// An advance over the load is tried again this much smaller ...
const PITCH_SHRINK: f64 = 0.85;
/// ... down to this share of the tool radius.
const MIN_PITCH_PER_R: f64 = 0.01;
/// Loops a lane at most (never hang).
const MAX_LOOPS: usize = 4000;
/// The air (mm, along the lane) before and after a linked loop ...
const LEAD: f64 = 3.0;
/// ... in chords of this length (mm): its link's ramp takes a few.
const LEAD_STEP: f64 = 0.5;
/// A clipped loop ends within this (mm) of the posted walk it stops at.
const CLIP: f64 = 0.01;

/// A loop tried at an advance.
enum Tried {
    /// It cuts nothing: it stands in the air, in cleared floor or behind
    /// the posted walks.
    Air,
    /// It stands: its walk and whether that runs on from the last loop,
    /// its front arc where it is whole (the next loop runs on from it),
    /// and the descent where it is the level's first walk.
    Cut { walk: Vec<Point2>, on: bool, front: Option<Front>, lead: Vec<Point2>, tail: Vec<Point2>, spot: Option<Point2> },
}

/// The stretch of a loop ahead of the posted walks.
struct Ahead {
    pts: Vec<Point2>,
    whole: bool,
}

impl<O: LoadOracle, F: FloorRouter<O>> Shop<'_, O, F> {
    /// The trochoidal lanes of zone `z` (the Trochoidal method only):
    /// each channel of its centres with an open end gets one.
    pub(super) fn lanes(&mut self, z: &Region, neck: bool, label: &str) -> Result<(), ZoneError> {
        let Some(lp) = self.ask.loops else { return Ok(()) };
        let r = self.ask.r;
        // A neck's lane: the centres past the opening that reach it (the
        // band the tool passes through). A wide zone's: the centres whose
        // disc stands in it.
        let centres = if neck {
            self.inner.intersect(&z.offset(NECK_REACH * r)?)?.difference(&self.map.wide)?
        } else {
            self.inner.intersect(&z.offset(-r)?)?
        };
        for piece in pieces(&centres)? {
            let m = medial(&piece)?;
            let Some((line, c)) = m else {
                self.notes.push(format!("{label}: a piece of its centres is no channel: it takes no lane"));
                continue;
            };
            let mut line = thinned(&line, STRAIGHT * c);
            if length(&line) < MIN_LANE_PER_R * r {
                self.notes.push(format!("{label}: a lane of {:.1} mm is shorter than {MIN_LANE_PER_R} x the tool radius: it takes no loops", length(&line)));
                continue;
            }
            // The band: the least clearance along the straightened line.
            let room = densify(&line, SAMPLE).iter().map(|&p| clearance(&piece, p)).fold(f64::INFINITY, f64::min);
            let b = (room - WALL).min(lp.width.map_or(f64::INFINITY, |w| 0.5 * w));
            if b <= WALL {
                self.notes.push(format!("{label}: a lane of {:.1} mm has no room for loops ({room:.3} mm each side)", length(&line)));
                continue;
            }
            // The loops start at the end next to cleared space.
            let cleared = self.map.air.union(&self.map.reach.difference(&self.standing)?)?;
            let gap = |p: Point2| if cleared.contains(p) { 0.0 } else { nearest_on(&cleared, p).map_or(f64::INFINITY, |q| dist(p, q)) };
            let (Some(&first), Some(&end)) = (line.first(), line.last()) else {
                self.notes.push(format!("{label}: a lane with no points takes no loops"));
                continue;
            };
            let (g0, g1) = (gap(first), gap(end));
            if g0.min(g1) > OPEN_PER_R * r + b {
                self.notes.push(format!("{label}: a lane of {:.1} mm with no open end takes no loops", length(&line)));
                continue;
            }
            if g1 < g0 {
                line.reverse();
            }
            // Run in from the cleared side: the lane starts back past its
            // open end, its first loops clear of the material.
            let back = self.run_in(&line, g0.min(g1) + r + b)?;
            line.splice(0..0, back);
            self.lane(Line::new(line), b, label)?;
        }
        Ok(())
    }

    /// The run-in of `line` back past its first point, at most `want` long,
    /// as far as the legal centres reach (its points, first to last).
    fn run_in(&self, line: &[Point2], want: f64) -> Result<Vec<Point2>, ZoneError> {
        let (Some(&a), Some(&b)) = (line.first(), line.get(1)) else { return Ok(Vec::new()) };
        let l = dist(a, b);
        if l <= 1e-9 {
            return Ok(Vec::new());
        }
        let back = Point2::new((a.x - b.x) / l, (a.y - b.y) / l);
        let mut e = want;
        while e > SAMPLE {
            let q = Point2::new(a.x + back.x * e, a.y + back.y * e);
            if entry::inside(&self.inner, q, a)? {
                return Ok(vec![q]);
            }
            e *= 0.5;
        }
        Ok(Vec::new())
    }

    /// One lane: its loops placed and posted one by one, each at the
    /// largest advance (at most the step) that holds the load on the stock
    /// as the loops before it left it. The lane starts at its first loop
    /// that cuts, from the cleared space before it, and ends, with a note,
    /// at the loop no advance holds.
    fn lane(&mut self, line: Line, b: f64, label: &str) -> Result<(), ZoneError> {
        let (sh, len, floor) = (Shape::new(b, self.ask.climb), line.len(), MIN_PITCH_PER_R * self.ask.r);
        // The last loop's centre along the lane (`None`: none yet), its
        // front where the tool stands at its end, and the next advance.
        let (mut u, mut last, mut next) = (None::<f64>, None::<Front>, self.ask.step);
        let (mut n, mut links, mut advs) = (0usize, 0usize, (f64::INFINITY, 0.0f64));
        let mut ended = None;
        for _ in 0..MAX_LOOPS {
            let left = u.map_or(0.0, |u| len - u);
            if u.is_some() && left < floor {
                break;
            }
            let mut adv = if u.is_some() { next.min(left) } else { 0.0 };
            let tried = loop {
                match self.place(&sh, &line, (u.unwrap_or(0.0) + adv, adv), last.as_ref())? {
                    Ok(t) => break Some(t),
                    Err(why) if adv * PITCH_SHRINK < floor => {
                        ended = Some(format!("{why} at a {adv:.3} mm advance"));
                        break None;
                    }
                    Err(_) => adv *= PITCH_SHRINK,
                }
            };
            let Some(tried) = tried else { break };
            u = Some(u.unwrap_or(0.0) + adv);
            let Tried::Cut { walk, on, front, lead, tail, spot } = tried else {
                // Nothing to cut here: the lane goes on a step ahead.
                (last, next) = (None, self.ask.step);
                continue;
            };
            if let Some(spot) = spot {
                self.enter(spot, label);
            }
            let unlinked = self.unlinked;
            links += self.post_runs(walk, on, &lead, &tail)?;
            if self.unlinked > unlinked {
                ended = Some("no floor link reaches it".into());
                break;
            }
            n += 1;
            advs = (advs.0.min(adv), advs.1.max(adv));
            last = front;
            if adv > 0.0 {
                next = (adv / PITCH_SHRINK).min(self.ask.step);
            }
        }
        match (n, ended) {
            (0, why) => self.notes.push(format!("{label}: a lane of {len:.1} mm takes no loops: {}", why.unwrap_or_else(|| "nothing stands in it".into()))),
            (_, why) => {
                self.notes.push(format!(
                    "{label}: a trochoidal lane of {len:.1} mm, {n} loops of radius {:.2} mm at advances of {:.3} to {:.3} mm, each back through the last one's cut on the floor, {links} floor links",
                    sh.rho, advs.0, advs.1
                ));
                if let Some(why) = why {
                    self.notes.push(format!("{label}: the lane ends at loop {}, {:.1} mm along it: {why}", n + 1, u.unwrap_or(0.0)));
                }
            }
        }
        Ok(())
    }

    /// The loop of `line` centred `u` along it, an advance `adv` on from
    /// `last` (the front the tool stands at the end of), tried on a clone
    /// of the stock; or why it cannot stand.
    fn place(&self, sh: &Shape, line: &Line, (u, adv): (f64, f64), last: Option<&Front>) -> Result<Result<Tried, String>, ZoneError> {
        let Some(front) = sh.front(line, u, self.ask.step.max(SAMPLE), adv) else { return Ok(Err("it has no direction".into())) };
        if let Some(f) = last {
            // Run on: back through the last cut, along the wall, the arc.
            let mut walk = sh.back(f);
            walk.extend(front.pts.iter().copied());
            if entry::within(&self.map.legal, &walk)? && !self.crossed(&walk) {
                return Ok(self.holds(walk).map(|cut| match cut {
                    None => Tried::Air,
                    Some(walk) => Tried::Cut { walk, on: true, front: Some(front), lead: Vec::new(), tail: Vec::new(), spot: None },
                }));
            }
        }
        let Some(Ahead { pts, whole }) = self.ahead(&front.pts) else { return Ok(Ok(Tried::Air)) };
        if !entry::within(&self.map.legal, &pts)? {
            return Ok(Err(format!("it leaves the legal centres {u:.1} mm along the lane")));
        }
        let (Some(&s), Some(&e)) = (pts.first(), pts.last()) else { return Ok(Ok(Tried::Air)) };
        // Its link lands and leaves at 45 degrees from the cleared side,
        // off the wall toward the lane's middle.
        let (t, c) = (front.dir, line.at(u));
        let air = |p: Point2| {
            let y = t.x * (p.y - c.y) - t.y * (p.x - c.x);
            let k = y.clamp(-LEAD, LEAD);
            let q = Point2::new(p.x - LEAD * t.x + k * t.y, p.y - LEAD * t.y - k * t.x);
            densify(&[p, q], LEAD_STEP)
        };
        let tail = air(e);
        let mut lead = air(s);
        lead.reverse();
        let walk = match self.holds(pts) {
            Ok(Some(w)) => w,
            Ok(None) => return Ok(Ok(Tried::Air)),
            Err(why) => return Ok(Err(why)),
        };
        // It starts on cleared floor, where its link can land: an advance
        // that puts its start in the material is too long.
        if self.holds(lead.clone()) != Ok(None) {
            return Ok(Err(format!("its start ({:.2}, {:.2}) stands in the material", s.x, s.y)));
        }
        let front = whole.then_some(front);
        if self.spot.is_some() {
            return Ok(Ok(Tried::Cut { walk, on: false, front, lead, tail, spot: None }));
        }
        // The level's descent, in the air nearest the lane, and its
        // straight lead-in onto the loop.
        let Some((spot, start)) = entry::descent(&self.room, self.ask, s) else {
            return Ok(Err(format!("no room for the descent in the air near ({:.2}, {:.2})", s.x, s.y)));
        };
        let mut walk = walk;
        walk.insert(0, start);
        if !entry::inside(&self.map.legal, start, s)? || self.crossed(&walk) {
            return Ok(Err(format!("no straight lead-in from the descent at ({:.2}, {:.2})", spot.x, spot.y)));
        }
        Ok(self.holds(walk).map(|w| w.map_or(Tried::Air, |walk| Tried::Cut { walk, on: false, front, lead: Vec::new(), tail, spot: Some(spot) })))
    }

    /// `w` where it holds the load on a clone of the stock; `None` where it
    /// cuts nothing; or its worst load, named.
    fn holds(&self, w: Vec<Point2>) -> Result<Option<Vec<Point2>>, String> {
        let mut worst = (0.0f64, w.first().copied().unwrap_or_default());
        for (load, at) in self.stock.clone().walk(&w) {
            if load > worst.0 {
                worst = (load, at);
            }
        }
        if worst.0 > self.ask.limit {
            return Err(format!("it reads {:.1}% of D at ({:.2}, {:.2})", worst.0 * 100.0, worst.1.x, worst.1.y));
        }
        Ok((worst.0 > self.ask.bite).then_some(w))
    }

    /// The stretch of the front arc `arc` ahead of the posted walks: the
    /// run about its tip whose chords cross none, carried on to within
    /// [`CLIP`] of the walks it stops at; `None` where they run past the tip.
    fn ahead(&self, arc: &[Point2]) -> Option<Ahead> {
        let tip = arc.get(arc.len() / 2).copied()?;
        let mut pts = arc.to_vec();
        let runs = self.router.uncrossed(&mut pts);
        let k = (0..pts.len()).min_by(|&a, &b| dist(pts[a], tip).total_cmp(&dist(pts[b], tip)))?;
        let &(a, b) = runs.iter().find(|&&(a, b)| a <= k && k <= b)?;
        if (a, b) == (0, pts.len() - 1) {
            return Some(Ahead { pts, whole: true });
        }
        // The farthest point from `p` toward `q` no posted walk is crossed to.
        let reach = |p: Point2, q: Point2| {
            let (mut lo, mut hi) = (0.0f64, 1.0f64);
            let at = |t: f64| on_lattice(Point2::new(p.x + (q.x - p.x) * t, p.y + (q.y - p.y) * t));
            while (hi - lo) * dist(p, q) > CLIP {
                let m = 0.5 * (lo + hi);
                if self.crossed(&[p, at(m)]) { hi = m } else { lo = m }
            }
            (lo > 0.0).then(|| at(lo))
        };
        let mut out = Vec::with_capacity(b - a + 3);
        if a > 0 {
            out.extend(reach(pts[a], pts[a - 1]));
        }
        out.extend_from_slice(&pts[a..=b]);
        if b + 1 < pts.len() {
            out.extend(reach(pts[b], pts[b + 1]));
        }
        Some(Ahead { pts: out, whole: false })
    }

    /// Does `w` cross a posted walk, or itself?
    fn crossed(&self, w: &[Point2]) -> bool {
        let mut probe = w.to_vec();
        w.len() >= 2 && self.router.uncrossed(&mut probe) != [(0, probe.len() - 1)]
    }
}

#[cfg(test)]
mod tests;
