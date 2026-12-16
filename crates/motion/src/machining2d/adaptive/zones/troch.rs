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
//! cleared space is not walked. A neck's lane goes before the zones'
//! passes where its line runs straight on to the air: passes posted
//! across its mouth would leave its loops no start (`plan`). What the
//! lane leaves is cleared by the zone's passes after it. Our own
//! design.

use crate::geo2d::{Point2, Region};

use super::clear::Shop;
use super::medial::{Line, SAMPLE, WALL, clearance, medial};
use super::map::pieces;
use super::path::{densify, dist, length, thinned};
use super::{FloorRouter, LoadOracle, ZoneError, entry};

mod shape;
use shape::{Front, Shape};

/// The medial line is straightened within this share of its half-width.
const STRAIGHT: f64 = 0.05;
/// A lane shorter than this many tool radii is no lane.
const MIN_LANE_PER_R: f64 = 1.0;
/// A lane's sides are read every this many mm, this far (mm) past them.
const SIDE_STEP: f64 = 1.0;
const SIDE_PAST: f64 = 0.5;
/// A run-in is tried in steps of this (mm), at most this many.
const RUN_STEP: f64 = 1.0;
const MAX_RUN: usize = 2000;
/// A channel's walls fall back where the centres are this much (mm) wider
/// each side than along it, read every this many mm.
const MOUTH: f64 = 0.01;
const MOUTH_STEP: f64 = 0.05;
/// The band's shares a loop is tried at, widest first: where the line
/// turns, a loop of the whole band may swing over a wall.
const NARROWER: [f64; 5] = [1.0, 0.99, 0.97, 0.92, 0.8];
/// A neck's lane takes the centres this many tool radii off it.
const NECK_REACH: f64 = 0.98;
/// An advance over the load is tried again this much smaller ...
const PITCH_SHRINK: f64 = 0.85;
/// ... down to this share of the tool radius.
const MIN_PITCH_PER_R: f64 = 0.01;
/// Loops a lane at most (never hang).
const MAX_LOOPS: usize = 4000;
/// A lane with more than this many tool radii of its line in a zone runs
/// through it.
const THROUGH_PER_R: f64 = 2.0;
/// The air (mm, along the lane) before a linked loop ...
const LEAD: f64 = 3.0;
/// ... in chords of this length (mm): its link's ramp takes a few.
const LEAD_STEP: f64 = 0.5;

/// A loop tried at an advance.
enum Tried {
    /// It cuts nothing, or posted walks cross it: the lane goes on past it.
    Air,
    /// It stands: its walk and whether that runs on from the last loop,
    /// its front arc, the air its link lands along, and the descent where
    /// it is the level's first walk.
    Cut { walk: Vec<Point2>, on: bool, front: Front, lead: Vec<Point2>, spot: Option<Point2> },
}

/// The medial line `line` of a channel of half-width `c` with each end run
/// straight on from the line before it: within about `c` of the channel's
/// end its corners turn the line, and a loop's arc with it (a quarter of
/// a line shorter than four half-widths).
fn squared(line: Vec<Point2>, c: f64) -> Vec<Point2> {
    let l = Line::new(line);
    let len = l.len();
    let c = c.min(0.25 * len);
    let on = |p: Point2, from: Point2| Point2::new(2.0 * p.x - from.x, 2.0 * p.y - from.y);
    let n = ((len - 2.0 * c) / SAMPLE).ceil().clamp(1.0, 16384.0) as usize;
    let mut out = vec![on(l.at(c), l.at(2.0 * c))];
    out.extend((0..=n).map(|k| l.at(c + (len - 2.0 * c) * k as f64 / n as f64)));
    out.push(on(l.at(len - c), l.at(len - 2.0 * c)));
    out
}

impl<O: LoadOracle, F: FloorRouter<O>> Shop<'_, O, F> {
    /// The trochoidal lanes of zone `z` (the Trochoidal method only):
    /// each channel of its centres with an open end gets one (`early`:
    /// before the zones' passes). Whether it took any loop.
    pub(super) fn lanes(&mut self, z: &Region, neck: bool, early: bool, label: &str) -> Result<bool, ZoneError> {
        let Some(lp) = self.ask.loops else { return Ok(false) };
        // A lane's loops meet their way back at a corner: under a minimum
        // cutting radius the passes clear the zone alone (plan A8).
        if let Some(rho) = self.ask.tune.min_radius {
            if !early {
                self.notes.push(format!("{label}: takes no trochoidal loops - they turn sharp onto the way back, under the {rho:.3} mm minimum cutting radius"));
            }
            return Ok(false);
        }
        let walks = self.walks.len();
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
            let mut line = thinned(&squared(line, c), STRAIGHT * c);
            if length(&line) < MIN_LANE_PER_R * r {
                self.notes.push(format!("{label}: a lane of {:.1} mm is shorter than {MIN_LANE_PER_R} x the tool radius: it takes no loops", length(&line)));
                continue;
            }
            // The band: the least clearance along the straightened line,
            // off its ends (there the channel's end is nearer than its
            // walls, and each loop is held to the legal centres anyway).
            let l = Line::new(line.clone());
            let (from, to) = (c.min(0.25 * l.len()), l.len() - c.min(0.25 * l.len()));
            let m = ((to - from) / SAMPLE).ceil().clamp(1.0, 16384.0) as usize;
            let room = (0..=m).map(|k| clearance(&piece, l.at(from + (to - from) * k as f64 / m as f64))).fold(f64::INFINITY, f64::min);
            let b = (room - WALL).min(lp.width.map_or(f64::INFINITY, |w| 0.5 * w));
            if b <= WALL {
                self.notes.push(format!("{label}: a lane of {:.1} mm has no room for loops ({room:.3} mm each side)", length(&line)));
                continue;
            }
            if self.open_sided(&line, b) {
                self.notes.push(format!("{label}: a band of {:.1} mm open to the air along its side is no channel: its passes cut it from there, it takes no loops", length(&line)));
                continue;
            }
            // The loops start in cleared space: run in straight from there,
            // past the end nearer to it, and out past the other where that
            // is open too.
            let head = self.lane_run_on(&line, b, false)?;
            line.reverse();
            let tail = self.lane_run_on(&line, b, false)?;
            let start = match (head, tail) {
                (Some(h), Some(t)) if dist(t, line[0]) < dist(h, line[line.len() - 1]) => t,
                (None, Some(t)) => t,
                (Some(h), _) => {
                    line.reverse();
                    h
                }
                (None, None) => {
                    self.notes.push(format!("{label}: a lane of {:.1} mm has no end that runs on straight to cleared space: it takes no loops{}", length(&line), if early { " yet" } else { "" }));
                    continue;
                }
            };
            line.reverse();
            let out = self.lane_run_on(&line, b, true)?;
            line.reverse();
            if out.is_none() {
                line = self.to_mouth(line, room);
            }
            line.insert(0, start);
            line.extend(out);
            self.lane(Line::new(line), b, label)?;
        }
        Ok(self.walks.len() > walks)
    }

    /// `line` up to where the walls its channel (`room` mm each side of
    /// it) has fall back at its far end, at most a tool radius short of it.
    /// A loop past them runs on along standing stock, which its rim cuts
    /// behind the half of the tool that is in its front: the passes of the
    /// zone there cut that better.
    fn to_mouth(&self, line: Vec<Point2>, room: f64) -> Vec<Point2> {
        let l = Line::new(line);
        let len = l.len();
        let most = self.ask.r.min(0.5 * len);
        let n = (most / MOUTH_STEP).ceil().clamp(1.0, 4096.0) as usize;
        let back = (0..=n).map(|k| most * k as f64 / n as f64).find(|s| clearance(&self.inner, l.at(len - s)) <= room + MOUTH).unwrap_or(0.0);
        let m = ((len - back) / SAMPLE).ceil().clamp(1.0, 16384.0) as usize;
        (0..=m).map(|k| l.at((len - back) * k as f64 / m as f64)).collect()
    }

    /// Does a lane of band half-width `b` along `line` have the air along
    /// one side for more than half its length? Its loops would cut a slot
    /// where a pass cuts in from the open side.
    fn open_sided(&self, line: &[Point2], b: f64) -> bool {
        let l = Line::new(line.to_vec());
        let (n, off) = ((l.len() / SIDE_STEP).ceil().clamp(1.0, 4096.0) as usize, self.ask.r + b + SIDE_PAST);
        let open = (0..=n)
            .filter(|&k| {
                let s = l.len() * k as f64 / n as f64;
                let (p, Some(t)) = (l.at(s), l.dir(s, SIDE_STEP)) else { return false };
                [off, -off].iter().any(|o| self.map.air.contains(Point2::new(p.x - o * t.y, p.y + o * t.x)))
            })
            .count();
        2 * open > n + 1
    }

    /// Where a lane of band half-width `b` along `line` runs on to,
    /// straight back past its first point: the nearest place where a loop
    /// and the tool round it stand clear of the material (the lane's
    /// start), or, going `out`, where the band's width with the tool does
    /// (its last loop's ends are clear). `None` where the way there leaves
    /// the legal centres first.
    fn lane_run_on(&self, line: &[Point2], b: f64, out: bool) -> Result<Option<Point2>, ZoneError> {
        let (Some(&p), Some(&q)) = (line.first(), line.get(1)) else { return Ok(None) };
        let l = dist(p, q);
        if l <= 1e-9 {
            return Ok(None);
        }
        let t = Point2::new((p.x - q.x) / l, (p.y - q.y) / l);
        let near = self.standing.offset(if out { self.ask.r } else { self.ask.r + b })?;
        let sides: &[f64] = if out { &[0.0, 1.0, -1.0] } else { &[0.0] };
        for k in 0..MAX_RUN {
            let e = RUN_STEP * k as f64;
            let at = Point2::new(p.x + t.x * e, p.y + t.y * e);
            if !self.inner.contains(at) {
                return Ok(None);
            }
            if sides.iter().all(|s| !near.contains(Point2::new(at.x - s * b * t.y, at.y + s * b * t.x))) {
                return Ok(entry::inside(&self.inner, at, p)?.then_some(at));
            }
        }
        Ok(None)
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
            let Tried::Cut { walk, on, front, lead, spot } = tried else {
                // Nothing to cut here: the lane goes on a step ahead.
                (last, next) = (None, self.ask.step);
                continue;
            };
            if let Some(spot) = spot {
                self.enter(spot, label);
            }
            let unlinked = self.unlinked;
            links += self.post_runs(walk, on, &lead, &[])?;
            if self.unlinked > unlinked {
                ended = Some("no floor link reaches it".into());
                break;
            }
            n += 1;
            advs = (advs.0.min(adv), advs.1.max(adv));
            last = Some(front);
            if adv > 0.0 {
                next = (adv / PITCH_SHRINK).min(self.ask.step);
            }
        }
        if n > 0 {
            let cut = u.unwrap_or(0.0).min(len);
            let m = (cut / SAMPLE).ceil().clamp(1.0, 16384.0) as usize;
            self.slots.push(((0..=m).map(|k| line.at(cut * k as f64 / m as f64)).collect(), b));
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
        let win = self.ask.step.max(SAMPLE);
        let mut fits = None;
        for share in NARROWER {
            let Some(f) = sh.narrowed(share).front(line, u, win, adv) else { return Ok(Err("it has no direction".into())) };
            if entry::within(&self.map.legal, &f.pts)? {
                fits = Some(f);
                break;
            }
        }
        let Some(front) = fits else { return Ok(Err("it leaves the legal centres".into())) };
        if let Some(f) = last {
            // Run on: back through the last cut, along the wall, the arc.
            let mut walk = f.back();
            walk.extend(front.pts.iter().copied());
            if entry::within(&self.map.legal, &walk)? && !self.crossed(&walk) {
                return Ok(self.holds(walk).map(|cut| match cut {
                    None => Tried::Air,
                    Some(walk) => Tried::Cut { walk, on: true, front, lead: Vec::new(), spot: None },
                }));
            }
        }
        if self.crossed(&front.pts) {
            return Ok(Ok(Tried::Air));
        }
        let Some(&s) = front.pts.first() else { return Ok(Ok(Tried::Air)) };
        let mut walk = match self.holds(front.pts.clone()) {
            Ok(Some(w)) => w,
            Ok(None) => return Ok(Ok(Tried::Air)),
            Err(why) => return Ok(Err(why)),
        };
        if self.spot.is_none() {
            // The level's descent, in the air nearest the lane, and its
            // straight lead-in onto the loop.
            let Some((spot, start)) = entry::descent(&self.room, self.ask, s) else {
                return Ok(Err(format!("no room for the descent in the air near ({:.2}, {:.2})", s.x, s.y)));
            };
            walk.insert(0, start);
            if !entry::inside(&self.map.legal, start, s)? || self.crossed(&walk) {
                return Ok(Err(format!("no straight lead-in from the descent at ({:.2}, {:.2})", spot.x, spot.y)));
            }
            return Ok(self.holds(walk).map(|w| w.map_or(Tried::Air, |walk| Tried::Cut { walk, on: false, front, lead: Vec::new(), spot: Some(spot) })));
        }
        // Its link lands from the cleared side, off the wall, from the
        // lane's middle. It starts on cleared floor: an advance that puts
        // its start in the material is too long.
        let (t, c) = (front.dir, line.at(u));
        let k = (t.x * (s.y - c.y) - t.y * (s.x - c.x)).clamp(-LEAD, LEAD);
        let from = Point2::new(s.x - LEAD * t.x + k * t.y, s.y - LEAD * t.y - k * t.x);
        let lead = densify(&[from, s], LEAD_STEP);
        if self.holds(lead.clone()) != Ok(None) {
            return Ok(Err(format!("its start ({:.2}, {:.2}) stands in the material", s.x, s.y)));
        }
        Ok(Ok(Tried::Cut { walk, on: false, front, lead, spot: None }))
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

    /// The largest fillet the first passes of zone `z` take: where a lane
    /// ran through the zone, one that fits the slot it left (a wider one
    /// closes the slot, its passes run across the lane's loops and fall to
    /// pieces).
    pub(super) fn widest_fillet(&self, z: &Region) -> Result<f64, ZoneError> {
        let mut most = f64::INFINITY;
        for (line, b) in &self.slots {
            let inside = z.clip_polyline(line, true)?.iter().map(|s| length(s)).sum::<f64>();
            if inside > THROUGH_PER_R * self.ask.r {
                most = most.min(b + self.ask.step);
            }
        }
        Ok(most)
    }

    /// Does `w` cross a posted walk, or itself?
    fn crossed(&self, w: &[Point2]) -> bool {
        let mut probe = w.to_vec();
        w.len() >= 2 && self.router.uncrossed(&mut probe) != [(0, probe.len() - 1)]
    }
}

#[cfg(test)]
mod tests;
