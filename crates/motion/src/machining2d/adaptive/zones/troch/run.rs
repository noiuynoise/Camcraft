//! The loops of one lane (`troch`): each a front arc across the lane's
//! band cut climb (Otkur & Lazoglu 2007, "Trochoidal milling", IJMTM 47),
//! at the largest advance that holds the load on the stock the loops
//! before it left, as a pass's depth does (Rauch, Duc & Hascoet 2009,
//! IJMTM 49: the advance as a process constraint). The way back runs on
//! the floor through the crescent the loop cleared, then along the wall
//! to the next. Under a minimum cutting radius the arcs are tangent to
//! the walls and each is reached by a floor link: a way back on the floor
//! that turns no tighter does not fit in the crescent. A loop in cleared
//! space is not walked. Our own design.

use crate::geo2d::Point2;
use crate::machining2d::min_turn::{arc_onto, fine, heading, tight};

use super::super::blend::FIT_BAND_PER_R;
use super::super::clear::Shop;
use super::super::medial::SAMPLE;
use super::super::path::{Ring, densify, dist};
use super::super::{FloorRouter, LoadOracle, ZoneError, entry};
use super::HELD;
use super::shape::{Front, Shape};
use super::trace::Lane;

/// The band's shares a loop is tried at, widest first: where the line
/// turns, a loop of the whole band may swing over a wall.
const NARROWER: [f64; 5] = [1.0, 0.99, 0.97, 0.92, 0.8];
/// An advance over the load is tried again this much smaller ...
const PITCH_SHRINK: f64 = 0.85;
/// ... down to this share of the tool radius.
const MIN_PITCH_PER_R: f64 = 0.01;
/// Loops a lane at most (never hang).
const MAX_LOOPS: usize = 4000;
/// The air (mm, along the lane) before a linked loop ...
const LEAD: f64 = 3.0;
/// ... in chords of this length (mm): its link's ramp takes a few.
const LEAD_STEP: f64 = 0.5;
/// A linked loop runs in along its wall from this far (mm) behind the
/// front the last one left.
const RUN_IN: f64 = 1.0;
/// The steps a loop is made flatter in where the front before it is.
const FLATTER: u32 = 20;
/// A flat front reaches the walls up to this many bands off the line.
const FLAT_PER_B: f64 = 2.0;
/// The turn (degrees) of an arc lead off the wall.
const LEAD_TURN: f64 = 60.0;
/// Past the channel a lane asks if a pass fits each time its band grew by
/// this many tool radii.
const ASK_PER_R: f64 = 0.1;

/// A loop tried at an advance.
enum Tried {
    /// It cuts nothing: the lane goes on past it.
    Air,
    Cut(Box<Loop>),
}

/// A loop that stands: its walk and whether that runs on from the last
/// loop, its front arc, the air its link lands along and leaves along, and
/// the descent where it is the level's first walk.
struct Loop {
    walk: Vec<Point2>,
    on: bool,
    front: Front,
    lead: Vec<Point2>,
    tail: Vec<Point2>,
    spot: Option<Point2>,
}

/// The lane's loops so far.
struct Tally {
    n: usize,
    links: usize,
    advance: (f64, f64),
    band: (f64, f64),
    from: f64,
}

impl<O: LoadOracle, F: FloorRouter<O>> Shop<'_, O, F> {
    /// One lane: its loops placed and posted one by one, each at the
    /// largest advance (at most the step) that holds the load on the stock
    /// as the loops before it left it. The lane starts at its first loop
    /// that cuts, from the cleared space before it, and ends where a pass
    /// fits in the zone ahead or, with a note, at the loop no advance holds.
    /// Whether it took a loop.
    pub(super) fn lane(&mut self, lane: &Lane, label: &str) -> Result<bool, ZoneError> {
        let (len, r) = (lane.line.len(), self.ask.r);
        let floor = MIN_PITCH_PER_R * r;
        // The last loop's centre along the lane (`None`: none yet), its
        // front where the tool stands at its end, and the next advance.
        let (mut u, mut last, mut next) = (None::<f64>, None::<Front>, self.ask.step);
        let mut t = Tally { n: 0, links: 0, advance: (f64::INFINITY, 0.0), band: (f64::INFINITY, 0.0), from: 0.0 };
        let (mut ended, mut asked) = (None, FIT_BAND_PER_R * r);
        for _ in 0..MAX_LOOPS {
            let left = u.map_or(0.0, |u| len - u);
            if u.is_some() && left < floor {
                break;
            }
            let mut adv = if u.is_some() { next.min(left) } else { 0.0 };
            let tried = loop {
                match self.place(lane, (u.unwrap_or(0.0) + adv, adv), last.as_ref())? {
                    Ok(t) => break Some(t),
                    Err(why) if adv * PITCH_SHRINK < floor => {
                        ended = Some(format!("{why} at a {adv:.3} mm advance"));
                        break None;
                    }
                    Err(_) => adv *= PITCH_SHRINK,
                }
            };
            let Some(tried) = tried else { break };
            let at = u.unwrap_or(0.0) + adv;
            u = Some(at);
            let Tried::Cut(l) = tried else {
                // Nothing to cut here: the lane goes on a step ahead.
                (last, next) = (None, self.ask.step);
                continue;
            };
            let Loop { walk, on, front, lead, tail, spot } = *l;
            if let Some(spot) = spot {
                self.enter(spot, label);
            }
            let unlinked = self.unlinked;
            t.links += self.post_cutting(walk, on, &lead, &tail, false)?;
            if std::env::var("BLEND_DBG").is_ok() {
                println!("LOOP u {at:.3} adv {adv:.3} b {:.3} foot {:.3} h {:.2} on {on} unl {} lead {} at {:?}", lane.band(at), front.foot, dist(front.pts[0], front.pts[front.pts.len() - 1]) / 2.0, self.unlinked - unlinked, lead.len(), front.pts.first());
            }
            if self.unlinked > unlinked {
                ended = Some("no floor link reaches it".into());
                break;
            }
            if let Some(why) = self.router.spent() {
                return super::super::refuse(format!("{label}: {why}"));
            }
            let b = lane.band(at);
            if t.n == 0 {
                t.from = at;
            }
            t.n += 1;
            t.advance = (t.advance.0.min(adv), t.advance.1.max(adv));
            t.band = (t.band.0.min(b), t.band.1.max(b));
            last = Some(front);
            if adv > 0.0 {
                next = (adv / PITCH_SHRINK).min(self.ask.step);
            }
            if lane.exit.is_some_and(|e| at > e) && b >= asked {
                asked = b + ASK_PER_R * r;
                let (map, c) = (self.map, lane.line.at(at));
                if let Some(z) = map.spiral.iter().find(|z| z.contains(c))
                    && self.fits(z)?
                {
                    ended = Some("a pass fits in the zone ahead".into());
                    break;
                }
            }
        }
        self.said(lane, label, &t, u.unwrap_or(0.0), ended);
        Ok(t.n > 0)
    }

    /// Note what the lane took and why it ended.
    fn said(&mut self, lane: &Lane, label: &str, t: &Tally, at: f64, ended: Option<String>) {
        let len = lane.line.len();
        if t.n == 0 {
            self.notes.push(format!("{label}: a lane of {len:.1} mm takes no loops: {}", ended.unwrap_or_else(|| "nothing stands in it".into())));
            return;
        }
        let cut = (at - t.from).max(0.0);
        self.notes.push(format!(
            "{label}: a trochoidal lane of {cut:.1} mm, {} loops {:.2} to {:.2} mm wide at advances of {:.3} to {:.3} mm, {} floor links",
            t.n,
            2.0 * t.band.0,
            2.0 * t.band.1,
            t.advance.0,
            t.advance.1,
            t.links
        ));
        if let Some(why) = ended {
            self.notes.push(format!("{label}: the lane ends after loop {}, {cut:.1} mm along it: {why}", t.n));
        }
    }

    /// The loop of `lane` centred `u` along it, an advance `adv` on from
    /// `last` (the front the tool stands at the end of), tried on a clone
    /// of the stock; or why it cannot stand.
    fn place(&self, lane: &Lane, (u, adv): (f64, f64), last: Option<&Front>) -> Result<Result<Tried, String>, ZoneError> {
        let (win, rho, b) = (self.ask.step.max(SAMPLE), self.ask.tune.min_radius, lane.band(u));
        if b <= 0.0 {
            return Ok(Err("it has no room between the walls".into()));
        }
        let sh = Shape::new(b, self.ask.climb).spread(lane.spread(u)).round(rho.map(fine));
        let mut fits = None;
        for share in NARROWER {
            let Some(f) = sh.narrowed(share).front(&lane.line, u, win, adv) else { return Ok(Err("it has no direction".into())) };
            if entry::within(&self.map.legal, &f.pts)? {
                if let Some(rho) = rho.filter(|rho| b * share < HELD * rho) {
                    return Ok(Err(format!("its radius is {:.3} mm, the minimum cutting radius {rho:.3} mm", b * share)));
                }
                fits = Some(f);
                break;
            }
        }
        let Some(front) = fits else { return Ok(Err("it leaves the legal centres".into())) };
        match self.holds(front.pts.clone()) {
            Ok(Some(_)) => {}
            Ok(None) => return Ok(Ok(Tried::Air)),
            // Crossed ones are tried flatter: what those read counts.
            Err(why) if !self.crossed(&front.pts) => return Ok(Err(why)),
            Err(_) => {}
        }
        if !self.crossed(&front.pts) {
            return self.reached(lane, (u, adv), front, last);
        }
        if rho.is_some() {
            return Ok(Err("it crosses the pass before it, and a flatter loop turns too tight at the walls".into()));
        }
        // The front the passes left is flatter than a loop's: the first
        // loops go ahead of it wall to wall, each rounder than the last.
        for k in 1..=FLATTER {
            let (foot, sag) = sh.flatter(u, 1.0 - f64::from(k) / f64::from(FLATTER));
            let h = lane.across(foot, FLAT_PER_B * b)?;
            let Some(f) = sh.flat(&lane.line, (foot, h, sag), win, adv) else { break };
            if h > 0.0 && entry::within(&self.map.legal, &f.pts)? && !self.crossed(&f.pts) {
                return self.reached(lane, (u, adv), f, last);
            }
        }
        Ok(Err("it crosses the pass before it".into()))
    }

    /// The loop of `front`, run on from `last` where it can be, else
    /// reached by a floor link, or by the level's descent where it is the
    /// first walk.
    fn reached(&self, lane: &Lane, (u, adv): (f64, f64), front: Front, last: Option<&Front>) -> Result<Result<Tried, String>, ZoneError> {
        let rho = self.ask.tune.min_radius;
        if let (Some(f), None) = (last, rho) {
            // Run on: back through the last cut, along the wall, the arc.
            let mut walk = f.back();
            if let (Some(&a), Some(&b)) = (walk.last(), front.pts.first()) {
                walk.extend(self.along_wall(a, b)?);
            }
            walk.extend(front.pts.iter().copied());
            if entry::within(&self.map.legal, &walk)? && !self.crossed(&walk) {
                return Ok(self.holds(walk).map(|cut| match cut {
                    None => Tried::Air,
                    Some(walk) => Tried::Cut(Box::new(Loop { walk, on: true, front, lead: Vec::new(), tail: Vec::new(), spot: None })),
                }));
            }
        }
        let (Some(&s), Some(h)) = (front.pts.first(), heading(&front.pts)) else { return Ok(Ok(Tried::Air)) };
        // It runs in along its wall from the cut before it.
        let mut walk = front.pts.clone();
        if self.spot.is_some() {
            let mut w = self.up_the_wall(s, h, 2.0 * adv + RUN_IN);
            w.extend(front.pts.iter().copied());
            if entry::within(&self.map.legal, &w)? && !self.crossed(&w) {
                walk = w;
            }
        }
        let mut spot = None;
        if self.spot.is_none() {
            // The level's descent, in the air nearest the lane, and its
            // lead-in onto the loop.
            match self.descend(&mut walk) {
                Ok(at) => spot = Some(at),
                Err(why) => return Ok(Err(why.0)),
            }
            if self.crossed(&walk) {
                return Ok(Err(format!("its lead-in from the descent crosses itself at ({:.2}, {:.2})", s.x, s.y)));
            }
        }
        if let Some((turn, at)) = rho.and_then(|rho| tight(&walk, rho)) {
            return Ok(Err(format!("it turns on a radius of {turn:.3} mm at ({:.2}, {:.2})", at.x, at.y)));
        }
        let walk = match self.holds(walk) {
            Ok(Some(w)) => w,
            Ok(None) => return Ok(Ok(Tried::Air)),
            Err(why) => return Ok(Err(why)),
        };
        if spot.is_some() {
            return Ok(Ok(Tried::Cut(Box::new(Loop { walk, on: false, tail: self.tail_of(&front), front, lead: Vec::new(), spot }))));
        }
        // Its link lands on cleared floor: an advance that puts its start
        // in the material is too long.
        let (from, h) = (walk[0], heading(&walk).unwrap_or(h));
        for lead in self.leads(lane, u, &front, from, h) {
            if entry::within(&self.map.legal, &lead)? && self.holds(lead.clone()) == Ok(None) {
                return Ok(Ok(Tried::Cut(Box::new(Loop { walk, on: false, tail: self.tail_of(&front), front, lead, spot: None }))));
            }
        }
        Ok(Err(format!("its start ({:.2}, {:.2}) stands in the material", from.x, from.y)))
    }

    /// The ways a link may land before a loop that starts at `from`
    /// heading `h`: from the cleared side off the wall, from the lane's
    /// middle; under a minimum cutting radius on an arc of it, else
    /// straight along the wall.
    fn leads(&self, lane: &Lane, u: f64, front: &Front, from: Point2, h: Point2) -> Vec<Vec<Point2>> {
        if let Some(rho) = self.ask.tune.min_radius {
            let straight = Point2::new(from.x - LEAD * h.x, from.y - LEAD * h.y);
            return vec![arc_onto(from, h, rho, LEAD_TURN.to_radians(), self.ask.climb), densify(&[straight, from], LEAD_STEP)];
        }
        let (t, c) = (front.dir, lane.line.at(u));
        let k = (t.x * (from.y - c.y) - t.y * (from.x - c.x)).clamp(-LEAD, LEAD);
        let back = Point2::new(from.x - LEAD * t.x + k * t.y, from.y - LEAD * t.y - k * t.x);
        vec![densify(&[back, from], LEAD_STEP)]
    }

    /// The air after a loop its link leaves along: straight on, under a
    /// minimum cutting radius.
    fn tail_of(&self, front: &Front) -> Vec<Point2> {
        let [.., a, e] = front.pts[..] else { return Vec::new() };
        let l = dist(a, e);
        if self.ask.tune.min_radius.is_none() || l <= 1e-9 {
            return Vec::new();
        }
        let on = Point2::new(e.x + LEAD * (e.x - a.x) / l, e.y + LEAD * (e.y - a.y) / l);
        match entry::inside(&self.map.legal, e, on) {
            Ok(true) => densify(&[e, on], LEAD_STEP),
            _ => Vec::new(),
        }
    }

    /// The way from `a` to `b` along a wall the straight between them cuts
    /// into (a wall that bends towards the channel): the points of the
    /// legal centres' edge between them; none where the straight is legal.
    fn along_wall(&self, a: Point2, b: Point2) -> Result<Vec<Point2>, ZoneError> {
        if entry::inside(&self.map.legal, a, b)? {
            return Ok(Vec::new());
        }
        let mut best: Option<(f64, Vec<Point2>)> = None;
        for l in self.inner.loops() {
            let Some(ring) = Ring::new(l.points()) else { continue };
            let (s0, s1) = (ring.param(a), ring.param(b));
            let off = dist(ring.at(s0), a).max(dist(ring.at(s1), b));
            if best.as_ref().is_some_and(|x| x.0 <= off) {
                continue;
            }
            let on = (s1 - s0).rem_euclid(ring.len());
            let way = if on <= 0.5 * ring.len() {
                ring.sub(s0, s0 + on)
            } else {
                let mut w = ring.sub(s1, s1 + ring.len() - on);
                w.reverse();
                w
            };
            best = Some((off, way));
        }
        Ok(best.map(|x| x.1).unwrap_or_default())
    }

    /// The last `back` mm of the legal centres' edge before `s`, which
    /// stands by it heading `h`: on the edge's own points, as the passes
    /// ride it, so that a run in along the wall crosses none of them.
    fn up_the_wall(&self, s: Point2, h: Point2, back: f64) -> Vec<Point2> {
        let near = self.inner.loops().iter().filter_map(|l| Ring::new(l.points())).min_by(|a, b| dist(a.at(a.param(s)), s).total_cmp(&dist(b.at(b.param(s)), s)));
        let Some(ring) = near else { return Vec::new() };
        let (k, back) = (ring.param(s), back.min(0.25 * ring.len()));
        let (mut on, mut round) = (ring.sub(k - back, k), ring.sub(k, k + back));
        round.reverse();
        let along = |w: &[Point2]| if let (Some(a), Some(b)) = (w.first(), w.last()) { (b.x - a.x) * h.x + (b.y - a.y) * h.y } else { 0.0 };
        if along(&round) > along(&on) { std::mem::swap(&mut on, &mut round) }
        on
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

    /// Does `w` cross a posted walk, or itself?
    fn crossed(&self, w: &[Point2]) -> bool {
        let mut probe = w.to_vec();
        w.len() >= 2 && self.router.uncrossed(&mut probe) != [(0, probe.len() - 1)]
    }
}
