//! The path planner: the cutter moves one step at a time in the direction
//! that cuts up to the target width, until it runs out of cut. Concept: the
//! user's (ledger DM). The steering is ours: each step is an arc no tighter
//! than the minimum cutting radius; the turn toward the stock is the most
//! that keeps the overlap at the target and leaves a legal way on along the
//! wall. (Uddin et al. 2005, "Constant Engagement Tool Path Generation to
//! Enhance Machining Accuracy in End Milling", LEM21, is background: it
//! defines the engagement angle and moves an offset path to hold it; no
//! step of theirs is used.)

use crate::geo2d::Point2;

use super::barrier::{Barrier, Own};
use super::fence::Fence;
use super::stock::Stock;
use super::overlap::Cutter;

/// What the cutter is steered with.
#[derive(Clone, Copy, Debug)]
pub(super) struct Law {
    pub r: f64,
    /// The overlap steered for, and the one never cut over (of D).
    pub target: f64,
    pub limit: f64,
    /// An overlap under this cuts nothing.
    pub bite: f64,
    /// The smallest radius the centre turns at (mm).
    pub turn: f64,
    /// Climb milling: the stock on the right of the travel.
    pub climb: bool,
    /// One step (mm).
    pub step: f64,
}

/// The cutter's centre and its heading.
#[derive(Clone, Copy, Debug)]
pub(super) struct Pose {
    pub p: Point2,
    pub u: Point2,
}

/// Where a pass starts: a pose, and the straight run before steering.
#[derive(Clone, Copy, Debug)]
pub(super) struct Start {
    pub pose: Pose,
    pub straight: f64,
}

/// Why a pass ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub(in crate::machining2d) enum End {
    /// Nothing bites any more.
    #[default]
    OutOfCut,
    /// The overlap passes the limit whichever way the cutter may turn.
    Full,
    /// No legal way on.
    Wall,
    Cap,
}

#[derive(Clone, Debug, Default)]
pub(super) struct Pass {
    pub pts: Vec<Point2>,
    /// The overlap read at the end of each chord.
    pub loads: Vec<f64>,
    pub end: End,
    /// How often the cutter was taken back to turn away earlier.
    pub back: usize,
    /// The heading at the last point (its unit), where there is one.
    pub heading: Option<Point2>,
}

/// The steering keeps this far (mm) inside the legal centres, the way out
/// on the sampled arcs staying legal where it meets the edge.
pub(super) const INSET: f64 = 0.003;
/// The overlap is steered to this much (of D) under the limit at most: what
/// the grid may read too little (`overlap_tests`), and as much again for
/// what the smoothing moves.
const SPARE: f64 = 0.0025;

/// Steps in a row that bite fresh stock before the pass is barred from
/// crossing a kept walk or itself: a graze of a sliver left by the last
/// track is not yet the cut (its head is split off by the plan).
const ON_RUN: usize = 5;
/// Turns tried between the sharpest away and the sharpest in.
const TRIES: usize = 16;
/// The turn is found to this share of the sharpest.
const FINE_TURN: f64 = 1e-3;
/// The cutter may go this far (in radii) without a bite.
const IDLE_PER_R: f64 = 2.0;
/// A step whose cut clears less than this share of what a cut at the
/// bite clears is idle, whatever the overlap reads: a cutter that circles
/// beside stock it has already cut reads an overlap but clears nothing.
const FRESH: f64 = 0.25;
/// Most steps of one pass.
const MAX_STEPS: usize = 100_000;
/// The steps taken back when the overlap cannot be held, tried in turn.
const BACK: [usize; 8] = [1, 2, 4, 8, 12, 18, 27, 40];
/// Most times one pass is taken back.
const MAX_BACK: usize = 200;

struct At {
    pose: Pose,
    /// The turn that led here.
    t: f64,
    load: f64,
    mark: usize,
    /// The step here cleared new stock (at least a [`FRESH`] share of a
    /// bite's).
    fresh: bool,
}

pub(super) struct Steer<'a, S: Stock> {
    pub grid: &'a mut S,
    pub cutter: &'a Cutter,
    /// The legal centres less [`INSET`]: the steering keeps to them.
    pub fence: &'a Fence,
    /// The legal centres.
    pub hard: &'a Fence,
    pub law: Law,
    /// The walks kept so far: no step crosses one (law (a)), nor an earlier
    /// chord of its own pass.
    pub barrier: Option<&'a Barrier>,
}

/// The middle of a chord: where [`Steer::walk`] reads it besides its end.
fn mid(a: Point2, b: Point2) -> Point2 {
    Point2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y))
}

pub(super) fn turned(u: Point2, a: f64) -> Point2 {
    let (s, c) = a.sin_cos();
    Point2::new(u.x * c - u.y * s, u.x * s + u.y * c)
}

impl<S: Stock> Steer<'_, S> {
    /// The pose a step on, turning `t` (-1 sharpest away from the stock,
    /// 1 sharpest toward it), `len` mm along the arc.
    fn next(&self, a: Pose, t: f64, len: f64) -> Pose {
        let da = t * len / self.law.turn * if self.law.climb { -1.0 } else { 1.0 };
        let chord = if da.abs() > 1e-9 { len * (0.5 * da).sin() / (0.5 * da) } else { len };
        let m = turned(a.u, 0.5 * da);
        Pose { p: Point2::new(a.p.x + chord * m.x, a.p.y + chord * m.y), u: turned(a.u, da) }
    }

    /// Is there a legal way on from `a`: turning away from the stock at the
    /// sharpest for some while and then straight on?
    fn open(&self, a: Pose) -> bool {
        let (rho, fine) = (self.law.turn, 0.5 * self.law.step);
        let n = (std::f64::consts::PI * rho / fine.min(0.1 * rho)).ceil() as usize;
        let len = std::f64::consts::PI * rho / n as f64;
        let mut q = a;
        for _ in 0..n {
            if self.fence.depth(q.p).is_none() {
                return false;
            }
            if self.fence.ray(q.p, q.u, 2.0 * rho + self.law.step, fine) {
                return true;
            }
            q = self.next(q, -1.0, len);
        }
        true
    }

    /// The most overlap on the step from `a` to `q`: where it ends, read
    /// along the arc and along its chord (what a polyline posts), and where
    /// it starts, the heading already turned. Given up over `most`.
    fn load(&self, a: Pose, q: Pose, most: f64) -> f64 {
        let (dx, dy) = (q.p.x - a.p.x, q.p.y - a.p.y);
        let len = dx.hypot(dy).max(1e-12);
        let u = Point2::new(dx / len, dy / len);
        let mut l = self.cutter.upto(self.grid, q.p, q.u, most);
        for p in [q.p, a.p] {
            if l > most {
                break;
            }
            l = l.max(self.cutter.upto(self.grid, p, u, most));
        }
        l
    }

    /// With the arc front on (phase 3, change C): does the step from `a` to
    /// `q` hold the limit at the stations the re-walk reads it at ([`Self::walk`]:
    /// every half step along the chord, heading along it), short of its end,
    /// which [`Self::load`] reads already? The steering pins the ends at the
    /// target on an exact model, so a peak between them would fail the walk.
    /// Always true with the switch off (no read).
    fn mid_ok(&self, a: Point2, q: Point2) -> bool {
        if !super::dual::arcfront_on() {
            return true;
        }
        let (dx, dy) = (q.x - a.x, q.y - a.y);
        let len = dx.hypot(dy);
        if len <= 1e-12 {
            return true;
        }
        let u = Point2::new(dx / len, dy / len);
        let n = (len / (0.5 * self.law.step)).ceil().max(1.0) as usize;
        (1..n).all(|k| {
            let t = len * k as f64 / n as f64;
            let p = Point2::new(a.x + t * u.x, a.y + t * u.y);
            self.cutter.upto(self.grid, p, u, self.law.limit) <= self.law.limit
        })
    }

    /// Would chord `i` of the pass, `a` to `q`, cross a kept walk or an
    /// earlier chord of the pass? Read only once the pass cuts ([`ON_RUN`]):
    /// a start stands behind the last track and crosses it on its way in, a
    /// head the plan splits off (`plan`).
    fn blocked(&self, own: &Own, i: usize, a: Point2, q: Point2) -> bool {
        own.on && (self.barrier.is_some_and(|b| b.crosses(a, q)) || own.crosses(i, a, q))
    }

    /// The next pose, with a way on: the most toward the stock that holds
    /// the target; else (the stock comes toward the cutter) the least turn
    /// away that holds the limit.
    ///
    /// Looked for from the turn `t0` of the last step on, so the cutter
    /// holds on to the front it is cutting.
    fn choose(&self, a: Pose, t0: f64, own: &Own, i: usize) -> Result<(Pose, f64, f64), End> {
        let step = self.law.step;
        let cap = self.law.limit - SPARE;
        let good = |t: f64| {
            let q = self.next(a, t, step);
            let most = if t < 0.0 { cap } else { self.law.target };
            let l = self.load(a, q, most);
            (l <= most && self.mid_ok(a.p, q.p) && self.fence.depth(mid(a.p, q.p)).is_some() && self.open(q) && !self.blocked(own, i, a.p, q.p)).then_some((q, l, t))
        };
        let (mut best, mut bad) = (good(t0), None);
        let toward = if best.is_some() { 1.0 } else { -1.0 };
        let mut wide = 1.0 / TRIES as f64;
        let mut t = t0;
        while (toward > 0.0 && t < 1.0) || (toward < 0.0 && t > -1.0) {
            let m = (t + toward * wide).clamp(-1.0, 1.0);
            let g = good(m);
            if toward > 0.0 && g.is_none() {
                bad = Some(m);
                break;
            }
            if toward < 0.0 {
                bad = Some(t);
            }
            t = m;
            wide *= 2.0;
            if g.is_some() {
                best = g;
                if toward < 0.0 {
                    break;
                }
            }
        }
        if toward > 0.0 && bad.is_none() {
            // Even the sharpest turn toward the stock reads under the
            // target: the turn that bites most, the least of a tie, so the
            // cutter does not circle at the free turn short of the stock.
            // In the air (nothing bites) the sharpest turn stands.
            // Read from straight on (or `t0`, if it turns away) up: past the
            // peak the cutter would turn on off the front it cuts.
            let lo = t0.min(0.0);
            let mut most: Option<(Pose, f64, f64)> = None;
            for k in 0..=TRIES {
                let m = lo + (1.0 - lo) * k as f64 / TRIES as f64;
                if let Some(g) = good(m).filter(|g| g.1 <= self.law.target)
                    && most.is_none_or(|b| g.1 > b.1)
                {
                    most = Some(g);
                }
            }
            if most.is_some_and(|g| g.1 > 0.0) {
                best = most;
            }
        }
        if let Some(mut b) = best {
            if let Some(mut bad) = bad {
                while bad - b.2 > FINE_TURN {
                    match good(0.5 * (bad + b.2)) {
                        Some(g) => b = g,
                        None => bad = 0.5 * (bad + b.2),
                    }
                }
            }
            return Ok(b);
        }
        // Beside the edge the sampled way on may fail by a hair: the
        // sharpest turn away is the way on the last step was chosen with.
        let q = self.next(a, -1.0, step);
        let l = self.load(a, q, cap);
        if self.hard.depth(q.p).is_none() || self.hard.depth(mid(a.p, q.p)).is_none() || self.blocked(own, i, a.p, q.p) {
            Err(End::Wall)
        } else if l > cap || !self.mid_ok(a.p, q.p) {
            Err(End::Full)
        } else {
            Ok((q, l, -1.0))
        }
    }

    fn push(&mut self, w: &mut Vec<At>, own: &mut Own, (pose, load, t): (Pose, f64, f64)) {
        let mark = self.grid.mark();
        let mut fresh = false;
        let (mut cleared_t, mut need_t) = (0.0, 0.0);
        // Read before the step cuts: what the cutter met arriving here.
        let before = if super::stats::tracing() { Some(self.grid.loads_both(self.cutter, pose.p, pose.u)) } else { None };
        if let Some(a) = w.last() {
            own.push(w.len().saturating_sub(1), a.pose.p, pose.p);
            let cleared = self.grid.cut(a.pose.p, pose.p, self.law.r);
            let len = (pose.p.x - a.pose.p.x).hypot(pose.p.y - a.pose.p.y);
            fresh = cleared >= FRESH * self.law.bite * 2.0 * self.law.r * len;
            (cleared_t, need_t) = (cleared, FRESH * self.law.bite * 2.0 * self.law.r * len);
        }
        super::stats::with(|s| s.steps += 1);
        own.run = if fresh && load > self.law.bite { own.run + 1 } else { 0 };
        own.on |= own.run >= ON_RUN;
        if super::stats::tracing() {
            let (g, f) = before.unwrap_or((f64::NAN, f64::NAN));
            let d = self.barrier.map_or(f64::INFINITY, |b| b.nearest(pose.p));
            eprintln!(
                "TRACE {} x {:.4} y {:.4} t {:+.4} load {:.4} grid {:.4} front {:.4} fresh {} cleared {:.5} need {:.5} kept_walk {:.4} run {} on {}",
                w.len(), pose.p.x, pose.p.y, t, load, g, f, u8::from(fresh), cleared_t, need_t, d, own.run, own.on
            );
        }
        w.push(At { pose, t, load, mark, fresh });
    }

    fn pop_to(&mut self, w: &mut Vec<At>, own: &mut Own, n: usize) {
        if let Some(a) = w.get(n) {
            self.grid.undo(a.mark);
        }
        super::stats::with(|s| s.popped += w.len().saturating_sub(n.max(1)));
        if super::stats::tracing() {
            eprintln!("TRACE pop {} -> {}", w.len(), n.max(1));
        }
        w.truncate(n.max(1));
        own.truncate(w.len().saturating_sub(1));
    }

    /// The overlap cannot be held at the end of `w`: take the cutter back
    /// and turn it away from the stock earlier, the latest place that gets
    /// it past. `false` (and `w` as it was) where none does.
    fn turn_earlier(&mut self, w: &mut Vec<At>, own: &mut Own, floor: usize) -> bool {
        let full = w.len();
        let tail: Vec<(Pose, f64, f64)> = w.iter().map(|a| (a.pose, a.load, a.t)).collect();
        for k in BACK {
            if full <= k + floor {
                break;
            }
            self.pop_to(w, own, full - k);
            let mut good = 0;
            // Past the place it stuck at, with a third of the width spare.
            for _ in 0..2 * k + 8 {
                let Some(a) = w.last() else { break };
                let q = self.next(a.pose, -1.0, self.law.step);
                let l = self.load(a.pose, q, f64::INFINITY);
                if l > self.law.limit - SPARE || !self.mid_ok(a.pose.p, q.p) || self.hard.depth(q.p).is_none() || self.hard.depth(mid(a.pose.p, q.p)).is_none() || self.blocked(own, w.len().saturating_sub(1), a.pose.p, q.p) {
                    good = 0;
                    break;
                }
                self.push(w, own, (q, l, -1.0));
                good += 1;
                if good > k && l < 0.67 * self.law.target {
                    break;
                }
            }
            if good > k {
                return true;
            }
            self.pop_to(w, own, full - k);
            for &s in &tail[full - k..] {
                self.push(w, own, s);
            }
        }
        false
    }

    /// One pass from `s`, cutting the grid as it goes (undo to the mark it
    /// began at takes it back). Its air ends are trimmed.
    pub fn pass(&mut self, s: &Start) -> Pass {
        let law = self.law;
        let traced = super::stats::begin_pass();
        if traced {
            eprintln!("TRACE pass {} from ({:.4}, {:.4}) heading ({:.4}, {:.4})", super::stats::pass_no(), s.pose.p.x, s.pose.p.y, s.pose.u.x, s.pose.u.y);
        }
        let mark = self.grid.mark();
        let mut w: Vec<At> = vec![At { pose: s.pose, t: 0.0, load: 0.0, mark, fresh: false }];
        let mut own = Own::default();
        let mut end = End::Cap;
        // Straight on to the place the pass was asked to start cutting at.
        let n = (s.straight / law.step).ceil().max(0.0) as usize;
        for _ in 0..n {
            let Some(a) = w.last() else { break };
            let q = self.next(a.pose, 0.0, s.straight / n as f64);
            let l = self.load(a.pose, q, law.target);
            if l > law.target || !self.mid_ok(a.pose.p, q.p) || !self.open(q) || self.blocked(&own, w.len().saturating_sub(1), a.pose.p, q.p) {
                break;
            }
            self.push(&mut w, &mut own, (q, l, 0.0));
        }
        let (mut back, mut floor) = (0, 0);
        let most_idle = (IDLE_PER_R * law.r).max(1.5 * std::f64::consts::PI * law.turn);
        let mut idle = 0.0;
        while w.len() < MAX_STEPS {
            let Some(a) = w.last() else { break };
            match self.choose(a.pose, a.t, &own, w.len().saturating_sub(1)) {
                Ok((q, l, t)) => {
                    self.push(&mut w, &mut own, (q, l, t));
                    let fresh = w.last().is_some_and(|a| a.fresh);
                    idle = if l > law.bite && fresh { 0.0 } else { idle + law.step };
                    if idle > most_idle {
                        end = End::OutOfCut;
                        break;
                    }
                }
                Err(why) => {
                    if why == End::Full && back < MAX_BACK && self.turn_earlier(&mut w, &mut own, floor) {
                        super::stats::with(|s| s.backs += 1);
                        back += 1;
                        // Never back over the same place twice.
                        floor = w.len().saturating_sub(4);
                        continue;
                    }
                    if why == End::Full {
                        super::stats::with(|s| s.back_fails += 1);
                    }
                    end = why;
                    break;
                }
            }
        }
        super::stats::with(|s| {
            s.passes += 1;
            let i = match end {
                End::OutOfCut => 0,
                End::Full => 1,
                End::Wall => 2,
                End::Cap => 3,
            };
            if let Some(n) = s.ends.get_mut(i) {
                *n += 1;
            }
        });
        // The air at the end is the link planner's.
        while w.len() > 1 && w.last().is_some_and(|a| a.load <= law.bite || !a.fresh) {
            w.pop();
        }
        super::stats::end_pass();
        let heading = w.last().map(|a| a.pose.u);
        Pass { pts: w.iter().map(|a| a.pose.p).collect(), loads: w.iter().skip(1).map(|a| a.load).collect(), end, back, heading }
    }

    /// Walk `pts` as posted, cutting: the most overlap read along each
    /// chord (every half step), or `None` at the first chord over the limit
    /// or off the legal centres (the grid is then cut up to there).
    pub fn walk(&mut self, pts: &[Point2], limit: f64) -> Option<Vec<f64>> {
        let mut out = Vec::with_capacity(pts.len());
        for s in pts.windows(2) {
            let (a, b) = (s[0], s[1]);
            let len = (b.x - a.x).hypot(b.y - a.y);
            if len <= 1e-12 {
                out.push(0.0);
                continue;
            }
            let u = Point2::new((b.x - a.x) / len, (b.y - a.y) / len);
            let n = (len / (0.5 * self.law.step)).ceil().max(1.0) as usize;
            let (mut prev, mut worst) = (a, 0.0f64);
            for k in 1..=n {
                let t = len * k as f64 / n as f64;
                let q = Point2::new(a.x + t * u.x, a.y + t * u.y);
                self.hard.depth(q)?;
                worst = worst.max(self.cutter.overlap(self.grid, q, u));
                if worst > limit {
                    if limit.is_finite() && super::stats::starts_listed() {
                        let ci = pts.windows(2).position(|w| w[0] == a && w[1] == b).unwrap_or(usize::MAX);
                        let (g, f) = self.grid.loads_both(self.cutter, q, u);
                        eprintln!("WALKFAIL pass {} chord {ci} of {} at ({:.4}, {:.4}) load {worst:.4} grid {g:.4} front {f:.4} limit {limit:.4}", super::stats::pass_no(), pts.len().saturating_sub(1), q.x, q.y);
                    }
                    if limit.is_finite() {
                        super::stats::with(|s| {
                            s.walk_fails += 1;
                            if s.walk_fail_loads.len() < 12 {
                                s.walk_fail_loads.push(worst);
                            }
                        });
                    }
                    return None;
                }
                self.grid.cut(prev, q, self.law.r);
                prev = q;
            }
            out.push(worst);
        }
        Some(out)
    }
}

/// `pts` with each inner point moved to the mean of it and its neighbours'
/// middle: the turns are averaged too, so none gets tighter.
pub(super) fn smoothed(pts: &[Point2]) -> Vec<Point2> {
    let mut out = pts.to_vec();
    for (o, w) in out.iter_mut().skip(1).zip(pts.windows(3)) {
        *o = Point2::new(0.25 * (w[0].x + 2.0 * w[1].x + w[2].x), 0.25 * (w[0].y + 2.0 * w[1].y + w[2].y));
    }
    out
}

/// How far (mm) a pass may read under the minimum cutting radius on the
/// three-point circumradius: float and sampling noise, nothing more.
pub(super) const RADIUS_TOL: f64 = 1e-3;

/// The smallest three-point circumradius over the points (mm); infinite
/// for a straight run. Points closer than 1e-9 mm are one point.
pub(super) fn min_radius(pts: &[Point2]) -> f64 {
    let mut m = f64::INFINITY;
    for w in pts.windows(3) {
        let (a, b, c) = (w[0], w[1], w[2]);
        let (ab, bc, ca) = ((b.x - a.x).hypot(b.y - a.y), (c.x - b.x).hypot(c.y - b.y), (a.x - c.x).hypot(a.y - c.y));
        let cross = ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)).abs();
        if ab > 1e-9 && bc > 1e-9 && ca > 1e-9 && cross > 0.0 {
            m = m.min(ab * bc * ca / (2.0 * cross));
        }
    }
    m
}

/// Most doublings of the parts [`densified`] draws one corner in: a 0.1 rad
/// corner at a 2 mm radius needs four parts for 2e-4 mm; 256 is far past any
/// corner a plan steers.
const DENSE_PARTS: usize = 256;

/// The radius (mm) [`densified`] rounds a corner at for a minimum radius
/// `rho`: a hair over it, so each arc's points read no tighter than `rho`
/// to [`RADIUS_TOL`].
fn round_at(rho: f64) -> f64 {
    rho + 0.5 * RADIUS_TOL
}

/// The signed turn (rad, positive left) at `b` from chord `a`-`b` to chord
/// `b`-`c`, and the two chord lengths.
fn corner(a: Point2, b: Point2, c: Point2) -> (f64, f64, f64) {
    let (ux, uy, vx, vy) = (b.x - a.x, b.y - a.y, c.x - b.x, c.y - b.y);
    ((ux * vy - uy * vx).atan2(ux * vx + uy * vy), ux.hypot(uy), vx.hypot(vy))
}

/// Whether a corner of `turn` (rad) is one [`densified`] rounds.
fn rounds(turn: f64, lu: f64, lv: f64) -> bool {
    lu > 1e-9 && lv > 1e-9 && turn.abs() > 1e-12 && turn.abs() < std::f64::consts::FRAC_PI_2
}

/// How far along each chord (mm) [`densified`] rounds each inner point's
/// corner of `pts`: as far as an arc of [`round_at`]`(rho)` needs, but no
/// further than its chord before leaves after the corner before it, nor
/// past the share of its chord after that the next corner needs (up to
/// half of it). Zero where the corner is not rounded.
fn reaches(pts: &[Point2], rho: f64) -> Vec<f64> {
    let need = |w: &[Point2]| {
        let (turn, lu, lv) = corner(w[0], w[1], w[2]);
        if rounds(turn, lu, lv) { round_at(rho) * (0.5 * turn.abs()).tan() } else { 0.0 }
    };
    let needs: Vec<f64> = pts.windows(3).map(need).collect();
    let mut out = Vec::with_capacity(needs.len());
    let mut used = 0.0f64;
    for (i, w) in pts.windows(3).enumerate() {
        let (_, lu, lv) = corner(w[0], w[1], w[2]);
        let next = needs.get(i + 1).map_or(0.0, |n| n.min(0.5 * lv));
        let t = needs.get(i).copied().unwrap_or(0.0).min((lu - used).max(0.0)).min((lv - next).max(0.0));
        out.push(t);
        used = t;
    }
    out
}

/// Whether the corner at `q[1]`, the first inner point of a path, is
/// rounded by [`densified`] at no less than `rho` (mm): a cut whose first
/// chord meets its second at a sharper corner turns tighter there than
/// `rho`, however wide the circle through the three points is.
pub(super) fn head_holds(q: &[Point2], rho: f64) -> bool {
    let Some(w) = q.get(..3) else { return true };
    let (turn, lu, lv) = corner(w[0], w[1], w[2]);
    if turn.abs() <= 1e-12 {
        return true;
    }
    rounds(turn, lu, lv) && reaches(q, rho).first().is_some_and(|t| *t / (0.5 * turn.abs()).tan() >= rho)
}

/// `pts` drawn with each inner point's corner rounded by an arc tangent to
/// its two chords, a hair over the minimum radius `rho` (mm) where the
/// chords give it room ([`reaches`]), so the path turns no tighter than
/// `rho` between its points as the post's gate reads it (`min_turn`), and
/// stands as little off the points the plan read as that allows. Each arc
/// is split into the fewest equal parts that stand no more than `tol` (mm)
/// off it. The ends stay put; a corner with a chord of no length, or one
/// that turns back, stays as it is.
pub(super) fn densified(pts: &[Point2], rho: f64, tol: f64) -> Vec<Point2> {
    let mut out = Vec::with_capacity(4 * pts.len());
    out.extend(pts.first().copied());
    for (w, t) in pts.windows(3).zip(reaches(pts, rho)) {
        let (a, b) = (w[0], w[1]);
        let (turn, lu, _) = corner(a, b, w[2]);
        if t <= 1e-12 {
            out.push(b);
            continue;
        }
        let (ux, uy) = ((b.x - a.x) / lu, (b.y - a.y) / lu);
        // Signed radius: positive turns left.
        let rr = t / (0.5 * turn).tan();
        let mut m = 1usize;
        while m < DENSE_PARTS && rr.abs() * (1.0 - (0.5 * turn / m as f64).cos()) > tol {
            m *= 2;
        }
        let start = Point2::new(b.x - t * ux, b.y - t * uy);
        out.push(start);
        for k in 1..=m {
            let f = turn * k as f64 / m as f64;
            let (along, off) = (rr * f.sin(), rr * (1.0 - f.cos()));
            out.push(Point2::new(start.x + along * ux - off * uy, start.y + along * uy + off * ux));
        }
    }
    if let (Some(&last), true) = (pts.last(), pts.len() > 1) {
        out.push(last);
    }
    out.dedup_by(|q, p| (q.x - p.x).hypot(q.y - p.y) <= 1e-12);
    out
}

/// `smoothed` applied up to `times` times, each round kept only while the
/// path still holds the minimum cutting radius `turn` (to [`RADIUS_TOL`]):
/// smoothing pulls an arc in, so a path steered at the minimum would
/// otherwise come out under it. The raw path is the floor of the loop.
pub(super) fn smoothed_holding(raw: &[Point2], turn: f64, times: usize) -> Vec<Point2> {
    let floor = turn - RADIUS_TOL;
    let mut p = raw.to_vec();
    for _ in 0..times {
        let next = smoothed(&p);
        if min_radius(&next) < floor {
            break;
        }
        p = next;
    }
    p
}

