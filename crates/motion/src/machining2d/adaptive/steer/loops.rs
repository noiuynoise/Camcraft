//! Loops along a narrow lane: where the legal centres are narrower than
//! the tool and a plain pass can only cross the stock (it ends at the far
//! wall after a few mm), the cutter runs one long pass of loops down the
//! lane. Each loop cuts its half toward the stock as a steered pass (the
//! path planner, held at the target) and comes back through what it
//! cleared on arcs and a straight. The rule (spiral passes first, loops
//! where those cannot clear, then repeat) is the user's (2D Adaptive
//! ledger, 2026-12-14). The trochoidal slot (loops whose centre advances)
//! is general machining knowledge. The way back is the left-straight-left
//! curve of Dubins (1957), textbook geometry. Reading the lane, steering
//! each cutting half and placing the next start are ours.

use crate::geo2d::Point2;

use super::fence::Fence;
use super::link::SIDE_FILM;
use super::path::{Pose, RADIUS_TOL, Start, Steer, min_radius};
use super::stock::Stock;

/// The lane is read across in these steps (deg), then this fine.
const COARSE_DEG: f64 = 3.0;
const FINE_DEG: f64 = 0.25;
/// A lane is at most this many tool radii across (legal centres): wider
/// ones a plain pass clears along its length.
const LANE_PER_R: f64 = 2.0;
/// The points of a loop are this far apart (mm) at most.
const PITCH: f64 = 0.1;
/// The next cutting half starts this far (mm) behind where the last one
/// first bit.
const BACK_OFF: f64 = 0.1;
/// A cutting half has met the front where it first reads this share of
/// the target: what it reads before is the film the last loops left.
const ENGAGED: f64 = 0.5;
/// The first start is moved back this far (mm) at a time until its half
/// begins in air.
const FIRST_BACK: f64 = 0.5;
/// A loop that clears less than this (mm2) ends the loops.
const MIN_LOOP: f64 = 0.5;
/// Loops in a row that clear under [`MIN_LOOP`] each end the loops.
const THIN_ROW: usize = 8;
/// Most loops of one pass.
const MAX_LOOPS: usize = 2000;
/// The way back through air may read this (of D) at most: it runs on the
/// wrong side of the stock, so it must cut nothing.
pub(super) const BACK_LOAD: f64 = 0.005;
/// The way back may finish the film its cutting half ended on over this
/// much (mm) of its start, under the limit.
const TAPER: f64 = 1.0;
/// Kept off the edge of the legal centres (mm): the loops are read on the
/// exact edge (every point is checked on it again as it is cut), so they
/// clear the stock up to the wall as the plain passes do.
const EDGE: f64 = 0.0005;

/// A lane through a point: its axis `a` (unit, toward the standing stock),
/// the way across `d` (unit; the stock on the right of a stroke along `d`
/// for climb), and its middle `o` across at the point it was read at.
#[derive(Clone, Copy, Debug)]
pub(super) struct Lane {
    pub o: Point2,
    pub a: Point2,
    pub d: Point2,
}

/// How far (mm) the legal centres of `fence` go from `p` along the unit
/// `u`, up to `most`; `None` where `p` is not legal.
fn reach(fence: &Fence, p: Point2, u: Point2, most: f64) -> Option<f64> {
    fence.depth(p)?;
    let at = |s: f64| Point2::new(p.x + s * u.x, p.y + s * u.y);
    let (mut s, step) = (0.0, 0.05);
    while s < most {
        let n = (s + step).min(most);
        if fence.depth(at(n)).is_none() {
            let (mut ok, mut bad) = (s, n);
            while bad - ok > 1e-4 {
                let m = 0.5 * (ok + bad);
                if fence.depth(at(m)).is_some() { ok = m } else { bad = m }
            }
            return Some(ok);
        }
        s = n;
    }
    Some(most)
}

fn unit_at(deg: f64) -> Point2 {
    let (s, c) = deg.to_radians().sin_cos();
    Point2::new(c, s)
}

/// The lane through `p`, where the legal centres of `fence` there are at
/// most [`LANE_PER_R`] radii across: the narrowest chord through `p`
/// across them gives the way across, and the axis points to where stock
/// still stands (`stock_at`). `None` where `p` is not in such a lane.
pub(super) fn lane(fence: &Fence, p: Point2, r: f64, climb: bool, stock_at: impl Fn(Point2) -> bool) -> Option<Lane> {
    let most = LANE_PER_R * r;
    let chord = |deg: f64| -> Option<(f64, f64)> {
        let u = unit_at(deg);
        let f = reach(fence, p, u, most)?;
        let b = reach(fence, p, Point2::new(-u.x, -u.y), most)?;
        Some((f, b))
    };
    let mut best: Option<(f64, f64)> = None;
    let mut deg = 0.0;
    while deg < 180.0 {
        let (f, b) = chord(deg)?;
        if best.is_none_or(|x| f + b < x.1) {
            best = Some((deg, f + b));
        }
        deg += COARSE_DEG;
    }
    let (mut at, _) = best?;
    let mut w = f64::INFINITY;
    let mut deg = at - COARSE_DEG;
    while deg <= at + COARSE_DEG {
        let (f, b) = chord(deg)?;
        if f + b < w {
            (w, at) = (f + b, deg);
        }
        deg += FINE_DEG;
    }
    // NaN is refused too, as the negated `<` it replaces refused it.
    if w.is_nan() || w >= most {
        return None;
    }
    let (f, b) = chord(at)?;
    let across = unit_at(at);
    let o = Point2::new(p.x + 0.5 * (f - b) * across.x, p.y + 0.5 * (f - b) * across.y);
    // The axis: toward the nearer standing stock along it.
    let ax = Point2::new(-across.y, across.x);
    let first = |s: f64| {
        let mut t = 0.0;
        while t < 400.0 {
            if stock_at(Point2::new(o.x + s * t * ax.x, o.y + s * t * ax.y)) {
                return Some(t);
            }
            t += 0.05;
        }
        None
    };
    let a = match (first(1.0), first(-1.0)) {
        (Some(x), Some(y)) if y < x => Point2::new(-ax.x, -ax.y),
        (None, Some(_)) => Point2::new(-ax.x, -ax.y),
        (None, None) => return None,
        _ => ax,
    };
    // Climb: the stock (along `a`) on the right of a stroke along `d`.
    let d = if climb { Point2::new(-a.y, a.x) } else { Point2::new(a.y, -a.x) };
    Some(Lane { o, a, d })
}

impl Lane {
    fn at(&self, u: f64, v: f64) -> Point2 {
        Point2::new(self.o.x + u * self.a.x + v * self.d.x, self.o.y + u * self.a.y + v * self.d.y)
    }

    /// The legal centres across the lane at `u` along it: (bottom, top)
    /// along `d`, kept [`EDGE`] off the edge.
    fn across(&self, fence: &Fence, u: f64, most: f64) -> Option<(f64, f64)> {
        let p = self.at(u, 0.0);
        let top = reach(fence, p, self.d, most)?;
        let bot = reach(fence, p, Point2::new(-self.d.x, -self.d.y), most)?;
        Some((-bot + EDGE, top - EDGE))
    }
}


impl Lane {
    /// `p` in the lane frame: (along `a`, along `d`).
    fn frame(&self, p: Point2) -> (f64, f64) {
        let (x, y) = (p.x - self.o.x, p.y - self.o.y);
        (x * self.a.x + y * self.a.y, x * self.d.x + y * self.d.y)
    }

    /// The heading (rad, in the lane frame) of the chord from `p` to `q`.
    fn heading(&self, p: Point2, q: Point2) -> f64 {
        let ((u0, v0), (u1, v1)) = (self.frame(p), self.frame(q));
        (v1 - v0).atan2(u1 - u0)
    }
}

/// The way back in the lane frame from `p0` heading `th0` to `p1` heading
/// `th1` (rad): an arc of radius `rho` turning counter-clockwise in the
/// frame (away from the stock), a straight, and a second such arc (the
/// left-straight-left curve of Dubins 1957; textbook geometry). Its points
/// every [`PITCH`] at most; `p0` left out, `p1` last.
fn back_way(p0: (f64, f64), th0: f64, p1: (f64, f64), th1: f64, rho: f64) -> Vec<(f64, f64)> {
    let tau = std::f64::consts::TAU;
    let centre = |p: (f64, f64), th: f64| (p.0 - rho * th.sin(), p.1 + rho * th.cos());
    let on = |c: (f64, f64), th: f64| (c.0 + rho * th.sin(), c.1 - rho * th.cos());
    let (c1, c2) = (centre(p0, th0), centre(p1, th1));
    let (dx, dy) = (c2.0 - c1.0, c2.1 - c1.1);
    let gap = dx.hypot(dy);
    let phi = if gap > 1e-9 { dy.atan2(dx) } else { th1 };
    let sweep = |from: f64, to: f64| {
        let s = (to - from).rem_euclid(tau);
        if s > tau - 1e-6 { 0.0 } else { s }
    };
    let mut out = Vec::new();
    let arc = |out: &mut Vec<(f64, f64)>, c: (f64, f64), from: f64, sw: f64| {
        let n = (rho * sw / PITCH).ceil() as usize;
        for k in 1..=n {
            out.push(on(c, from + sw * k as f64 / n as f64));
        }
    };
    arc(&mut out, c1, th0, sweep(th0, phi));
    let (t1, t2) = (on(c1, phi), on(c2, phi));
    let n = (gap / PITCH).ceil() as usize;
    for k in 1..=n {
        let t = k as f64 / n as f64;
        out.push((t1.0 + t * (t2.0 - t1.0), t1.1 + t * (t2.1 - t1.1)));
    }
    arc(&mut out, c2, phi, sweep(phi, th1));
    match out.last_mut() {
        Some(l) => *l = p1,
        None => out.push(p1),
    }
    out
}

/// The way back `way` read `l` (each chord's most overlap, the limit held):
/// it may finish the film where its cutting half ended over its first
/// [`TAPER`] mm, and from its first chord under [`BACK_LOAD`] on it cuts
/// nothing.
fn back_cuts_nothing(way: &[Point2], l: &[f64]) -> bool {
    let mut run = 0.0;
    let mut tapering = true;
    for (w, &x) in way.windows(2).zip(l) {
        tapering &= x > BACK_LOAD;
        if tapering {
            run += (w[1].x - w[0].x).hypot(w[1].y - w[0].y);
            if run > TAPER {
                return false;
            }
        } else if x > BACK_LOAD {
            return false;
        }
    }
    true
}

/// The chords of the way back `way` (read `l`) that taper off the film: the
/// index of the point where its leading chords over [`BACK_LOAD`] end.
fn taper_end(l: &[f64]) -> usize {
    l.iter().take_while(|&&x| x > BACK_LOAD).count()
}

/// The loops as cut: the points (from the pass's start on), the most
/// overlap along each chord, how many loops, and the advance (mm) of each
/// loop after the first.
pub(super) struct Loops {
    pub pts: Vec<Point2>,
    pub loads: Vec<f64>,
    pub count: usize,
    pub advances: Vec<f64>,
    /// Per loop, the indices into `pts` where its cut ends (the cutting
    /// half and its taper) and where its way back ends (the next loop's
    /// start). Equal where the loop has no way back (the last).
    pub spans: Vec<(usize, usize)>,
}

/// Run loops down `lane` from where the stock stands across it, cutting the
/// grid of `st` (each loop kept as it goes; undo to the mark the caller
/// took takes them all back). The cutting half of each loop is a steered
/// pass (`Steer::pass`): begun on the lane's near edge in cleared air,
/// heading down the lane, it runs along the edge to the stock and steers
/// across at the target, never over the limit. The way back is geometric:
/// arcs no tighter than the minimum cutting radius and a straight, through
/// what is cleared (it cuts nothing), to the next start a step behind where
/// this half first bit. `Err` names why no loop fits.
pub(super) fn run<S: Stock>(st: &mut Steer<S>, lane: &Lane) -> Result<Loops, String> {
    let law = st.law;
    let (r, turn) = (law.r, law.turn);
    let most = LANE_PER_R * r;
    let (fence, hard) = (st.fence, st.hard);
    let floor = turn - RADIUS_TOL;
    // The steered centres across the lane at `u`: (near edge, far edge).
    let edges = |u: f64| lane.across(fence, u, most);
    // The first loop's start: as far along the lane as a stroke across it
    // is clear of stock, from the lane's point on.
    let clear_at = |st: &Steer<S>, u: f64| -> Option<bool> {
        let (bot, hi) = lane.across(hard, u, most)?;
        Some(st.grid.clear(lane.at(u, bot), lane.at(u, hi), r - st.grid.margin()))
    };
    let mut back = 0.0;
    while clear_at(st, back) != Some(true) {
        back -= 0.25;
        if back < -most {
            return Err("no stroke across the lane near its point is clear of stock".into());
        }
    }
    let Some((b0, h0)) = edges(back) else { return Err("the lane has no legal centres there".into()) };
    if h0 - b0 < 2.0 * turn {
        return Err(format!(
            "the lane is {:.3} mm across (legal centres), under twice the minimum cutting radius {turn} mm: no loop turns in it",
            h0 - b0
        ));
    }
    let start_at = |u: f64| -> Option<Pose> {
        let (b, _) = edges(u)?;
        let p = lane.at(u, b);
        fence.depth(p)?;
        Some(Pose { p, u: lane.a })
    };
    let Some(mut pose) = start_at(back) else { return Err("the lane's near edge is not legal at its start".into()) };
    let mut out = Loops { pts: vec![pose.p], loads: Vec::new(), count: 0, advances: Vec::new(), spans: Vec::new() };
    let mut thin = 0usize;
    // (points, loads, loops) up to the last loop that cleared well.
    let mut kept = (1usize, 0usize, 0usize, 0usize);
    let mut last_mid: Option<f64> = None;
    let mut why = "no loop holds the target in the lane".to_string();
    for _ in 0..MAX_LOOPS {
        let before = st.grid.standing();
        let mark = st.grid.mark();
        let pass = st.pass(&Start { pose, straight: 0.0 });
        st.grid.undo(mark);
        let n = pass.pts.len();
        if n < 3 {
            why = "a cutting half found no stock".into();
            break;
        }
        // The turn across the join with the way back before it.
        let tail = out.pts.get(out.pts.len().saturating_sub(2)..).unwrap_or(&[]);
        let joined: Vec<Point2> = tail.iter().chain(pass.pts.iter().skip(1).take(2)).copied().collect();
        if min_radius(&joined) < floor {
            why = "a cutting half turns under the minimum radius where it joins the way back".into();
            break;
        }
        let Some(loads) = st.walk(&pass.pts, law.limit) else {
            st.grid.undo(mark);
            why = "a cutting half read over the limit when walked".into();
            break;
        };
        let cleared = before.saturating_sub(st.grid.standing()) as f64 * st.grid.cell() * st.grid.cell();
        thin = if cleared < MIN_LOOP { thin + 1 } else { 0 };
        if thin > THIN_ROW || cleared <= 0.0 {
            st.grid.undo(mark);
            why = "the lane is cleared".into();
            break;
        }
        let first_bite = loads.iter().position(|&l| l >= ENGAGED * law.target);
        // The first half meets the front at once (earlier passes left it
        // uneven): it starts further back, in what they cleared.
        if first_bite == Some(0) && out.count == 0 && back > -most {
            st.grid.undo(mark);
            back -= FIRST_BACK;
            if let Some(p) = start_at(back) {
                pose = p;
                out.pts = vec![p.p];
                continue;
            }
            why = "the lane's near edge is not legal behind the first start".into();
            break;
        }
        let Some(bit) = first_bite.and_then(|i| pass.pts.get(i).copied()) else {
            st.grid.undo(mark);
            why = "a cutting half cut nothing".into();
            break;
        };
        // The advance: where the half crosses the middle of the lane.
        let us = lane.frame(pose.p).0;
        let mid = edges(us).map_or(0.0, |(b, h)| 0.5 * (b + h));
        let at_mid = pass.pts.iter().map(|&p| lane.frame(p)).find(|&(_, v)| v >= mid).map(|(u, _)| u);
        if let (Some(m), Some(l)) = (at_mid, last_mid) {
            out.advances.push(m - l);
        }
        last_mid = at_mid.or(last_mid);
        out.pts.extend_from_slice(&pass.pts[1..]);
        out.loads.extend(loads);
        out.count += 1;
        out.spans.push((out.pts.len() - 1, out.pts.len() - 1));
        if cleared >= MIN_LOOP {
            kept = (out.pts.len(), out.loads.len(), out.count, out.advances.len());
        }
        // The next start: a step behind where this half met the front.
        // Never ahead of where it met the front, and never behind its own
        // start (the front moves on with each loop).
        let ub = lane.frame(bit).0;
        let un = (ub - BACK_OFF).max(us).min(ub);
        let Some(next) = start_at(un) else {
            why = "the lane's near edge is not legal at the next start".into();
            break;
        };
        // The way back, widest first.
        let (pe, pb) = (pass.pts[n - 1], pass.pts[n - 2]);
        let (fe, fn_) = (lane.frame(pe), lane.frame(next.p));
        // The heading the cutter had there, in the lane frame.
        let th = pass.heading.map_or_else(|| lane.heading(pb, pe), |u| (u.x * lane.d.x + u.y * lane.d.y).atan2(u.x * lane.a.x + u.y * lane.a.y));
        let mut rho = edges(un).map_or(turn, |(b, h)| 0.5 * (h - b)).max(turn);
        let mut back_way_done = false;
        loop {
            let mut way = vec![pe];
            way.extend(back_way(fe, th, fn_, 0.0, rho).into_iter().map(|(u, v)| lane.at(u, v)));
            let legal = way.iter().all(|&p| hard.depth(p).is_some());
            // The taper may touch the film; the side film is held past it below.
            let clear = legal && way.windows(2).all(|w| st.grid.clear(w[0], w[1], r - st.grid.margin()));
            let bend: Vec<Point2> = std::iter::once(pb).chain(way.iter().copied()).collect();
            if clear && min_radius(&bend) >= floor {
                let m = st.grid.mark();
                let walked = st.walk(&way, law.limit).filter(|l| back_cuts_nothing(&way, l));
                // Past its taper the way back stands clear of the stock by
                // the feed link's footprint, the grid as the taper left it.
                let held = walked.and_then(|l| {
                    let te = taper_end(&l);
                    st.grid.undo(m);
                    let taper = te == 0 || st.walk(&way[..=te], law.limit).is_some();
                    let side = taper && way[te..].windows(2).all(|w| st.grid.clear(w[0], w[1], r - SIDE_FILM));
                    st.grid.undo(m);
                    (side && st.walk(&way, law.limit).is_some()).then_some((l, te))
                });
                if let Some((l, te)) = held {
                    let at = out.pts.len() - 1;
                    out.pts.extend_from_slice(&way[1..]);
                    out.loads.extend(l);
                    if let Some(sp) = out.spans.last_mut() {
                        *sp = (at + te, out.pts.len() - 1);
                    }
                    back_way_done = true;
                    break;
                }
                st.grid.undo(m);
            }
            if rho <= turn {
                break;
            }
            rho = (0.8 * rho).max(turn);
        }
        if !back_way_done {
            why = "no way back from a cutting half through cleared air holds the minimum radius".into();
            break;
        }
        pose = next;
    }
    out.pts.truncate(kept.0);
    out.loads.truncate(kept.1);
    out.count = kept.2;
    out.advances.truncate(kept.3);
    out.spans.truncate(kept.2);
    if out.count == 0 {
        return Err(why);
    }
    // The air at the end is the link planner's.
    while out.loads.last().is_some_and(|&l| l <= law.bite) {
        out.loads.pop();
        out.pts.pop();
    }
    // The last loop has no way back; no span reaches past the points.
    let end = out.pts.len().saturating_sub(1);
    for sp in &mut out.spans {
        *sp = (sp.0.min(end), sp.1.min(end));
    }
    if let Some(sp) = out.spans.last_mut() {
        *sp = (end, end);
    }
    Ok(out)
}
