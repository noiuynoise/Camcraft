//! Loops along a narrow lane: where the legal centres are narrower than
//! the tool and a plain pass can only cross the stock (it ends at the far
//! wall after a few mm), the cutter runs one long pass of loops down the
//! lane: a cutting stroke across it, a turn away at the top, a stroke back
//! through what it just cleared, a turn at the bottom into the next stroke.
//! The rule (spiral passes first, loops where those cannot clear, then
//! repeat) is the user's (2D Adaptive ledger, 2026-12-14). The loop shape
//! (a stadium of two arcs and two straights, the textbook trochoidal slot
//! stretched to the lane) and the advance of each loop (the most the
//! user's overlap, read on the grid, allows at the target) are ours.

use crate::geo2d::Point2;

use super::fence::Fence;
use super::path::Steer;

/// The lane is read across in these steps (deg), then this fine.
const COARSE_DEG: f64 = 3.0;
const FINE_DEG: f64 = 0.25;
/// A lane is at most this many tool radii across (legal centres): wider
/// ones a plain pass clears along its length.
const LANE_PER_R: f64 = 2.0;
/// The points of a loop are this far apart (mm) at most.
const PITCH: f64 = 0.1;
/// The advance of a loop is found to this (mm).
const FINE_ADVANCE: f64 = 0.005;
/// A loop that clears less than this (mm2) ends the loops.
const MIN_LOOP: f64 = 0.5;
/// Loops in a row that clear under [`MIN_LOOP`] each end the loops.
const THIN_ROW: usize = 8;
/// Most loops of one pass.
const MAX_LOOPS: usize = 2000;
/// The stroke back through air may read this (of D) at most: it is a
/// stroke on the wrong side of the stock, so it must cut nothing.
const BACK_LOAD: f64 = 0.005;
/// Kept off the edge of the legal centres (mm): the loops are read on the
/// exact edge (every point is checked on it again as it is cut), so they
/// clear the stock up to the wall as the plain passes do.
const EDGE: f64 = 0.0005;

/// A lane through a point: its axis `a` (unit, toward the standing stock),
/// the way across `d` (unit; the stock on the right of a stroke along `d`
/// for climb), and the legal centres across it at the point, `lo..hi` along
/// `d` from `o`.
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
    if !(w < most) {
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

/// One loop of a trochoid in the lane frame: a circle of radius `rho`
/// about (`c` + `a` t, `mid`), t from 0 to 1, begun at its back (the side
/// away from the stock, heading against `d`) and turning counter-clockwise
/// in the frame: down the back, round, up the cutting side (heading along
/// `d`, the stock on its right for climb), over the top and back. The
/// first point (t = 0) is left out.
fn trochoid(c: f64, a: f64, rho: f64, mid: f64) -> Vec<(f64, f64)> {
    let n = ((std::f64::consts::TAU * rho / PITCH).ceil() as usize).max(16);
    (1..=n)
        .map(|k| {
            let t = k as f64 / n as f64;
            let ph = std::f64::consts::PI * (1.0 + 2.0 * t);
            (c + a * t + rho * ph.cos(), mid + rho * ph.sin())
        })
        .collect()
}

/// The loops as cut: the points (from the pass's start on), the most
/// overlap along each chord, and each loop's advance (mm).
pub(super) struct Loops {
    pub pts: Vec<Point2>,
    pub loads: Vec<f64>,
    pub advances: Vec<f64>,
}

/// Run loops down `lane` from where the stock stands across it, cutting the
/// grid of `st` (each loop kept as it goes; undo to the mark the caller
/// took takes them all back). Each loop is a turn of a trochoid as wide as
/// the lane and advances as far as the overlap read along it stays at the
/// target; none is ever over the limit, and none turns tighter than the
/// minimum cutting radius. `Err` names why no loop fits.
pub(super) fn run(st: &mut Steer, lane: &Lane) -> Result<Loops, String> {
    let law = st.law;
    let (r, turn) = (law.r, law.turn);
    let most = LANE_PER_R * r;
    let fence = st.hard;
    // The loop's circle at `c`: its middle across the lane and radius.
    let circle = |c: f64| -> Option<(f64, f64)> {
        let (b, h) = lane.across(fence, c, most)?;
        Some((0.5 * (b + h), 0.5 * (h - b)))
    };
    // The first loop's back: as far along the lane as a stroke across it
    // is clear of stock, from the lane's point on.
    let clear_at = |st: &Steer, u: f64| -> Option<bool> {
        let (bot, hi) = lane.across(fence, u, most)?;
        Some(st.grid.clear(lane.at(u, bot), lane.at(u, hi), r - st.grid.h))
    };
    let mut back = 0.0;
    while clear_at(st, back) != Some(true) {
        back -= 0.25;
        if back < -most {
            return Err("no stroke across the lane near its point is clear of stock".into());
        }
    }
    let Some((mid0, rho0)) = circle(back) else { return Err("the lane has no legal centres there".into()) };
    if rho0 < turn {
        return Err(format!(
            "the lane is {:.3} mm across (legal centres), under twice the minimum cutting radius {turn} mm: no loop turns in it",
            2.0 * rho0
        ));
    }
    let first_back = back;
    let mut c = back + rho0;
    let mut out = Loops { pts: vec![lane.at(back, mid0)], loads: Vec::new(), advances: Vec::new() };
    let mut thin = 0usize;
    // The points and loops up to the last loop that cleared well.
    let mut kept = (1usize, 0usize);
    let floor = turn - super::path::RADIUS_TOL;
    for _ in 0..MAX_LOOPS {
        // The loop advancing `a` from `c`: its points from the last one
        // cut on, or `None` where it leaves the lane or turns too tight.
        // The loop at `c0` advancing `a`, from the last two points cut (the
        // one before, for the turn read across the join): its points from
        // the last one on, or `None` where it leaves the lane or turns too
        // tight.
        let build_at = |c0: f64, before: Option<Point2>, last: Point2, a: f64| -> Option<Vec<Point2>> {
            let (m0, r0) = circle(c0)?;
            let (m1, r1) = circle(c0 + a)?;
            let (mid, rho) = (0.5 * (m0 + m1), r0.min(r1) - 0.5 * (m1 - m0).abs());
            if rho < turn {
                return None;
            }
            let mut w = vec![last];
            w.extend(trochoid(c0, a, rho, mid).iter().map(|&(u, v)| lane.at(u, v)));
            let joined: Vec<Point2> = before.into_iter().chain(w.iter().copied()).collect();
            (w.iter().all(|p| fence.depth(*p).is_some()) && super::path::min_radius(&joined) >= floor).then_some(w)
        };
        let build = |out: &Loops, a: f64| -> Option<Vec<Point2>> {
            let last = *out.pts.last()?;
            let before = out.pts.len().checked_sub(2).and_then(|i| out.pts.get(i)).copied();
            build_at(c, before, last, a)
        };
        // Does the loop advancing `a` hold the target, its back (first
        // sixth, which would cut against the asked direction) cutting
        // nothing, and the loop after it at the same advance too (else each
        // loop takes all it can and starves the next)?
        let holds = |st: &mut Steer, out: &Loops, a: f64| -> bool {
            let Some(w) = build(out, a) else { return false };
            let mark = st.grid.mark();
            let fine = |l: &[f64]| l.iter().take(l.len() / 6).all(|&x| x <= BACK_LOAD);
            let mut ok = st.walk(&w, law.target).is_some_and(|l| fine(&l));
            if ok {
                let n = w.len();
                if let Some(w2) = w.last().and_then(|&last| build_at(c + a, n.checked_sub(2).and_then(|i| w.get(i)).copied(), last, a)) {
                    ok = st.walk(&w2, law.target).is_some_and(|l| fine(&l));
                }
            }
            st.grid.undo(mark);
            ok
        };
        if !holds(st, &out, 0.0) {
            // The first loop meets the front where earlier passes left it
            // uneven: it starts further back, in what they cleared.
            if out.advances.is_empty() && back > first_back - 2.0 * r {
                back -= 0.25;
                c = back + rho0;
                out.pts = vec![lane.at(back, mid0)];
                continue;
            }
            break;
        }
        let (mut good, mut bad) = (0.0, 2.0 * r);
        if holds(st, &out, bad) {
            good = bad;
        } else {
            while bad - good > FINE_ADVANCE {
                let m = 0.5 * (good + bad);
                if holds(st, &out, m) { good = m } else { bad = m }
            }
        }
        let Some(w) = build(&out, good) else { break };
        let before = st.grid.standing();
        let mark = st.grid.mark();
        let Some(loads) = st.walk(&w, law.limit) else {
            st.grid.undo(mark);
            break;
        };
        let cleared = before.saturating_sub(st.grid.standing()) as f64 * st.grid.h * st.grid.h;
        // Loops that clear little in a row: the lane is cleared (or the
        // front is still uneven, and a few light loops even it out).
        thin = if cleared < MIN_LOOP { thin + 1 } else { 0 };
        if thin > THIN_ROW || cleared <= 0.0 {
            st.grid.undo(mark);
            break;
        }
        out.advances.push(good);
        out.pts.extend_from_slice(&w[1..]);
        out.loads.extend(loads);
        if cleared >= MIN_LOOP {
            kept = (out.pts.len(), out.advances.len());
        }
        c += good;
    }
    if std::env::var_os("STEER_LOOP_DEBUG").is_some() {
        eprintln!("ADV {}", out.advances.iter().map(|a| format!("{a:.2}")).collect::<Vec<_>>().join(" "));
    }
    out.pts.truncate(kept.0);
    out.loads.truncate(kept.0.saturating_sub(1));
    out.advances.truncate(kept.1);
    if out.advances.is_empty() {
        return Err("no loop holds the target in the lane".into());
    }
    // The air at the end is the link planner's.
    while out.loads.last().is_some_and(|&l| l <= law.bite) {
        out.loads.pop();
        out.pts.pop();
    }
    Ok(out)
}
