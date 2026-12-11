//! Trochoidal lanes of a zone (`zones`, the Trochoidal method): where the
//! zone's cutter centres form a channel, its medial line is a lane (the
//! centres offset inward by most of their half-width leave a thin strip
//! about it: the grassfire picture, Blum 1967; Held 1991, "On the
//! Computational Geometry of Pocket Machining"). Loops advance along the
//! lane from its open end, each a front arc across the lane's band cut
//! climb (Otkur & Lazoglu 2007, "Trochoidal milling", IJMTM 47), then
//! back on the floor through the crescent it cleared to the next. The
//! advance a loop is held to the load on the stock, as a pass's depth
//! is; what the lane leaves is cleared by the zone's passes after it.
//! Our own design.

use crate::geo2d::{Point2, Region};

use super::clear::Shop;
use super::map::pieces;
use super::path::{densify, dist, length, nearest_on, thinned};
use super::{FloorRouter, LoadOracle, ZoneError, entry};

/// The inward offset, as a share of the half-width, that leaves the
/// thin strip about the medial line.
const SHRINK: f64 = 0.92;
/// The lane keeps the points at least this share of the half-width off
/// the walls (its ends curl toward the corners).
const KEEP: f64 = 0.985;
/// The medial line is sampled about this often (mm).
const SAMPLE: f64 = 0.25;
/// A lane starts where this many loops in a row cross no posted walk.
const START_CLEAR: usize = 3;
/// The medial line is straightened within this share of its half-width.
const STRAIGHT: f64 = 0.05;
/// The loops keep this far (mm) inside the centres' walls.
const WALL: f64 = 0.01;
/// The angle (degrees) a front arc meets the band's wall at.
const END_DEG: f64 = 10.0;
/// A front arc is walked in chords of this many degrees at most.
const ARC_STEP_DEG: f64 = 10.0;
/// A lane shorter than this many tool radii is no lane.
const MIN_LANE_PER_R: f64 = 1.0;
/// A lane end this many tool radii (and its band) from cleared space is
/// open: its run-in reaches there (the lane keeps a radius off the zone's
/// ends, and a radius more past them is clear of the zone).
const OPEN_PER_R: f64 = 2.0;
/// A neck's lane takes the centres this many tool radii off it.
const NECK_REACH: f64 = 0.98;
/// An advance over the load is tried again this much smaller ...
const PITCH_SHRINK: f64 = 0.7;
/// ... down to this share of the tool radius.
const MIN_PITCH_PER_R: f64 = 0.01;
/// Loops a lane at most (never hang).
const MAX_LOOPS: usize = 4000;
/// Halvings the half-width is found in.
const BISECT: usize = 40;

/// The half-width of `reg`: the deepest inward offset that leaves some of it.
fn half_width(reg: &Region) -> Result<f64, ZoneError> {
    let Some((lo, hi)) = reg.bounds() else { return Ok(0.0) };
    let (mut a, mut b) = (0.0, 0.5 * (hi.x - lo.x).min(hi.y - lo.y));
    for _ in 0..BISECT {
        if b - a <= 1e-4 {
            break;
        }
        let m = 0.5 * (a + b);
        if reg.offset(-m)?.is_empty() {
            b = m;
        } else {
            a = m;
        }
    }
    Ok(a)
}

/// `pts` as `m` points spaced evenly by arc length.
fn resample(pts: &[Point2], m: usize) -> Vec<Point2> {
    let line = Line::new(pts.to_vec());
    (0..m).map(|k| line.at(line.len() * k as f64 / (m - 1).max(1) as f64)).collect()
}

/// The clearance of `p` in `reg`: its distance to the boundary, 0 outside.
fn clearance(reg: &Region, p: Point2) -> f64 {
    if !reg.contains(p) {
        return 0.0;
    }
    nearest_on(reg, p).map_or(0.0, |q| dist(p, q))
}

/// The half-width of `reg` at its throat: the deepest inward offset that
/// leaves it in one piece (a channel with wider ends is read at its
/// narrowest).
fn throat(reg: &Region) -> Result<f64, ZoneError> {
    let (mut a, mut b) = (0.0, half_width(reg)?);
    if reg.offset(-b)?.loops().len() == 1 {
        return Ok(b);
    }
    for _ in 0..BISECT {
        if b - a <= 1e-4 {
            break;
        }
        let m = 0.5 * (a + b);
        if reg.offset(-m)?.loops().len() == 1 {
            a = m;
        } else {
            b = m;
        }
    }
    Ok(a)
}

/// The medial line of the channel `reg` and its half-width (at its
/// throat), or `None` where `reg` is no single channel.
fn medial(reg: &Region) -> Result<Option<(Vec<Point2>, f64)>, ZoneError> {
    let c = throat(reg)?;
    if c <= 2.0 * WALL {
        return Ok(None);
    }
    let thin = reg.offset(-(SHRINK * c))?;
    let [one] = thin.loops() else { return Ok(None) };
    let pts = one.points();
    let n = pts.len();
    if one.area() <= 0.0 || n < 3 {
        return Ok(None);
    }
    // The strip's two ends: the farthest pair (two sweeps).
    let far = |from: Point2| (0..n).max_by(|&a, &b| dist(pts[a], from).total_cmp(&dist(pts[b], from)));
    let Some(i) = far(pts[0]) else { return Ok(None) };
    let Some(j) = far(pts[i]) else { return Ok(None) };
    if i == j {
        return Ok(None);
    }
    let side = |a: usize, b: usize| {
        let mut out = vec![pts[a]];
        let mut k = a;
        while k != b {
            k = (k + 1) % n;
            out.push(pts[k]);
        }
        out
    };
    let a = side(i, j);
    let mut b = side(j, i);
    b.reverse();
    let m = ((length(&a).max(length(&b)) / SAMPLE).ceil() as usize).clamp(2, 1 << 14);
    let line: Vec<Point2> = resample(&a, m).iter().zip(resample(&b, m)).map(|(p, q)| Point2::new(0.5 * (p.x + q.x), 0.5 * (p.y + q.y))).collect();
    // The longest run off the walls by most of the half-width.
    let (mut best, mut from) = ((0, 0), None);
    for (k, &p) in line.iter().enumerate() {
        match (clearance(reg, p) >= KEEP * c, from) {
            (true, None) => from = Some(k),
            (false, Some(f)) => {
                if k - f > best.1 - best.0 {
                    best = (f, k);
                }
                from = None;
            }
            _ => {}
        }
    }
    if let Some(f) = from
        && line.len() - f > best.1 - best.0
    {
        best = (f, line.len());
    }
    let run = line.get(best.0..best.1).unwrap_or(&[]);
    Ok((run.len() >= 2).then(|| (run.to_vec(), c)))
}

/// A polyline read by arc length.
struct Line {
    pts: Vec<Point2>,
    acc: Vec<f64>,
}

impl Line {
    fn new(pts: Vec<Point2>) -> Line {
        let mut acc = Vec::with_capacity(pts.len());
        let mut s = 0.0;
        acc.push(0.0);
        for w in pts.windows(2) {
            s += dist(w[0], w[1]);
            acc.push(s);
        }
        Line { pts, acc }
    }

    fn len(&self) -> f64 {
        self.acc.last().copied().unwrap_or(0.0)
    }

    fn at(&self, s: f64) -> Point2 {
        let n = self.pts.len();
        if n < 2 {
            return self.pts.first().copied().unwrap_or_default();
        }
        let s = s.clamp(0.0, self.len());
        let i = self.acc.partition_point(|&a| a <= s).clamp(1, n - 1);
        let (a, b) = (self.pts[i - 1], self.pts[i]);
        let l = self.acc[i] - self.acc[i - 1];
        let t = if l > 0.0 { ((s - self.acc[i - 1]) / l).clamp(0.0, 1.0) } else { 0.0 };
        Point2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t)
    }

    /// The unit direction at `s`: the chord from `s - h` to `s + h`.
    fn dir(&self, s: f64, h: f64) -> Option<Point2> {
        let (a, b) = (self.at(s - h), self.at(s + h));
        let l = dist(a, b);
        (l > 1e-9).then(|| Point2::new((b.x - a.x) / l, (b.y - a.y) / l))
    }
}

/// `p` on the output's 1e-6 mm lattice: a link lands on its lattice point,
/// so a loop's lead starts exactly where the last loop's arc started (a
/// shared vertex, not one a rounding to one side of it).
fn on_lattice(p: Point2) -> Point2 {
    let g = |v: f64| if v.is_finite() { (v * 1e6).round() / 1e6 } else { v };
    Point2::new(g(p.x), g(p.y))
}

/// One loop of a lane: run on from the last one (`on`), or the lane's
/// first (`first`: from the last loop's centre out to its start and
/// along the wall, its link landing down `lead`, along the line from
/// behind that centre).
struct Loop {
    on: Vec<Point2>,
    first: Vec<Point2>,
    lead: Vec<Point2>,
}

/// The loops of the lane `line` (from its open end), band half-width
/// `b`, advancing `pitch` a loop, as one walk in pieces: the first the
/// first front arc; each next one back through the crescent the last arc
/// cut (half an advance back along the wall it ended on, across on an arc
/// of the same radius, forward along the other wall past the last start)
/// and then its own front arc (CCW: climb). Arcs of one radius whose
/// centres advance meet only past the +-(90 - END_DEG) deg they span, so
/// no piece crosses another: the loops need no link.
fn loops(line: &Line, b: f64, pitch: f64, ccw: bool) -> Vec<Loop> {
    let rho = b / END_DEG.to_radians().cos();
    let h = (rho * rho - b * b).max(0.0).sqrt();
    let half = b.atan2(h);
    let steps = ((2.0 * half / ARC_STEP_DEG.to_radians()).ceil() as usize).max(2);
    let n = ((line.len() / pitch).floor() as usize + 1).min(MAX_LOOPS);
    let sense = if ccw { 1.0 } else { -1.0 };
    let mut out = Vec::with_capacity(n);
    // The last arc: its start and end, centre and advance.
    let mut last: Option<(Point2, Point2, Point2, Point2)> = None;
    for k in 0..n {
        let u = k as f64 * pitch;
        let Some(t) = line.dir(u, pitch.max(SAMPLE)) else { continue };
        let c = line.at(u);
        // The arc about `o` on the frame `t` from angle `a0` to `a1`.
        let arc = |o: Point2, t: Point2, a0: f64, a1: f64| -> Vec<Point2> {
            // The side unit: left of the advance for climb.
            let nv = Point2::new(-t.y * sense, t.x * sense);
            (0..=steps)
                .map(|i| {
                    let phi = a0 + (a1 - a0) * i as f64 / steps as f64;
                    on_lattice(Point2::new(o.x + rho * (phi.cos() * t.x + phi.sin() * nv.x), o.y + rho * (phi.cos() * t.y + phi.sin() * nv.y)))
                })
                .collect()
        };
        let front = arc(c, t, -half, half);
        let mut w = Vec::with_capacity(3 * steps);
        let (mut first, mut lead) = (front.clone(), Vec::new());
        if let Some((s0, e0, c0, t0)) = last {
            let c0 = on_lattice(c0);
            first.splice(0..0, [c0, s0]);
            lead = vec![on_lattice(Point2::new(c0.x - rho * t0.x, c0.y - rho * t0.y)), c0];
            let back = Point2::new(c0.x - 0.5 * pitch * t0.x, c0.y - 0.5 * pitch * t0.y);
            w.push(e0);
            w.extend(arc(back, t0, half, -half));
            w.push(s0);
        }
        w.extend(front.iter().copied());
        if let (Some(&s), Some(&e)) = (front.first(), front.last()) {
            last = Some((s, e, c, t));
        }
        out.push(Loop { on: w, first, lead });
    }
    out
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
            let Some((line, c)) = m else { continue };
            let mut line = thinned(&line, STRAIGHT * c);
            if length(&line) < MIN_LANE_PER_R * r {
                continue;
            }
            // The band: the least clearance along the straightened line.
            let room = densify(&line, SAMPLE).iter().map(|&p| clearance(&piece, p)).fold(f64::INFINITY, f64::min);
            let b = (room - WALL).min(lp.width.map_or(f64::INFINITY, |w| 0.5 * w));
            if b <= WALL {
                continue;
            }
            // The loops start at the end next to cleared space.
            let cleared = self.map.air.union(&self.map.reach.difference(&self.standing)?)?;
            let gap = |p: Point2| if cleared.contains(p) { 0.0 } else { nearest_on(&cleared, p).map_or(f64::INFINITY, |q| dist(p, q)) };
            let (Some(&first), Some(&end)) = (line.first(), line.last()) else { continue };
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

    /// One lane: its loops at the largest advance (at most the step) that
    /// holds the load, posted; none where no advance holds it.
    fn lane(&mut self, line: Line, b: f64, label: &str) -> Result<(), ZoneError> {
        let r = self.ask.r;
        let mut pitch = self.ask.step;
        loop {
            let mut walks = loops(&line, b, pitch, self.ask.climb);
            // The lane stops at its first loop that leaves the legal centres.
            if let Some(k) = walks.iter().position(|w| !entry::within(&self.map.legal, &w.on).unwrap_or(false) || !entry::within(&self.map.legal, &w.first).unwrap_or(false)) {
                walks.truncate(k);
            }
            // The lane starts past the loops that cross a posted walk at
            // its mouth (the passes of a zone before reaching into it).
            let start = (0..walks.len()).find(|&k| (k..(k + START_CLEAR).min(walks.len())).all(|j| !self.crossed(if j == k { &walks[j].first } else { &walks[j].on })));
            let Some(start) = start else {
                self.notes.push(format!("{label}: a lane of {:.1} mm takes no loops: posted passes cross them", line.len()));
                return Ok(());
            };
            walks.drain(..start);
            let mut fork = self.stock.clone();
            let mut worst = (0.0f64, Point2::default());
            for (k, w) in walks.iter().enumerate() {
                let marks = fork.walk(if k == 0 { &w.first } else { &w.on });
                for &(load, at) in &marks {
                    if load > worst.0 {
                        worst = (load, at);
                    }
                }
            }
            if worst.0 <= self.ask.limit {
                return self.post_lane(walks, (line.len(), b, pitch), label);
            }
            if pitch * PITCH_SHRINK < MIN_PITCH_PER_R * r {
                self.notes.push(format!(
                    "{label}: a lane of {:.1} mm takes no loops: they read {:.1}% of D at ({:.2}, {:.2}) at a {pitch:.3} mm advance",
                    line.len(),
                    worst.0 * 100.0,
                    worst.1.x,
                    worst.1.y
                ));
                return Ok(());
            }
            pitch *= PITCH_SHRINK;
        }
    }

    /// Does `w` cross a posted walk?
    fn crossed(&self, w: &[Point2]) -> bool {
        let mut probe = w.to_vec();
        w.len() >= 2 && self.router.uncrossed(&mut probe) != [(0, probe.len() - 1)]
    }

    /// Post the loops of a lane, run on as one walk (`len`, `b`, `pitch`: the lane's length, band half-width and
    /// advance, for the note).
    fn post_lane(&mut self, walks: Vec<Loop>, (len, b, pitch): (f64, f64, f64), label: &str) -> Result<(), ZoneError> {
        let (mut n, mut links) = (0usize, 0usize);
        let mut stop = None;
        for (k, l) in walks.into_iter().enumerate() {
            let (mut w, lead) = if n == 0 { (l.first, l.lead) } else { (l.on, Vec::new()) };
            if w.len() < 2 {
                continue;
            }
            // A loop that crosses a posted walk ends the lane.
            if self.crossed(&w) {
                stop = Some((k, "a posted pass crosses"));
                break;
            }
            if n == 0 && self.spot.is_none() {
                // The level's descent, in the air nearest the lane.
                let Some((spot, start)) = entry::descent(&self.room, self.ask, w[0]) else { return Ok(()) };
                if !entry::inside(&self.map.legal, start, w[0])? {
                    return Ok(());
                }
                self.enter(spot, label);
                w.insert(0, start);
            }
            if n == 0 {
                self.tail = Vec::new();
            }
            let unlinked = self.unlinked;
            links += self.post_runs(w, n > 0, &lead, &[])?;
            if self.unlinked > unlinked {
                stop = Some((k, "no floor link reaches"));
                break;
            }
            n += 1;
        }
        if n > 0 {
            let rho = b / END_DEG.to_radians().cos();
            self.notes.push(format!(
                "{label}: a trochoidal lane of {len:.1} mm, {n} loops of radius {rho:.2} mm at a {pitch:.3} mm advance, each back through the last one's cut on the floor, {links} floor links"
            ));
            if let Some((k, why)) = stop {
                self.notes.push(format!("{label}: the lane ends at loop {}: {why}", k + 1));
            }
        } else if let Some((_, why)) = stop {
            self.notes.push(format!("{label}: a lane of {len:.1} mm takes no loops: {why} its first"));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geo2d::Loop;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
        let Ok(l) = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]) else { panic!("loop") };
        let Ok(r) = Region::new(vec![l]) else { panic!("region") };
        r
    }

    #[test]
    fn a_channel_has_its_centre_line_and_a_square_has_none_long_enough() {
        let Ok(Some((line, c))) = medial(&rect(0.0, -1.0, 16.0, 1.0)) else { panic!("a channel") };
        assert!((c - 1.0).abs() < 1e-3, "{c}");
        assert!(line.iter().all(|p| p.y.abs() < 0.02), "{line:?}");
        assert!(length(&line) > 13.5, "{}", length(&line));
        let Ok(sq) = medial(&rect(0.0, 0.0, 20.0, 20.0)) else { panic!("square") };
        let short = sq.as_ref().is_none_or(|(l, _)| length(l) < 5.0);
        assert!(short, "{sq:?}");
    }

    #[test]
    fn the_loops_stay_in_their_band_and_advance_climb() {
        let line = Line::new(vec![Point2::new(0.0, 0.0), Point2::new(10.0, 0.0)]);
        let ws: Vec<Vec<Point2>> = loops(&line, 1.0, 0.5, true).into_iter().map(|l| l.on).collect();
        assert_eq!(ws.len(), 21);
        for w in &ws {
            assert!(w.iter().all(|p| p.y.abs() <= 1.0 + 1e-9), "{w:?}");
        }
        // A front arc runs from the right wall to the left one, ahead.
        let arc = &ws[0];
        assert!(arc[0].y < 0.0 && arc[arc.len() - 1].y > 0.0 && arc.iter().any(|p| p.x > 0.8));
        // Each later piece runs on from the last one's end, back through
        // its cut to its start, and no chord of the lane crosses another.
        assert_eq!(ws[1][0], arc[arc.len() - 1]);
        assert!(ws[1].contains(&arc[0]));
        let all: Vec<Point2> = ws.iter().flat_map(|w| w.iter().skip(usize::from(w.as_ptr() != ws[0].as_ptr())).copied()).collect();
        let cross = |a: Point2, b: Point2, c: Point2, d: Point2| {
            let o = |p: Point2, q: Point2, r: Point2| (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
            let near = |p: Point2, q: Point2| dist(p, q) < 1e-9;
            let s = |p: Point2, q0: Point2, q1: Point2| if near(p, q0) || near(p, q1) { 0.0 } else { o(q0, q1, p) };
            let (oa, ob, oc, od) = (s(c, a, b), s(d, a, b), s(a, c, d), s(b, c, d));
            oa * ob < 0.0 && oc * od < 0.0
        };
        for i in 0..all.len() - 1 {
            for j in i + 2..all.len() - 1 {
                assert!(!cross(all[i], all[i + 1], all[j], all[j + 1]), "chords {i} and {j} cross");
            }
        }
    }
}
