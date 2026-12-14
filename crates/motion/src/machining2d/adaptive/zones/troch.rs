//! Trochoidal lanes of a channel (`zones`, plan DK): where the cutter
//! centres of a zone form a channel no pass fits in, its medial line is a
//! lane (the centres offset inward by most of their half-width leave a
//! thin strip about it: the grassfire picture, Blum 1967; Held 1991, "On
//! the Computational Geometry of Pocket Machining"). It starts at the
//! front the passes left, its loops are as wide as the walls let them
//! (`trace`), and where the channel ends in stock it runs on into it, its
//! loops wider and wider, until a pass fits there (`blend`). `run` places
//! the loops. What the lane leaves is cleared by the passes after it. Our
//! own design.

use crate::geo2d::{Point2, Region};

use super::clear::Shop;
use super::medial::{Line, SAMPLE, WALL, clearance, medial};
use super::map::pieces;
use super::path::{dist, length, thinned};
use super::{FloorRouter, LoadOracle, Loops, ZoneError, entry};

mod run;
mod shape;
mod trace;
use trace::{Lane, led_on};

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
/// Loops on cleared floor, before the channel, are this wide at most (tool
/// radii each side).
const OPEN_BAND_PER_R: f64 = 1.0;
/// A neck's lane takes the centres this many tool radii off it.
const NECK_REACH: f64 = 0.98;
/// Loops of this share of the minimum cutting radius hold it (the share
/// the walks are read to, `min_turn`).
const HELD: f64 = 0.95;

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
    /// The trochoidal lanes of the channel zone `z`: each channel of its
    /// centres with an open end gets one. Whether any took a loop.
    pub(super) fn lanes(&mut self, z: &Region, lp: Loops, label: &str) -> Result<bool, ZoneError> {
        let (before, r) = (self.standing.area(), self.ask.r);
        // The centres past the opening that reach the channel: the band
        // the tool passes through.
        let centres = self.inner.intersect(&z.offset(NECK_REACH * r)?)?.difference(&self.map.wide)?;
        let asked = lp.width.map_or(f64::INFINITY, |w| 0.5 * w);
        for piece in pieces(&centres)? {
            let Some((line, c)) = medial(&piece)? else {
                self.notes.push(format!("{label}: a piece of its centres is no channel: it takes no lane"));
                continue;
            };
            let mut line = thinned(&squared(line, c), STRAIGHT * c);
            if length(&line) < MIN_LANE_PER_R * r {
                self.notes.push(format!("{label}: a lane of {:.1} mm is shorter than {MIN_LANE_PER_R} x the tool radius: it takes no loops", length(&line)));
                continue;
            }
            // The room along the straightened line, off its ends (there the
            // channel's end is nearer than its walls).
            let l = Line::new(line.clone());
            let (from, to) = (c.min(0.25 * l.len()), l.len() - c.min(0.25 * l.len()));
            let m = ((to - from) / SAMPLE).ceil().clamp(1.0, 16384.0) as usize;
            let room = (0..=m).map(|k| clearance(&piece, l.at(from + (to - from) * k as f64 / m as f64))).fold(f64::INFINITY, f64::min);
            let b = (room - WALL).min(asked);
            if b <= WALL {
                self.notes.push(format!("{label}: a lane of {:.1} mm has no room for loops ({room:.3} mm each side)", length(&line)));
                continue;
            }
            if let Some(rho) = self.ask.tune.min_radius.filter(|rho| b < HELD * rho) {
                self.notes.push(format!("{label}: the channel leaves the loops {b:.3} mm each side, the minimum cutting radius is {rho:.3} mm: it takes no loops"));
                continue;
            }
            if self.open_sided(&line, b) {
                self.notes.push(format!("{label}: a band of {:.1} mm open to the air along its side is no channel: its passes cut it from there, it takes no loops", length(&line)));
                continue;
            }
            // The loops start in cleared space, past either end: the nearer
            // first, as wide as the passes left room, then as the channel.
            let (said, mut took, mut open) = (self.notes.len(), false, false);
            for most in [b.max(OPEN_BAND_PER_R * r).min(asked), b] {
                let mut ends = Vec::new();
                for _ in 0..2 {
                    if let Some(start) = self.lane_run_on(&line, most, false)? {
                        ends.push((start, line.clone()));
                    }
                    line.reverse();
                }
                ends.sort_by(|x, y| dist(x.0, x.1[0]).total_cmp(&dist(y.0, y.1[0])));
                for (start, line) in ends {
                    open = true;
                    self.notes.truncate(said);
                    took = self.lane_from(start, line, [b, most, asked, from], label)?;
                    if took {
                        break;
                    }
                }
                if took {
                    break;
                }
            }
            if !open {
                self.notes.push(format!("{label}: a lane of {:.1} mm has no end that runs on straight to cleared space: it takes no loops", length(&line)));
            }
        }
        Ok(before - self.standing.area() > WALL)
    }

    /// The lane along `line` from `start`, on cleared floor before it:
    /// `b` is the channel's half-width, `most` the widest loop on cleared
    /// floor, `asked` the widest anywhere, `end` how far from its ends the
    /// channel's walls begin. Whether it took a loop.
    fn lane_from(&mut self, start: Point2, mut line: Vec<Point2>, [b, most, asked, end]: [f64; 4], label: &str) -> Result<bool, ZoneError> {
        line.reverse();
        let out = self.lane_run_on(&line, b, true)?;
        line.reverse();
        let mouth = dist(start, line[0]) + end;
        line.insert(0, start);
        // Cleared past its far end too, the lane runs out there; else it
        // goes on into the stock ahead, as wide as that lets it.
        let exit = out.is_none().then(|| length(&line));
        let mouths = (mouth, if out.is_some() { length(&line) - end } else { f64::INFINITY });
        match out {
            Some(p) => line.push(p),
            None if asked.is_infinite() => line.extend(led_on(&self.inner, &line, self.ask.r)),
            None => {}
        }
        let centres = self.inner.clone();
        self.lane(&Lane { line: Line::new(line), centres: &centres, asked, mouths, open: most, exit }, label)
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
}

#[cfg(test)]
mod tests;
