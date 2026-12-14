//! A channel's lane as a place to run loops in (`troch`): its line, led on
//! past the channel's end along the widest clearance (a step along the
//! medial axis: Elber, Cohen & Drake 2005, "MATHSM: medial axis transform
//! toward high speed machining of pockets", Comput.-Aided Des. 37(2)), and
//! the band a loop has at each place on it: the room between the walls
//! there. Our own design.

use crate::geo2d::{Point2, Region};

use super::super::medial::{Line, SAMPLE, WALL, clearance};
use super::super::path::{dist, length};
use super::super::ZoneError;

/// The line is led on until the room each side is this many tool radii ...
const WIDE_PER_R: f64 = 2.0;
/// ... or it is this many tool radii longer.
const LONGEST_PER_R: f64 = 8.0;
/// Halvings the widest place across the line is found in.
const ACROSS: usize = 20;
/// Its direction is read over this many steps.
const BACK: usize = 4;
/// Room lost by a step (mm) is the walls closing in: the line ends.
const LOST: f64 = 0.02;

/// The end of `line` led on inside `centres` along the widest clearance,
/// for a tool of radius `r`: the points past its last one.
pub(super) fn led_on(centres: &Region, line: &[Point2], r: f64) -> Vec<Point2> {
    let (Some(&end), Some(&before)) = (line.last(), line.get(line.len().wrapping_sub(2))) else { return Vec::new() };
    let mut pts = vec![before, end];
    let mut room = clearance(centres, end);
    let most = (LONGEST_PER_R * r / SAMPLE).ceil().clamp(1.0, 4096.0) as usize;
    for _ in 0..most {
        let (a, p) = (pts[pts.len().saturating_sub(BACK + 1)], pts[pts.len() - 1]);
        let l = dist(a, p);
        if l <= 1e-9 || room >= WIDE_PER_R * r {
            break;
        }
        let t = Point2::new((p.x - a.x) / l, (p.y - a.y) / l);
        let at = |x: f64| Point2::new(p.x + SAMPLE * t.x - x * t.y, p.y + SAMPLE * t.y + x * t.x);
        let (mut lo, mut hi) = (-SAMPLE, SAMPLE);
        for _ in 0..ACROSS {
            let (m, n) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if clearance(centres, at(m)) < clearance(centres, at(n)) { lo = m } else { hi = n }
        }
        let q = at(0.5 * (lo + hi));
        let c = clearance(centres, q);
        if c < room - LOST || c <= WALL {
            break;
        }
        room = c;
        pts.push(q);
    }
    pts.split_off(2)
}

/// A lane: its line from its start in cleared floor, and the band of its
/// loops along it.
pub(super) struct Lane<'a> {
    pub line: Line,
    /// The cutter centres its loops keep in.
    pub centres: &'a Region,
    /// The widest loop asked (half a band).
    pub asked: f64,
    /// Before and after these places along the line it runs on cleared
    /// floor, which has no walls: the band is at most `open` there.
    pub mouths: (f64, f64),
    pub open: f64,
    /// Where the channel ends along the line, if its walls fall back there.
    pub exit: Option<f64>,
}

impl Lane<'_> {
    /// The band's half-width `u` along the lane.
    pub fn band(&self, u: f64) -> f64 {
        (clearance(self.centres, self.line.at(u)) - WALL).min(if u < self.mouths.0 || u > self.mouths.1 { self.open } else { self.asked })
    }

    /// How fast the band grows there (mm a mm of the lane).
    pub fn spread(&self, u: f64) -> f64 {
        let (a, b) = ((u - SAMPLE).max(0.0), (u + SAMPLE).min(self.line.len()));
        if b - a > 1e-9 { (self.band(b) - self.band(a)) / (b - a) } else { 0.0 }
    }

    /// The room square to the line `u` along it, on the narrower side, up
    /// to `most` (mm): as far as the loops keep off the walls.
    pub fn across(&self, u: f64, most: f64) -> Result<f64, ZoneError> {
        let (c, Some(t)) = (self.line.at(u), self.line.dir(u, SAMPLE)) else { return Ok(0.0) };
        let mut room = most + WALL;
        for side in [1.0, -1.0] {
            let end = Point2::new(c.x - side * (most + WALL) * t.y, c.y + side * (most + WALL) * t.x);
            let cut = self.centres.clip_polyline(&[c, end], true)?;
            let free = cut.iter().find(|s| s.first().is_some_and(|&p| dist(p, c) <= 1e-6));
            room = room.min(free.map_or(0.0, |s| length(s)));
        }
        Ok((room - WALL).max(0.0))
    }
}
