//! The medial line of a channel of cutter centres (`troch.rs`'s lanes):
//! the centres offset inward by most of their half-width leave a thin
//! strip about it (the grassfire picture, Blum 1967; Held 1991, "On the
//! Computational Geometry of Pocket Machining"). Our own design.

use crate::geo2d::{Point2, Region};

use super::ZoneError;
use super::path::{dist, length, nearest_on};

/// The inward offset, as a share of the half-width, that leaves the
/// thin strip about the medial line.
const SHRINK: f64 = 0.92;
/// The lane keeps the points at least this share of the half-width off
/// the walls (its ends curl toward the corners).
const KEEP: f64 = 0.985;
/// The medial line is sampled about this often (mm).
pub(super) const SAMPLE: f64 = 0.25;
/// The loops keep this far (mm) inside the centres' walls (a strip
/// thinner than twice this has no line).
pub(super) const WALL: f64 = 0.01;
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
pub(super) fn clearance(reg: &Region, p: Point2) -> f64 {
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
pub(super) fn medial(reg: &Region) -> Result<Option<(Vec<Point2>, f64)>, ZoneError> {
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
pub(super) struct Line {
    pts: Vec<Point2>,
    acc: Vec<f64>,
}

impl Line {
    pub(super) fn new(pts: Vec<Point2>) -> Line {
        let mut acc = Vec::with_capacity(pts.len());
        let mut s = 0.0;
        acc.push(0.0);
        for w in pts.windows(2) {
            s += dist(w[0], w[1]);
            acc.push(s);
        }
        Line { pts, acc }
    }

    pub(super) fn len(&self) -> f64 {
        self.acc.last().copied().unwrap_or(0.0)
    }

    pub(super) fn at(&self, s: f64) -> Point2 {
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
    pub(super) fn dir(&self, s: f64, h: f64) -> Option<Point2> {
        let (a, b) = (self.at(s - h), self.at(s + h));
        let l = dist(a, b);
        (l > 1e-9).then(|| Point2::new((b.x - a.x) / l, (b.y - a.y) / l))
    }
}
