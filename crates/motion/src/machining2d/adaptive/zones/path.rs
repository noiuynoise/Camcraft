//! Polyline work for the zone plan (`zones`): lengths, a closed ring
//! read by arc length (stretches, leads and tails cut from it), the
//! nearest point of a region's boundary, and the morph turn that joins
//! two closed rings as one spiral. Elementary plane geometry; ours.

use crate::geo2d::{GeoError, Loop, Point2, Region};

pub(super) fn dist(a: Point2, b: Point2) -> f64 {
    (b.x - a.x).hypot(b.y - a.y)
}

fn lerp(a: Point2, b: Point2, t: f64) -> Point2 {
    Point2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t)
}

pub(super) fn length(pts: &[Point2]) -> f64 {
    pts.windows(2).map(|w| dist(w[0], w[1])).sum()
}

/// `pts` with no segment longer than `max` (the input's points kept).
pub(super) fn densify(pts: &[Point2], max: f64) -> Vec<Point2> {
    let mut out: Vec<Point2> = Vec::with_capacity(pts.len());
    for w in pts.windows(2) {
        let n = ((dist(w[0], w[1]) / max).ceil() as usize).clamp(1, 1 << 14);
        out.extend((0..n).map(|k| lerp(w[0], w[1], k as f64 / n as f64)));
    }
    out.extend(pts.last().copied());
    out.dedup_by(|a, b| dist(*a, *b) <= 1e-9);
    out
}

/// The foot of `p` on the segment `ab`, and its parameter in `[0, 1]`.
fn foot(p: Point2, a: Point2, b: Point2) -> (Point2, f64) {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((p.x - a.x) * dx + (p.y - a.y) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (lerp(a, b, t), t)
}

/// The open polyline `pts` thinned by Douglas-Peucker within `tol`.
pub(super) fn thinned(pts: &[Point2], tol: f64) -> Vec<Point2> {
    let (Some(&first), n) = (pts.first(), pts.len()) else { return Vec::new() };
    if n < 3 {
        return pts.to_vec();
    }
    let mut keep = vec![first];
    peucker(pts, 0, n - 1, tol, &mut keep);
    keep
}

/// The points of `pts[a..=b]` Douglas-Peucker keeps within `tol`
/// (Douglas & Peucker 1973), pushed to `keep` (`a` excluded).
fn peucker(pts: &[Point2], a: usize, b: usize, tol: f64, keep: &mut Vec<Point2>) {
    let mut stack = vec![(a, b)];
    let mut marks = vec![false; pts.len()];
    while let Some((i, j)) = stack.pop() {
        let far = (i + 1..j).map(|k| (dist(pts[k], foot(pts[k], pts[i], pts[j]).0), k)).max_by(|x, y| x.0.total_cmp(&y.0));
        match far {
            Some((d, k)) if d > tol => {
                marks[k] = true;
                stack.push((i, k));
                stack.push((k, j));
            }
            _ => {}
        }
    }
    marks[b] = true;
    keep.extend((a + 1..=b).filter(|&k| marks[k]).map(|k| pts[k]));
}

/// `reg` with each boundary loop thinned to within `tol` of itself: the
/// swept arcs of each pass leave many vertices on the standing material,
/// which every later offset pays for.
pub(super) fn simplify(reg: &Region, tol: f64) -> Result<Region, GeoError> {
    let mut loops = Vec::with_capacity(reg.loops().len());
    for l in reg.loops() {
        let pts = l.points();
        if pts.len() < 8 {
            loops.push(l.clone());
            continue;
        }
        // Split at the point farthest from the first: both halves end on
        // points that stay.
        let far = (1..pts.len()).max_by(|&x, &y| dist(pts[0], pts[x]).total_cmp(&dist(pts[0], pts[y]))).unwrap_or(1);
        let mut ring = pts.to_vec();
        ring.push(pts[0]);
        let mut keep = vec![pts[0]];
        peucker(&ring, 0, far, tol, &mut keep);
        peucker(&ring, far, ring.len() - 1, tol, &mut keep);
        keep.pop();
        if keep.len() >= 3 {
            loops.push(Loop::new(keep)?);
        }
    }
    // A thinned loop may graze another; the even-odd reading keeps holes.
    Region::from_slices(loops)
}

/// The point of `reg`'s boundary nearest `p`, if it has one.
pub(super) fn nearest_on(reg: &Region, p: Point2) -> Option<Point2> {
    let mut best: Option<(f64, Point2)> = None;
    for l in reg.loops() {
        let pts = l.points();
        for (k, &a) in pts.iter().enumerate() {
            let (q, _) = foot(p, a, pts[(k + 1) % pts.len()]);
            let d = dist(p, q);
            if d.is_finite() && best.is_none_or(|(e, _)| d < e) {
                best = Some((d, q));
            }
        }
    }
    best.map(|(_, q)| q)
}

/// A closed ring read by arc length (its last vertex joins its first).
pub(super) struct Ring {
    pts: Vec<Point2>,
    /// Arc length at each vertex; `acc[n]` is the whole length.
    acc: Vec<f64>,
}

impl Ring {
    pub(super) fn new(pts: &[Point2]) -> Option<Ring> {
        let mut pts = pts.to_vec();
        pts.dedup_by(|a, b| dist(*a, *b) <= 1e-12);
        if pts.len() > 1 && pts.first().zip(pts.last()).is_some_and(|(a, b)| dist(*a, *b) <= 1e-12) {
            pts.pop();
        }
        if pts.len() < 3 {
            return None;
        }
        let mut acc = vec![0.0];
        for k in 0..pts.len() {
            let s = acc[k] + dist(pts[k], pts[(k + 1) % pts.len()]);
            acc.push(s);
        }
        let ring = Ring { pts, acc };
        (ring.len() > 1e-9 && ring.len().is_finite()).then_some(ring)
    }

    pub(super) fn len(&self) -> f64 {
        self.acc[self.pts.len()]
    }

    /// The arc length of the point of the ring nearest `p`.
    pub(super) fn param(&self, p: Point2) -> f64 {
        let n = self.pts.len();
        let mut best = (f64::INFINITY, 0.0);
        for k in 0..n {
            let (a, b) = (self.pts[k], self.pts[(k + 1) % n]);
            let (q, t) = foot(p, a, b);
            let d = dist(p, q);
            if d < best.0 {
                best = (d, self.acc[k] + t * (self.acc[k + 1] - self.acc[k]));
            }
        }
        best.1
    }

    /// The point at arc length `s` (taken round the ring).
    pub(super) fn at(&self, s: f64) -> Point2 {
        let n = self.pts.len();
        let s = s.rem_euclid(self.len());
        let k = self.acc.partition_point(|&a| a <= s).saturating_sub(1).min(n - 1);
        let seg = self.acc[k + 1] - self.acc[k];
        lerp(self.pts[k], self.pts[(k + 1) % n], if seg > 0.0 { (s - self.acc[k]) / seg } else { 0.0 })
    }

    /// The ring from arc length `s0` forward to `s1` (`s1 >= s0`, at most
    /// one turn round).
    pub(super) fn sub(&self, s0: f64, s1: f64) -> Vec<Point2> {
        let n = self.pts.len();
        let l = self.len();
        let mut out = vec![self.at(s0)];
        let base = s0.rem_euclid(l);
        let span = (s1 - s0).clamp(0.0, l);
        // Every vertex strictly inside the span, in walking order.
        for turn in 0..2 {
            for k in 0..n {
                let v = self.acc[k] + turn as f64 * l;
                if v > base + 1e-12 && v < base + span - 1e-12 {
                    out.push(self.pts[k]);
                }
            }
        }
        out.push(self.at(s0 + span));
        out.dedup_by(|a, b| dist(*a, *b) <= 1e-12);
        out
    }
}

/// `pts` resampled to `n` equal steps of arc length.
fn resample(pts: &[Point2], n: usize) -> Vec<Point2> {
    let total = length(pts);
    let mut out = Vec::with_capacity(n + 1);
    let (mut k, mut acc) = (0usize, 0.0);
    for i in 0..=n {
        let want = total * i as f64 / n as f64;
        while k + 2 < pts.len() && acc + dist(pts[k], pts[k + 1]) < want {
            acc += dist(pts[k], pts[k + 1]);
            k += 1;
        }
        let seg = dist(pts[k], pts[(k + 1).min(pts.len() - 1)]);
        let t = if seg > 0.0 { ((want - acc) / seg).clamp(0.0, 1.0) } else { 0.0 };
        out.push(lerp(pts[k], pts[(k + 1).min(pts.len() - 1)], t));
    }
    out
}

/// The samples of one morph turn.
const MORPH_SAMPLES: usize = 240;

/// One turn spiralling from the closed ring `prev` (the tool on it at
/// `here`) onto the closed ring `ring` (walked from its point nearest
/// `here`), then the whole of `ring`: two rings as one spiral, never a
/// straight step out into the material.
pub(super) fn morph(prev: &Ring, ring: &Ring, here: Point2) -> Vec<Point2> {
    let n = MORPH_SAMPLES;
    let (s_new, s_old) = (ring.param(here), prev.param(here));
    let new = resample(&ring.sub(s_new, s_new + ring.len()), n);
    let old = resample(&prev.sub(s_old, s_old + prev.len()), n);
    let mut out: Vec<Point2> = (0..=n).map(|i| lerp(old[i], new[i], i as f64 / n as f64)).collect();
    out.extend_from_slice(&new[1..]);
    out.dedup_by(|a, b| dist(*a, *b) <= 1e-9);
    out
}
