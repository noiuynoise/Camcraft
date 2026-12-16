//! The stock the arc front holds, split into its connected regions, each
//! measured: area, length and thickness (twice its greatest depth, the
//! widest circle inside it). Phase 3's thickness verdict (F) reads it: a
//! region no thicker than [`FILM_TOL`] is wall film, reported, and not
//! counted as stock left unreached. Reads the front and changes nothing.
//! Ours.

use crate::geo2d::Point2;

use super::arcfront::{ArcFront, Geom};

/// A leftover region no thicker than this (mm) is film.
pub(super) const FILM_TOL: f64 = 0.05;

/// Arcs are sampled with chords whose sagitta is at most this (mm).
const SAG: f64 = 2e-5;
/// Arcs get at least this many chords (a sliver can be one chord and one arc).
const MIN_ARC_CHORDS: f64 = 8.0;
/// Starts this much further than the nearest (mm) tie with it.
const TIE: f64 = 1e-7;
/// Two piece ends this near (mm) are one point.
const JOIN: f64 = 1e-5;
/// Boundary samples for the thickness, at most this far apart (mm).
const PROBE_GAP: f64 = 0.02;
/// The probes in from the boundary: the first step (mm; later ones 5 % of
/// the way in), and how far in they go.
const PROBE_STEP: f64 = 0.001;
const PROBE_MAX: f64 = 1.0;

/// One region of the leftover.
#[derive(Clone, Debug)]
pub(super) struct Patch {
    pub area: f64,
    /// Half its boundary's length: about the length of a strip (mm).
    pub length: f64,
    /// Twice the greatest depth found (mm); [`PROBE_MAX`] or more reads "at least".
    pub thick: f64,
    /// Where the greatest depth was found.
    pub at: Point2,
}

fn sample(g: &Geom, left: bool) -> Vec<Point2> {
    let mut v = match *g {
        Geom::Seg { a, b } => vec![a, b],
        Geom::Arc { c, r, t0, t1 } => {
            let dt = if r > SAG { 2.0 * (1.0 - SAG / r).clamp(-1.0, 1.0).acos() } else { t1 - t0 };
            let n = ((t1 - t0) / dt.max(1e-6)).ceil().clamp(MIN_ARC_CHORDS, 100_000.0) as usize;
            (0..=n).map(|i| {
                let t = t0 + (t1 - t0) * i as f64 / n as f64;
                Point2::new(c.x + r * t.cos(), c.y + r * t.sin())
            }).collect()
        }
    };
    if !left {
        v.reverse();
    }
    v
}

fn signed_area(r: &[Point2]) -> f64 {
    let n = r.len();
    0.5 * (0..n).map(|i| {
        let (a, b) = (r[i], r[(i + 1) % n]);
        a.x * b.y - b.x * a.y
    }).sum::<f64>()
}

fn inside(r: &[Point2], p: Point2) -> bool {
    let n = r.len();
    let mut c = false;
    for i in 0..n {
        let (a, b) = (r[i], r[(i + 1) % n]);
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            c = !c;
        }
    }
    c
}

/// The front's pieces chained into closed rings, stock on the left, and how
/// many chains did not close (their stock is left out).
fn rings(f: &ArcFront) -> (Vec<Vec<Point2>>, usize) {
    let polys: Vec<Vec<Point2>> = f.pieces().map(|p| sample(&p.geom, p.stock_left)).filter(|v| v.len() >= 2).collect();
    let key = |p: Point2| ((p.x / JOIN).round() as i64, (p.y / JOIN).round() as i64);
    let mut starts: std::collections::HashMap<(i64, i64), Vec<usize>> = std::collections::HashMap::new();
    for (i, v) in polys.iter().enumerate() {
        starts.entry(key(v[0])).or_default().push(i);
    }
    let mut used = vec![false; polys.len()];
    let (mut out, mut open) = (Vec::new(), 0);
    for i in 0..polys.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let mut ring = polys[i].clone();
        let first = ring[0];
        while let Some(&end) = ring.last() {
            // Back at its start: closed (a region pinched at a point is two).
            if ring.len() > 2 && (end.x - first.x).hypot(end.y - first.y) < 3.0 * JOIN {
                break;
            }
            let (kx, ky) = key(end);
            // Where pieces meet at a point (regions touching there), the one
            // turning furthest left keeps to the region on the left.
            let din = ring.iter().rev().skip(1).find(|q| (q.x - end.x).hypot(q.y - end.y) > 1e-12).map_or(Point2::new(1.0, 0.0), |q| Point2::new(end.x - q.x, end.y - q.y));
            let turn = |j: usize| {
                let v = &polys[j];
                let q = v.iter().skip(1).find(|q| (q.x - v[0].x).hypot(q.y - v[0].y) > 1e-12).copied().unwrap_or(v[0]);
                let d = Point2::new(q.x - v[0].x, q.y - v[0].y);
                (din.x * d.y - din.y * d.x).atan2(din.x * d.x + din.y * d.y)
            };
            let gap = |j: usize| (polys[j][0].x - end.x).hypot(polys[j][0].y - end.y);
            let near: Vec<usize> = (-3..=3)
                .flat_map(|dx| (-3..=3).map(move |dy| (kx + dx, ky + dy)))
                .filter_map(|k| starts.get(&k))
                .flatten()
                .copied()
                .filter(|&j| !used[j] && gap(j) < 3.0 * JOIN)
                .collect();
            // The nearest start first (a piece shorter than the join is not
            // jumped over), then the furthest left turn among those as near.
            let least = near.iter().map(|&j| gap(j)).fold(f64::INFINITY, f64::min);
            let next = near.into_iter().filter(|&j| gap(j) <= least + TIE).max_by(|&a, &b| turn(a).total_cmp(&turn(b)));
            let Some(j) = next else { break };
            used[j] = true;
            ring.extend_from_slice(&polys[j][1..]);
        }
        let closed = ring.len() > 3 && ring.first().zip(ring.last()).is_some_and(|(a, b)| (a.x - b.x).hypot(a.y - b.y) < 3.0 * JOIN);
        if closed {
            ring.pop();
            out.push(ring);
        } else {
            open += 1;
        }
    }
    (out, open)
}

/// The leftover's regions, and the chains that did not close.
pub(super) fn patches(f: &ArcFront) -> (Vec<Patch>, usize) {
    let (rings, open) = rings(f);
    let (outer, holes): (Vec<_>, Vec<_>) = rings.into_iter().partition(|r| signed_area(r) > 0.0);
    // Each hole to the smallest outer ring that holds it.
    let mut members: Vec<Vec<usize>> = vec![Vec::new(); outer.len()];
    for (h, ring) in holes.iter().enumerate() {
        let Some(&p) = ring.first() else { continue };
        if let Some(o) = (0..outer.len()).filter(|&o| inside(&outer[o], p)).min_by(|&a, &b| signed_area(&outer[a]).total_cmp(&signed_area(&outer[b]))) {
            members[o].push(h);
        }
    }
    let mut out = Vec::with_capacity(outer.len());
    for (o, ring) in outer.iter().enumerate() {
        let all: Vec<&Vec<Point2>> = std::iter::once(ring).chain(members[o].iter().map(|&h| &holes[h])).collect();
        let area: f64 = all.iter().map(|r| signed_area(r)).sum();
        let perim: f64 = all.iter().map(|r| (0..r.len()).map(|i| { let (a, b) = (r[i], r[(i + 1) % r.len()]); (b.x - a.x).hypot(b.y - a.y) }).sum::<f64>()).sum();
        // The greatest depth: probes in from the boundary, along its inward
        // (left) normal, at most PROBE_GAP apart along it.
        let (mut best, mut at) = (0.0f64, ring.first().copied().unwrap_or(Point2::new(0.0, 0.0)));
        for r in &all {
            let n = r.len();
            for i in 0..n {
                let (a, b) = (r[i], r[(i + 1) % n]);
                let len = (b.x - a.x).hypot(b.y - a.y);
                if len <= 1e-12 {
                    continue;
                }
                let (ux, uy) = ((b.x - a.x) / len, (b.y - a.y) / len);
                let nrm = Point2::new(-uy, ux);
                let k = (len / PROBE_GAP).ceil().max(1.0) as usize;
                for j in 0..k {
                    let s = len * (j as f64 + 0.5) / k as f64;
                    let p = Point2::new(a.x + s * ux, a.y + s * uy);
                    let mut t = PROBE_STEP;
                    while t <= PROBE_MAX {
                        let q = Point2::new(p.x + t * nrm.x, p.y + t * nrm.y);
                        let d = f.depth(q);
                        if d <= 0.0 {
                            break;
                        }
                        if d > best {
                            (best, at) = (d, q);
                        }
                        // Past the middle (the depth falls behind the way in).
                        if d < 0.5 * t - PROBE_STEP {
                            break;
                        }
                        t += PROBE_STEP.max(0.05 * t);
                    }
                }
            }
        }
        out.push(Patch { area, length: 0.5 * perim, thick: 2.0 * best, at });
    }
    (out, open)
}

/// The verdict: the film's area and length, the rest's area, and the
/// thickest region (its thickness and where).
#[derive(Clone, Debug, Default)]
pub(super) struct Verdict {
    pub film_area: f64,
    pub film_length: f64,
    pub film_regions: usize,
    pub thick_area: f64,
    pub thick_regions: usize,
    pub thickest: f64,
    pub thickest_at: Option<Point2>,
    pub open_chains: usize,
    /// The front's area the regions do not hold, counted as thick.
    pub unmeasured: f64,
}

pub(super) fn verdict(f: &ArcFront) -> Verdict {
    let (ps, open) = patches(f);
    let mut v = Verdict { open_chains: open, ..Verdict::default() };
    // Stock the rings did not account for (chains that did not close)
    // counts as thick: never named film unmeasured.
    v.unmeasured = (f.area() - ps.iter().map(|p| p.area).sum::<f64>()).max(0.0);
    v.thick_area += v.unmeasured;
    for p in ps.iter().filter(|p| p.area > 0.0) {
        if p.thick <= FILM_TOL {
            v.film_area += p.area;
            v.film_length += p.length;
            v.film_regions += 1;
        } else {
            v.thick_area += p.area;
            v.thick_regions += 1;
        }
        if p.thick > v.thickest {
            v.thickest = p.thick;
            v.thickest_at = Some(p.at);
        }
    }
    v
}
