//! The eased ends of a pass (`clear`): where the edge of the free centres
//! would drive the tool's leading contact point into the standing
//! material, the centre trails that point instead, as a trailer follows
//! its hitch (the tractrix of a curve), and comes back to the edge where
//! the load allows. So the pass is the full step deep along its middle and
//! tapers where it meets a wall. Constant-engagement tracing (Stori &
//! Wright 2000; Ibaraki et al. 2010) on one side of an offset curve; our
//! own design.

use super::*;
use crate::geo2d::Loop;

/// The trail is laid out for this share of the limit; the trial on the
/// stock proves it.
const SHARE: f64 = 0.985;
/// The march's step (mm).
const STEP: f64 = 0.25;
/// The rim ahead of the leading contact point is read at this many more
/// angles, up to straight ahead.
const AHEAD: usize = 6;
/// The tightest turn off the edge and back onto it, in tool radii.
const OFF_PER_R: f64 = 0.3;
const BACK_PER_R: f64 = 0.6;
/// The trail aims to cross the edge this far (mm) beyond it, so it meets
/// it at a finite length.
const BEYOND: f64 = 0.1;
/// The strip cut off the free centres reaches this far (mm) past their edge.
const LIP: f64 = 0.05;
/// The steps a turn is begun earlier, tried in order.
const EARLIER: [usize; 12] = [1, 2, 3, 5, 8, 12, 17, 23, 30, 40, 55, 75];
/// Height (mm) of a band of [`Bands`].
const BAND: f64 = 0.5;

/// A region's edges in bands of height, for a quick point-in-region.
struct Bands {
    y0: f64,
    rows: Vec<Vec<(Point2, Point2)>>,
}

impl Bands {
    fn new(reg: &Region) -> Self {
        let Some((lo, hi)) = reg.bounds() else { return Bands { y0: 0.0, rows: Vec::new() } };
        let n = (((hi.y - lo.y) / BAND).ceil() as usize).clamp(1, 1 << 14) + 1;
        let mut rows = vec![Vec::new(); n];
        for l in reg.loops() {
            let p = l.points();
            for (k, &a) in p.iter().enumerate() {
                let b = p[(k + 1) % p.len()];
                let row = |y: f64| (((y - lo.y) / BAND).max(0.0) as usize).min(n - 1);
                for r in &mut rows[row(a.y.min(b.y))..=row(a.y.max(b.y))] {
                    r.push((a, b));
                }
            }
        }
        Bands { y0: lo.y, rows }
    }

    fn contains(&self, p: Point2) -> bool {
        let k = (p.y - self.y0) / BAND;
        if !(k >= 0.0) {
            return false;
        }
        let Some(row) = self.rows.get(k as usize) else { return false };
        row.iter().filter(|(a, b)| (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x)).count() % 2 == 1
    }
}

/// One step of the march: the centre, its heading, the edge's arc length
/// beside it, and whether it is on the edge.
#[derive(Clone, Copy)]
struct At {
    p: Point2,
    th: f64,
    s: f64,
    on: bool,
}

/// What a march reads: the material, the free centres, the edge walked,
/// the side of the material (1 right, -1 left) and the contact angle held.
struct March<'a> {
    mat: &'a Bands,
    free: &'a Bands,
    ring: &'a Ring,
    side: f64,
    phi: f64,
    r: f64,
    off: f64,
    back: f64,
}

fn turn(a: f64) -> f64 {
    let a = a.rem_euclid(std::f64::consts::TAU);
    if a > std::f64::consts::PI { a - std::f64::consts::TAU } else { a }
}

fn ahead(p: Point2, th: f64, by: f64) -> Point2 {
    Point2::new(p.x + by * th.cos(), p.y + by * th.sin())
}

impl March<'_> {
    /// Does the tool at `p` heading `th` meet material past the angle held?
    fn over(&self, p: Point2, th: f64) -> bool {
        let quarter = std::f64::consts::FRAC_PI_2;
        (0..=AHEAD).any(|k| {
            let a = self.phi + (quarter - self.phi) * k as f64 / AHEAD as f64;
            self.mat.contains(ahead(p, th - self.side * (quarter - a), self.r))
        })
    }

    fn heading(&self, s: f64) -> f64 {
        let (a, b) = (self.ring.at(s - 0.5 * STEP), self.ring.at(s + 0.5 * STEP));
        (b.y - a.y).atan2(b.x - a.x)
    }

    fn edge(&self, s: f64) -> At {
        At { p: self.ring.at(s), th: self.heading(s), s, on: true }
    }

    /// The next step off the edge from `a`, as near the edge as the load
    /// allows (`hard`: turning off it all it may); `None` where none does.
    fn next(&self, a: At, hard: bool) -> Option<At> {
        // Angles are read with the free side as the positive turn.
        let rel = |th: f64| self.side * turn(th - a.th);
        let th = |d: f64| a.th + self.side * d;
        let most = STEP / self.off;
        let d = if hard {
            most
        } else {
            let gap = self.gap(a.p, a.s);
            let aim = self.heading(a.s + STEP) - self.side * ((gap + BEYOND) / self.r).clamp(0.0, 0.6);
            let low = rel(aim).clamp(-STEP / self.back, most);
            let bad = |d: f64| self.over(ahead(a.p, th(d), STEP), th(d));
            if !bad(low) {
                low
            } else if bad(most) {
                return None;
            } else {
                let (mut lo, mut hi) = (low, most);
                for _ in 0..7 {
                    let mid = 0.5 * (lo + hi);
                    if bad(mid) { lo = mid } else { hi = mid }
                }
                hi
            }
        };
        let p = ahead(a.p, th(d), STEP);
        // The edge beside it.
        let mut s = a.s;
        for _ in 0..3 {
            let (q, t) = (self.ring.at(s), self.heading(s));
            s += ((p.x - q.x) * t.cos() + (p.y - q.y) * t.sin()).clamp(0.0, 2.0 * STEP);
        }
        if self.gap(p, s) <= 1e-3 {
            return Some(At { s, ..self.edge(s) });
        }
        self.free.contains(p).then_some(At { p, th: th(d), s, on: false })
    }

    /// How far `p` is off the edge at `s`, to the free side.
    fn gap(&self, p: Point2, s: f64) -> f64 {
        let (q, t) = (self.ring.at(s), self.heading(s));
        self.side * (t.cos() * (p.y - q.y) - t.sin() * (p.x - q.x))
    }

    /// March once round the edge: the steps, in order.
    fn round(&self) -> Vec<At> {
        let l = self.ring.len();
        let n = (l / STEP).ceil() as usize;
        let Some(first) = (0..n).map(|k| self.edge(k as f64 * STEP)).find(|a| !self.over(a.p, a.th)) else { return Vec::new() };
        let end = first.s + l;
        let mut way = vec![first];
        // The obstruction turned for: how far along, and the tries.
        let (mut stuck, mut tries) = (0usize, 0usize);
        // Over the load and left to the trial up to here.
        let mut skip = f64::NEG_INFINITY;
        for _ in 0..40 * n {
            let Some(&a) = way.last() else { break };
            if a.s >= end {
                break;
            }
            if a.on {
                let e = self.edge(a.s + STEP);
                let over = self.over(e.p, e.th);
                if !over || e.s <= skip {
                    way.push(e);
                    if over {
                        skip = e.s + STEP;
                    }
                    continue;
                }
            }
            if let Some(b) = self.next(a, false) {
                way.push(b);
                continue;
            }
            if way.len() > stuck + 4 {
                tries = 0;
            }
            stuck = stuck.max(way.len());
            let mut turned = false;
            while let Some(&m) = EARLIER.get(tries) {
                tries += 1;
                if m + 1 >= way.len() {
                    break;
                }
                let keep = way.len() - m;
                let mut lead = vec![way[keep - 1]];
                for _ in 0..m.div_ceil(2) {
                    let Some(b) = lead.last().and_then(|&a| self.next(a, true)) else { break };
                    lead.push(b);
                }
                if lead.len() > m.div_ceil(2) {
                    way.truncate(keep);
                    way.extend(lead.into_iter().skip(1));
                    turned = true;
                    break;
                }
            }
            if !turned {
                // No way off the edge here: the trial eases the spot.
                while way.len() > 1 && way.last().is_some_and(|a| !a.on) {
                    way.pop();
                }
                skip = way.last().map_or(end, |a| a.s) + (stuck.saturating_sub(way.len()) + 2) as f64 * STEP;
                (stuck, tries) = (way.len(), 0);
            }
        }
        way
    }
}

impl<O: LoadOracle, F: FloorRouter<O>> Shop<'_, O, F> {
    /// The strips between the edge of `free` and the trails off it, their
    /// turns no tighter than `rho`; empty where the edge holds the load.
    pub(in crate::machining2d::adaptive::zones) fn trails(&self, free: &Region, rho: f64) -> Result<Region, ZoneError> {
        let (r, side) = (self.ask.r, if self.ask.climb { 1.0 } else { -1.0 });
        let phi = (1.0 - 2.0 * SHARE * self.ask.limit).clamp(-1.0, 1.0).acos();
        let (mat, inside) = (Bands::new(&self.standing), Bands::new(free));
        let mut strips = Vec::new();
        for l in free.loops() {
            let mut pts = l.points().to_vec();
            if !self.ask.climb {
                pts.reverse();
            }
            let Some(ring) = Ring::new(&pts) else { continue };
            let march = March { mat: &mat, free: &inside, ring: &ring, side, phi, r, off: rho.max(OFF_PER_R * r), back: rho.max(BACK_PER_R * r) };
            let way = march.round();
            let mut k = 1;
            while k < way.len() {
                if way[k].on {
                    k += 1;
                    continue;
                }
                let from = k - 1;
                while k < way.len() && !way[k].on {
                    k += 1;
                }
                let to = k.min(way.len() - 1);
                let trail: Vec<Point2> = way[from..=to].iter().map(|a| a.p).collect();
                let mut strip = super::super::path::thinned(&trail, 2e-3);
                let edge = ring.sub(way[from].s, way[to].s);
                for (i, q) in edge.iter().enumerate().rev() {
                    let (a, b) = (edge[i.saturating_sub(1)], edge[(i + 1).min(edge.len() - 1)]);
                    let n = dist(a, b).max(1e-12);
                    strip.push(Point2::new(q.x + side * LIP * (b.y - a.y) / n, q.y - side * LIP * (b.x - a.x) / n));
                }
                if Region::area(&Region::from_slices(vec![Loop::new(strip.clone())?])?) > 1e-4 {
                    strips.push(strip);
                }
            }
        }
        let mut out = Region::empty();
        for s in strips {
            out = out.union(&Region::from_slices(vec![Loop::new(s)?])?)?;
        }
        Ok(out)
    }
}
