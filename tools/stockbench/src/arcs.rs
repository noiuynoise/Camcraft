//! `arcs`: no grid. Stock = initial region minus the union of the capsules (radius r) of the cut chords.
//!
//! `load` is analytic. Because the rim circle and every capsule have the same radius r, the part of the
//! rim covered by ONE capsule is ONE arc (the capsule is a continuous family of discs of radius r, each
//! covering an arc centred on the direction to its centre with half-angle acos(d / 2r); the centres within
//! 2r of the cutter form one sub-segment, so the union of their arcs is connected). Its two ends are either
//! the rim's crossing with the chord's offset line (when the foot of that crossing is on the chord) or the
//! end of the arc of an end disc. Arcs are clipped to the leading half-rim and mapped to s = sin(theta) =
//! l / r, where the measure is plain length; they are subtracted one by one from [-1, 1]; what remains is
//! split at the rim's crossings with the region's edges and each piece kept if its midpoint is in the region.
//!
//! arg (bit flags): 1 = merge near-collinear consecutive chords (1 micron), 2 = drop buried chords (every
//! 256 cuts and at keep), 4 = stop a read once the half-rim is fully covered. arg 0 is the exact oracle.
use crate::geo::{Point2, Region};
use crate::Stock;
use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

const MERGE_TOL: f64 = 1e-3; // mm
const PRUNE_EVERY: usize = 256; // cuts
const COVER_EPS: f64 = 1e-9; // a boundary piece shorter than this (relative) counts as covered when pruning

#[derive(Clone, Copy)]
struct Chord {
    a: Point2,
    b: Point2,
    e: Point2, // unit a -> b ((1, 0) for a point)
    len: f64,
    ang: f64, // atan2 of e
    alive: bool,
}

enum Op {
    Push,
    Extend(Point2), // the last chord's former b
    Drop(u32),
}

pub struct Arcs {
    region: Region,
    r: f64,
    cell: f64,
    merge: bool,
    prune: bool,
    early: bool,
    chords: Vec<Chord>,
    buckets: HashMap<(i32, i32), Vec<u32>>,
    log: Vec<Op>,
    /// Vertices swallowed by merges into the last chord (so the 1 micron bound holds against the ORIGINAL path).
    mids: Vec<Point2>,
    /// Chords below this index are never extended (their `mids` are gone).
    sealed: usize,
    since_prune: usize,
    prune_from: usize,
    alive: usize,
    pub dropped: usize,
    stamp: RefCell<Vec<u32>>,
    tick: Cell<u32>,
    /// Chords examined by `load` (for the cost report).
    pub seen: Cell<u64>,
}

fn sub(a: Point2, b: Point2) -> Point2 {
    Point2::new(a.x - b.x, a.y - b.y)
}
fn dot(a: Point2, b: Point2) -> f64 {
    a.x * b.x + a.y * b.y
}
fn dist2_seg(p: Point2, k: &Chord) -> f64 {
    let d = sub(p, k.a);
    let t = dot(d, k.e).clamp(0.0, k.len);
    let (x, y) = (d.x - t * k.e.x, d.y - t * k.e.y);
    x * x + y * y
}

/// Remove [lo, hi] from a sorted list of disjoint intervals.
fn subtract(rem: &mut Vec<(f64, f64)>, lo: f64, hi: f64) {
    let mut i = 0;
    while i < rem.len() {
        let (a, b) = rem[i];
        if hi <= a {
            break;
        }
        if lo >= b {
            i += 1;
        } else if lo <= a && hi >= b {
            rem.remove(i);
        } else if lo > a && hi < b {
            rem[i].1 = lo;
            rem.insert(i + 1, (hi, b));
            break;
        } else if lo <= a {
            rem[i].0 = hi;
            break;
        } else {
            rem[i].1 = lo;
            i += 1;
        }
    }
}

/// The arc of the circle (c, r) within r of chord k, as (lo, hi) world angles (hi - lo may reach 2 pi).
fn covered_arc(c: Point2, r: f64, k: &Chord) -> Option<(f64, f64)> {
    let d = sub(c, k.a);
    let cx = dot(d, k.e);
    let cy_signed = -k.e.y * d.x + k.e.x * d.y;
    let cy = cy_signed.abs(); // work with the centre on the chord's left; mirror back at the end
    let tc = cx.clamp(0.0, k.len);
    if (cx - tc) * (cx - tc) + cy * cy >= 4.0 * r * r {
        return None;
    }
    // The rim meets the offset line y = r at x = cx +- w, at angle sigma (right) and -pi - sigma (left).
    let w = (2.0 * r * cy - cy * cy).max(0.0).sqrt();
    let sigma = ((r - cy) / r).clamp(-1.0, 1.0).asin();
    // The arc of the disc at chord abscissa t: centred on psi, half-angle h.
    let end = |t: f64| {
        let dx = t - cx;
        ((-cy).atan2(dx), (dx.hypot(cy) / (2.0 * r)).min(1.0).acos())
    };
    let hi = if cx + w > k.len {
        let (p, h) = end(k.len);
        p + h
    } else if cx + w < 0.0 {
        let (p, h) = end(0.0);
        p + h
    } else {
        sigma
    };
    let lo = if cx - w < 0.0 {
        let (p, h) = end(0.0);
        p - h
    } else if cx - w > k.len {
        let (p, h) = end(k.len);
        p - h
    } else {
        -PI - sigma
    };
    if hi <= lo {
        return None;
    }
    Some(if cy_signed < 0.0 { (k.ang - hi, k.ang - lo) } else { (k.ang + lo, k.ang + hi) })
}

/// The part [t0, t1] of the segment p -> q (parameter 0..1) within r of chord k (one interval: a capsule is convex).
fn covered_seg(p: Point2, q: Point2, r: f64, k: &Chord) -> Option<(f64, f64)> {
    let dir = sub(q, p);
    let aa = dot(dir, dir);
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for o in [k.a, k.b] {
        let po = sub(p, o);
        let (b, c) = (dot(po, dir), dot(po, po) - r * r);
        let disc = b * b - aa * c;
        if disc >= 0.0 {
            let s = disc.sqrt();
            lo = lo.min((-b - s) / aa);
            hi = hi.max((-b + s) / aa);
        }
    }
    if k.len > 0.0 {
        // The rectangle 0 <= x <= len, |y| <= r in the chord's frame.
        let pa = sub(p, k.a);
        let (x0, y0) = (dot(pa, k.e), -k.e.y * pa.x + k.e.x * pa.y);
        let (dx, dy) = (dot(dir, k.e), -k.e.y * dir.x + k.e.x * dir.y);
        let (mut t0, mut t1) = (f64::NEG_INFINITY, f64::INFINITY);
        for (v0, dv, vlo, vhi) in [(x0, dx, 0.0, k.len), (y0, dy, -r, r)] {
            if dv.abs() < 1e-300 {
                if v0 < vlo || v0 > vhi {
                    t0 = f64::INFINITY;
                }
            } else {
                let (u0, u1) = ((vlo - v0) / dv, (vhi - v0) / dv);
                t0 = t0.max(u0.min(u1));
                t1 = t1.min(u0.max(u1));
            }
        }
        if t0 <= t1 {
            lo = lo.min(t0);
            hi = hi.max(t1);
        }
    }
    let (lo, hi) = (lo.max(0.0), hi.min(1.0));
    (lo < hi).then_some((lo, hi))
}

impl Arcs {
    pub fn new(stock: &Region, r: f64, arg: f64) -> Arcs {
        let flags = arg.max(0.0) as u32;
        Arcs {
            region: stock.clone(),
            r,
            cell: r,
            merge: flags & 1 != 0,
            prune: flags & 2 != 0,
            early: flags & 4 != 0,
            chords: Vec::new(),
            buckets: HashMap::new(),
            log: Vec::new(),
            mids: Vec::new(),
            sealed: 0,
            since_prune: 0,
            prune_from: 0,
            alive: 0,
            dropped: 0,
            stamp: RefCell::new(Vec::new()),
            tick: Cell::new(0),
            seen: Cell::new(0),
        }
    }

    fn cell_of(&self, v: f64) -> i32 {
        (v / self.cell).floor() as i32
    }

    /// The cells a chord is filed under: those of its bounding box whose centre is near the segment.
    fn cells(&self, k: &Chord) -> Vec<(i32, i32)> {
        let (x0, x1) = (self.cell_of(k.a.x.min(k.b.x)), self.cell_of(k.a.x.max(k.b.x)));
        let (y0, y1) = (self.cell_of(k.a.y.min(k.b.y)), self.cell_of(k.a.y.max(k.b.y)));
        let mut out = Vec::new();
        let reach = 0.7072 * self.cell;
        for j in y0..=y1 {
            for i in x0..=x1 {
                let mid = Point2::new((i as f64 + 0.5) * self.cell, (j as f64 + 0.5) * self.cell);
                if dist2_seg(mid, k) <= reach * reach {
                    out.push((i, j));
                }
            }
        }
        out
    }
    fn file(&mut self, id: u32) {
        for c in self.cells(&self.chords[id as usize]) {
            self.buckets.entry(c).or_default().push(id);
        }
    }
    fn unfile(&mut self, id: u32) {
        for c in self.cells(&self.chords[id as usize]) {
            if let Some(v) = self.buckets.get_mut(&c) {
                if let Some(i) = v.iter().rposition(|&x| x == id) {
                    v.remove(i);
                }
                if v.is_empty() {
                    self.buckets.remove(&c);
                }
            }
        }
    }

    /// Every live chord filed within `reach` of the box lo..hi, once each.
    fn near(&self, lo: Point2, hi: Point2, reach: f64, mut f: impl FnMut(u32, &Chord) -> bool) {
        let tick = self.tick.get().wrapping_add(1);
        self.tick.set(tick);
        let mut stamp = self.stamp.borrow_mut();
        if stamp.len() < self.chords.len() {
            stamp.resize(self.chords.len(), 0);
        }
        for j in self.cell_of(lo.y - reach)..=self.cell_of(hi.y + reach) {
            for i in self.cell_of(lo.x - reach)..=self.cell_of(hi.x + reach) {
                let Some(v) = self.buckets.get(&(i, j)) else { continue };
                // Newest first: the latest passes are the likeliest to cover what is left.
                for &id in v.iter().rev() {
                    if stamp[id as usize] != tick {
                        stamp[id as usize] = tick;
                        if !f(id, &self.chords[id as usize]) {
                            return;
                        }
                    }
                }
            }
        }
    }

    /// The parts of the leading half-rim at `c`, heading `u`, not covered by any capsule (but `skip`),
    /// as intervals of s = l / r in [-1, 1]. The region is not looked at.
    fn rim_uncovered(&self, c: Point2, u: Point2, skip: u32, early: bool) -> Vec<(f64, f64)> {
        let mut rem = vec![(-1.0, 1.0)];
        let ang_u = u.y.atan2(u.x);
        let r = self.r;
        let mut seen = 0u64;
        self.near(c, c, 2.0 * r, |id, k| {
            seen += 1;
            if id == skip {
                return true;
            }
            if let Some((lo, hi)) = covered_arc(c, r, k) {
                let hw = 0.5 * (hi - lo);
                if hw >= PI {
                    rem.clear();
                } else {
                    // Centre of the arc from the heading, in (-pi, pi]; then the copies that reach the leading half.
                    let mid = (0.5 * (lo + hi) - ang_u).rem_euclid(TAU);
                    for m in [mid - TAU, mid] {
                        let (t0, t1) = ((m - hw).max(-FRAC_PI_2), (m + hw).min(FRAC_PI_2));
                        if t0 < t1 {
                            subtract(&mut rem, t0.sin(), t1.sin());
                        }
                    }
                }
            }
            !(early && rem.is_empty())
        });
        self.seen.set(self.seen.get() + seen);
        rem
    }

    /// Length (in s) of the intervals of the half-rim that lie inside the initial region.
    fn rim_in_region(&self, c: Point2, u: Point2, rem: &[(f64, f64)]) -> f64 {
        if rem.is_empty() {
            return 0.0;
        }
        let r = self.r;
        let n = Point2::new(-u.y, u.x);
        // Where the leading half-rim crosses the region's edges.
        let mut cross: Vec<f64> = Vec::new();
        for l in self.region.loops() {
            let p = l.points();
            for i in 0..p.len() {
                let (a, b) = (p[i], p[(i + 1) % p.len()]);
                let (d, ac) = (sub(b, a), sub(a, c));
                let (aa, bb, cc) = (dot(d, d), dot(ac, d), dot(ac, ac) - r * r);
                let disc = bb * bb - aa * cc;
                // A rim that only just misses an edge still splits there: otherwise the midpoint test below can
                // land on the point of tangency itself and decide the whole interval on rounding noise.
                if disc < -1e-9 * aa * r * r || aa == 0.0 {
                    continue;
                }
                let s = disc.max(0.0).sqrt();
                for t in [(-bb - s) / aa, (-bb + s) / aa] {
                    if (0.0..=1.0).contains(&t) {
                        let q = Point2::new(ac.x + t * d.x, ac.y + t * d.y);
                        if dot(q, u) > 0.0 {
                            cross.push((dot(q, n) / r).clamp(-1.0, 1.0));
                        }
                    }
                }
            }
        }
        cross.sort_by(f64::total_cmp);
        let mut total = 0.0;
        for &(lo, hi) in rem {
            let mut s0 = lo;
            let mut piece = |s0: f64, s1: f64| {
                if s1 > s0 {
                    let s = 0.5 * (s0 + s1);
                    let f = (1.0 - s * s).max(0.0).sqrt();
                    if self.region.contains(Point2::new(c.x + r * (f * u.x + s * n.x), c.y + r * (f * u.y + s * n.y))) {
                        total += s1 - s0;
                    }
                }
            };
            for &x in cross.iter().filter(|&&x| x > lo && x < hi) {
                piece(s0, x);
                s0 = x;
            }
            piece(s0, hi);
        }
        total
    }

    /// Is the point cut (within r of a live chord)?
    fn is_cut(&self, p: Point2) -> bool {
        let mut cut = false;
        let r2 = self.r * self.r;
        self.near(p, p, self.r, |_, k| {
            cut = dist2_seg(p, k) <= r2;
            !cut
        });
        cut
    }
    fn in_stock(&self, p: Point2) -> bool {
        self.region.contains(p) && !self.is_cut(p)
    }

    /// Length (parameter 0..1) of the segment p -> q that is in the region and outside every capsule but `skip`'s.
    fn seg_exposed(&self, p: Point2, q: Point2, skip: u32) -> f64 {
        let mut rem = vec![(0.0, 1.0)];
        let lo = Point2::new(p.x.min(q.x), p.y.min(q.y));
        let hi = Point2::new(p.x.max(q.x), p.y.max(q.y));
        let r = self.r;
        self.near(lo, hi, r, |id, k| {
            if id != skip {
                if let Some((t0, t1)) = covered_seg(p, q, r, k) {
                    subtract(&mut rem, t0, t1);
                }
            }
            !rem.is_empty()
        });
        // Pieces outside the region are not stock: split at the edge crossings, test midpoints.
        let d = sub(q, p);
        let mut cross = Vec::new();
        for l in self.region.loops() {
            let pts = l.points();
            for i in 0..pts.len() {
                let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
                let e = sub(b, a);
                let den = d.x * e.y - d.y * e.x;
                if den != 0.0 {
                    let ap = sub(a, p);
                    let (t, s) = ((ap.x * e.y - ap.y * e.x) / den, (ap.x * d.y - ap.y * d.x) / den);
                    if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&s) {
                        cross.push(t);
                    }
                }
            }
        }
        cross.sort_by(f64::total_cmp);
        let mut total = 0.0;
        for &(lo, hi) in &rem {
            let mut t0 = lo;
            for t1 in cross.iter().copied().filter(|&x| x > lo && x < hi).chain([hi]) {
                let m = 0.5 * (t0 + t1);
                if t1 > t0 && self.region.contains(Point2::new(p.x + m * d.x, p.y + m * d.y)) {
                    total += t1 - t0;
                }
                t0 = t1;
            }
        }
        total
    }

    /// Does chord `id` add nothing to the cut area? Its capsule's outline (two half-circles, two sides) and its
    /// axis must lie in other capsules or outside the region. (Not a proof: a hole of the other capsules lying
    /// wholly inside this one, touching neither outline nor axis, would be reopened as phantom stock: reads high.)
    fn buried(&self, id: u32) -> bool {
        let k = self.chords[id as usize];
        let r = self.r;
        for (c, u) in [(k.a, Point2::new(-k.e.x, -k.e.y)), (k.b, k.e)] {
            let rem = self.rim_uncovered(c, u, id, true);
            if self.rim_in_region(c, u, &rem) > COVER_EPS {
                return false;
            }
        }
        if k.len > 0.0 {
            let off = Point2::new(-k.e.y * r, k.e.x * r);
            for s in [1.0, -1.0, 0.0] {
                let o = Point2::new(s * off.x, s * off.y);
                let (p, q) = (Point2::new(k.a.x + o.x, k.a.y + o.y), Point2::new(k.b.x + o.x, k.b.y + o.y));
                if self.seg_exposed(p, q, id) > COVER_EPS {
                    return false;
                }
            }
        } else if !self.is_cut_but(k.a, id) && self.region.contains(k.a) {
            return false;
        }
        true
    }
    fn is_cut_but(&self, p: Point2, skip: u32) -> bool {
        let mut cut = false;
        let r2 = self.r * self.r;
        self.near(p, p, self.r, |id, k| {
            cut = id != skip && dist2_seg(p, k) <= r2;
            !cut
        });
        cut
    }

    /// Drop the buried chords among those near the chords added since the last sweep. Undoable (logged).
    fn sweep(&mut self) {
        let (mut lo, mut hi) = (Point2::new(f64::INFINITY, f64::INFINITY), Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
        for k in self.chords[self.prune_from.min(self.chords.len())..].iter().filter(|k| k.alive) {
            for p in [k.a, k.b] {
                lo = Point2::new(lo.x.min(p.x), lo.y.min(p.y));
                hi = Point2::new(hi.x.max(p.x), hi.y.max(p.y));
            }
        }
        self.prune_from = self.chords.len();
        self.since_prune = 0;
        if lo.x > hi.x {
            return;
        }
        let mut cand = Vec::new();
        self.near(lo, hi, 2.0 * self.r, |id, _| {
            cand.push(id);
            true
        });
        cand.sort_unstable(); // oldest first
        let last = self.chords.len() as u32 - 1;
        for id in cand {
            // The last chord stays: it may still be extended by a merge.
            if id != last && self.buried(id) {
                self.unfile(id);
                self.chords[id as usize].alive = false;
                self.alive -= 1;
                self.dropped += 1;
                self.log.push(Op::Drop(id));
            }
        }
    }

    fn chord(a: Point2, b: Point2) -> Chord {
        let d = sub(b, a);
        let len = d.x.hypot(d.y);
        let e = if len > 0.0 { Point2::new(d.x / len, d.y / len) } else { Point2::new(1.0, 0.0) };
        Chord { a, b, e, len, ang: e.y.atan2(e.x), alive: true }
    }

    /// Can the last chord be stretched to end at `b` with every swallowed vertex within MERGE_TOL of it?
    fn try_merge(&mut self, a: Point2, b: Point2) -> bool {
        let Some(&last) = self.chords.last() else { return false };
        if self.chords.len() <= self.sealed || !last.alive || last.b != a || last.len == 0.0 || a == b {
            return false;
        }
        let k = Self::chord(last.a, b);
        if k.len > 8.0 * self.r || k.len <= last.len {
            return false;
        }
        let ok = |p: Point2| {
            let d = sub(p, k.a);
            let (x, y) = (dot(d, k.e), -k.e.y * d.x + k.e.x * d.y);
            x >= 0.0 && x <= k.len && y.abs() <= MERGE_TOL
        };
        if !ok(a) || !self.mids.iter().all(|&p| ok(p)) {
            return false;
        }
        let id = self.chords.len() as u32 - 1;
        self.unfile(id);
        self.chords[id as usize] = k;
        self.file(id);
        self.mids.push(a);
        self.log.push(Op::Extend(a));
        true
    }
}

impl Stock for Arcs {
    fn name(&self) -> String {
        format!(
            "arcs (exact capsule union{}{}{})",
            if self.merge { ", merge 1um" } else { "" },
            if self.prune { ", drop buried" } else { "" },
            if self.early { ", early out" } else { "" }
        )
    }
    fn load(&self, c: Point2, u: Point2) -> f64 {
        let rem = self.rim_uncovered(c, u, u32::MAX, self.early);
        0.5 * self.rim_in_region(c, u, &rem)
    }
    fn cut(&mut self, a: Point2, b: Point2) {
        if !(self.merge && self.try_merge(a, b)) {
            self.mids.clear();
            self.chords.push(Self::chord(a, b));
            self.file(self.chords.len() as u32 - 1);
            self.alive += 1;
            self.log.push(Op::Push);
        }
        self.since_prune += 1;
        if self.prune && self.since_prune >= PRUNE_EVERY {
            self.sweep();
        }
    }
    fn mark(&mut self) -> usize {
        self.log.len()
    }
    fn undo(&mut self, mark: usize) {
        while self.log.len() > mark {
            match self.log.pop() {
                Some(Op::Push) => {
                    let id = self.chords.len() as u32 - 1;
                    self.unfile(id);
                    self.chords.pop();
                    self.alive -= 1;
                    self.mids.clear();
                    // The chord now last may not be extended again: its swallowed vertices are not kept.
                    self.sealed = self.chords.len();
                }
                Some(Op::Extend(old_b)) => {
                    let id = self.chords.len() as u32 - 1;
                    self.unfile(id);
                    self.chords[id as usize] = Self::chord(self.chords[id as usize].a, old_b);
                    self.file(id);
                    self.mids.pop();
                }
                Some(Op::Drop(id)) => {
                    self.chords[id as usize].alive = true;
                    self.file(id);
                    self.alive += 1;
                    self.dropped -= 1;
                }
                None => break,
            }
        }
        self.prune_from = self.prune_from.min(self.chords.len());
    }
    fn keep(&mut self) {
        if self.prune {
            self.sweep();
        }
        self.log.clear();
        self.log.shrink_to_fit();
        self.mids.clear();
        self.sealed = self.chords.len();
    }
    /// SAMPLED: lattice points of the capsule at a pitch of D/100 (at most rad/4), each tested exactly.
    /// Stock thinner than the pitch can be missed; no stock is ever invented.
    fn clear(&self, a: Point2, b: Point2, rad: f64) -> bool {
        let k = Self::chord(a, b);
        let h = (self.r / 50.0).min(rad / 4.0).max(1e-6);
        let f = Point2::new(-k.e.y, k.e.x);
        let (nx, ny) = (((k.len + 2.0 * rad) / h).ceil() as i64, ((2.0 * rad) / h).ceil() as i64);
        for j in 0..=ny {
            let y = -rad + 2.0 * rad * j as f64 / ny.max(1) as f64;
            for i in 0..=nx {
                let x = -rad + (k.len + 2.0 * rad) * i as f64 / nx.max(1) as f64;
                let p = Point2::new(a.x + x * k.e.x + y * f.x, a.y + x * k.e.y + y * f.y);
                if dist2_seg(p, &k) <= rad * rad * (1.0 + 1e-12) && self.in_stock(p) {
                    return false;
                }
            }
        }
        true
    }
    /// APPROXIMATE: point count on a lattice of about 400 x 400 over the region's bounding box.
    fn area(&self) -> f64 {
        let Some((lo, hi)) = self.region.bounds() else { return 0.0 };
        let h = ((hi.x - lo.x) * (hi.y - lo.y) / 160_000.0).sqrt().max(1e-9);
        let (nx, ny) = (((hi.x - lo.x) / h).ceil() as usize, ((hi.y - lo.y) / h).ceil() as usize);
        let mut n = 0usize;
        for j in 0..ny {
            for i in 0..nx {
                if self.in_stock(Point2::new(lo.x + (i as f64 + 0.5) * h, lo.y + (j as f64 + 0.5) * h)) {
                    n += 1;
                }
            }
        }
        n as f64 * h * h
    }
    fn bytes(&self) -> usize {
        use std::mem::size_of;
        self.chords.capacity() * size_of::<Chord>()
            + self.buckets.values().map(|v| v.capacity() * 4 + size_of::<Vec<u32>>() + 16).sum::<usize>()
            + self.log.capacity() * size_of::<Op>()
            + self.stamp.borrow().capacity() * 4
            + self.mids.capacity() * 16
    }
}

impl Arcs {
    pub fn live(&self) -> usize {
        self.alive
    }
    /// Brute force for tests: the measure by sampling l, each rim point tested against every chord.
    pub fn load_sampled(&self, c: Point2, u: Point2, n: usize) -> f64 {
        let (r, nn) = (self.r, Point2::new(-u.y, u.x));
        let hit = (0..n)
            .filter(|&i| {
                let s = -1.0 + 2.0 * (i as f64 + 0.5) / n as f64;
                let f = (1.0 - s * s).sqrt();
                let p = Point2::new(c.x + r * (f * u.x + s * nn.x), c.y + r * (f * u.y + s * nn.y));
                self.region.contains(p) && !self.chords.iter().any(|k| k.alive && dist2_seg(p, k) <= r * r)
            })
            .count();
        hit as f64 / n as f64
    }
}
