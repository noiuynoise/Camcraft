//! `arcfront`: the exact boundary of the standing stock, held as line segments and circular arcs.
//!
//! The stock is the initial outline minus the union of every swept capsule of radius r. Its boundary is made
//! of three kinds of piece only: parts of outline edges (segments), parts of capsule sides (segments r from a
//! cut chord) and parts of capsule end caps (arcs of radius r about a chord end). The front is a SOUP of such
//! pieces, each knowing which side is stock; no loop structure is kept. Pieces are immutable: trimming one kills
//! it and adds the parts that survive, so the undo journal only records adds and kills.
//!
//! Every stock-or-air decision is made by `depth` (signed distance to the nearest piece) at the MIDPOINT of an
//! interval between crossings, never by counting crossings: a missed or doubled crossing can only split an
//! interval in the wrong place. To keep midpoints away from boundaries a curve merely grazes, a curve is also
//! split where it comes within `NEAR` of a piece without crossing it (tangencies, piece ends lying on it).
//!
//! `load` intersects the leading half-rim with the nearby pieces in closed form and sums r (sin t1 - sin t0)
//! over the stock intervals. `cut` trims the old pieces inside the capsule and adds the parts of the capsule's
//! outline that lie in old stock. Design: "Exact arc stock model design" (Claude Doc), phase 1.
//!
//!
//! arg: the bucket side as a fraction of r (0: the default, 0.5).
//!
//! Provenance: our own design (Green's theorem, closed-form line/circle intersections, a hashed bucket index);
//! no vendor code or strategy was inspected. This one file is shared, unchanged, by the planner (beside the grid)
//! and by tools/stockbench (`#[path]`), which holds the differential checker and the tests against the oracle.
//! It names only `super::Point2` (x, y, `new`, Copy, PartialEq), so it builds in both crates.
#![allow(dead_code)]
use super::Point2;
use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, TAU};
use std::hash::{BuildHasherDefault, Hasher};

/// A point is removed by a cut only if it is closer than r - EPS_CUT to the chord (at most a 1e-9 mm skin stays).
pub const EPS_CUT: f64 = 1e-9;
/// A point reads as stock only if it is deeper than this (skins and coincident boundaries read as air).
pub const EPS_READ: f64 = 1e-7;
/// Pieces shorter than this are dropped.
pub const EPS_LEN: f64 = 1e-6;
/// A curve is also split where it passes within this of a piece it does not cross (see the module notes).
/// Not a decision tolerance: an extra split never changes a result, it only keeps midpoints off near-misses.
const NEAR: f64 = 1e-6;
/// Rim intervals narrower than this (radians) are skipped.
const MIN_RAD: f64 = 1e-12;
/// Angle slack when deciding whether an angle lies on an arc.
const ANG_TOL: f64 = 1e-12;
/// The planner's cut tolerance the grid's cell comes from (mm).
pub const TOL: f64 = 0.02;
/// The room (mm) taken off a radius where a disc or capsule is proved clear (the planner seam's `margin()`). A
/// PLANNER tolerance, not a numerical one: links and loops prove discs clear along paths microns off what was cut,
/// so it stays the grid's cell formula, TOL clamped to D/1000 ..= D/500, until plans are compared (phase 4).
pub fn margin(r: f64) -> f64 {
    let d = 2.0 * r;
    TOL.clamp(d / 1000.0, d / 500.0)
}
/// The most (mm) two load reads along a move may be apart (the seam's `pitch()`). NOT exact: an exact front sees a
/// film of any thickness, so no pitch guarantees that discrete reads along a move meet every film down to
/// EPS_READ. This keeps the grid's own pitch at D = 10 mm (D/500) until the stations are replaced by a swept read.
pub const PITCH: f64 = 0.02;
/// Outline edges are split at build time into pieces of at most this many r (keeps re-filing a trimmed edge local).
const MAX_EDGE_R: f64 = 8.0;

// ---------------------------------------------------------------------------------------------------------------
// Small vector helpers.

#[inline]
fn add(a: Point2, b: Point2) -> Point2 {
    Point2::new(a.x + b.x, a.y + b.y)
}
#[inline]
fn sub(a: Point2, b: Point2) -> Point2 {
    Point2::new(a.x - b.x, a.y - b.y)
}
#[inline]
fn mul(a: Point2, s: f64) -> Point2 {
    Point2::new(a.x * s, a.y * s)
}
#[inline]
fn dot(a: Point2, b: Point2) -> f64 {
    a.x * b.x + a.y * b.y
}
#[inline]
fn cross(a: Point2, b: Point2) -> f64 {
    a.x * b.y - a.y * b.x
}
#[inline]
fn norm(a: Point2) -> f64 {
    (a.x * a.x + a.y * a.y).sqrt()
}
#[inline]
fn polar(c: Point2, r: f64, t: f64) -> Point2 {
    let (s, co) = t.sin_cos();
    Point2::new(c.x + r * co, c.y + r * s)
}
/// Distance from p to the segment a-b, and the parameter of the foot in [0, 1].
#[inline]
fn seg_dist(p: Point2, a: Point2, b: Point2) -> (f64, f64) {
    let d = sub(b, a);
    let l2 = dot(d, d);
    let t = if l2 > 0.0 { (dot(sub(p, a), d) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (norm(sub(p, add(a, mul(d, t)))), t)
}
/// Offset of angle `phi` along an arc starting at t0 with the given span, if it lies on the arc (with slack).
#[inline]
fn arc_param(t0: f64, span: f64, phi: f64) -> Option<f64> {
    let l = (phi - t0).rem_euclid(TAU);
    if l <= span + ANG_TOL {
        Some(l.min(span))
    } else if l >= TAU - ANG_TOL {
        Some(0.0)
    } else {
        None
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Geometry of a piece.

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Geom {
    Seg { a: Point2, b: Point2 },
    /// Counter-clockwise from angle t0 to t1 (> t0) about c, radius r.
    Arc { c: Point2, r: f64, t0: f64, t1: f64 },
}

impl Geom {
    /// The natural parameter range end: 1 for a segment (t in [0, 1]), the span for an arc (offset from t0).
    fn pend(&self) -> f64 {
        match *self {
            Geom::Seg { .. } => 1.0,
            Geom::Arc { t0, t1, .. } => t1 - t0,
        }
    }
    /// mm per unit of parameter.
    fn scale(&self) -> f64 {
        match *self {
            Geom::Seg { a, b } => norm(sub(b, a)),
            Geom::Arc { r, .. } => r,
        }
    }
    fn at(&self, u: f64) -> Point2 {
        match *self {
            Geom::Seg { a, b } => add(a, mul(sub(b, a), u)),
            Geom::Arc { c, r, t0, .. } => polar(c, r, t0 + u),
        }
    }
    /// The part between parameters u0 and u1.
    fn part(&self, u0: f64, u1: f64) -> Geom {
        match *self {
            Geom::Seg { .. } => Geom::Seg { a: if u0 == 0.0 { self.at(0.0) } else { self.at(u0) }, b: if u1 == 1.0 { self.at(1.0) } else { self.at(u1) } },
            Geom::Arc { c, r, t0, t1 } => Geom::Arc { c, r, t0: t0 + u0, t1: if u1 == t1 - t0 { t1 } else { t0 + u1 } },
        }
    }
    fn start(&self) -> Point2 {
        self.at(0.0)
    }
    fn end(&self) -> Point2 {
        match *self {
            Geom::Seg { b, .. } => b,
            Geom::Arc { c, r, t1, .. } => polar(c, r, t1),
        }
    }
    /// Direction of travel at parameter u (unit).
    fn tangent(&self, u: f64) -> Point2 {
        match *self {
            Geom::Seg { a, b } => {
                let d = sub(b, a);
                mul(d, 1.0 / norm(d))
            }
            Geom::Arc { t0, .. } => {
                let (s, c) = (t0 + u).sin_cos();
                Point2::new(-s, c)
            }
        }
    }
    fn bbox(&self) -> (Point2, Point2) {
        match *self {
            Geom::Seg { a, b } => (Point2::new(a.x.min(b.x), a.y.min(b.y)), Point2::new(a.x.max(b.x), a.y.max(b.y))),
            Geom::Arc { c, r, t0, t1 } => {
                let (p, q) = (polar(c, r, t0), polar(c, r, t1));
                let (mut lo, mut hi) = (Point2::new(p.x.min(q.x), p.y.min(q.y)), Point2::new(p.x.max(q.x), p.y.max(q.y)));
                for k in 0..4 {
                    let ang = k as f64 * FRAC_PI_2;
                    if arc_param(t0, t1 - t0, ang).is_some() {
                        let e = polar(c, r, ang);
                        lo = Point2::new(lo.x.min(e.x), lo.y.min(e.y));
                        hi = Point2::new(hi.x.max(e.x), hi.y.max(e.y));
                    }
                }
                (lo, hi)
            }
        }
    }
    /// Nearest point to p: (distance, parameter, end: 0 = interior, 1 = start, 2 = end).
    fn nearest(&self, p: Point2) -> (f64, f64, u8) {
        match *self {
            Geom::Seg { a, b } => {
                let (d, t) = seg_dist(p, a, b);
                (d, t, if t <= 0.0 { 1 } else if t >= 1.0 { 2 } else { 0 })
            }
            Geom::Arc { c, r, t0, t1 } => {
                let v = sub(p, c);
                let h = norm(v);
                let span = t1 - t0;
                if h > 0.0 {
                    let l = (v.y.atan2(v.x) - t0).rem_euclid(TAU);
                    if l <= span {
                        return ((h - r).abs(), l, 0);
                    }
                }
                let (d0, d1) = (norm(sub(p, polar(c, r, t0))), norm(sub(p, polar(c, r, t1))));
                if d0 <= d1 { (d0, 0.0, 1) } else { (d1, span, 2) }
            }
        }
    }
    /// Is p on the left of the direction of travel, judged at parameter u (the piece's own carrier)?
    fn left_of(&self, p: Point2) -> bool {
        match *self {
            Geom::Seg { a, b } => cross(sub(b, a), sub(p, a)) > 0.0,
            Geom::Arc { c, r, .. } => norm(sub(p, c)) < r,
        }
    }
    /// Green's integral 0.5 * (x dy - y dx) along the direction of travel, about the origin o.
    fn green(&self, o: Point2) -> f64 {
        match *self {
            Geom::Seg { a, b } => 0.5 * cross(sub(a, o), sub(b, o)),
            Geom::Arc { c, r, t0, t1 } => {
                let c = sub(c, o);
                0.5 * (r * c.x * (t1.sin() - t0.sin()) - r * c.y * (t1.cos() - t0.cos()) + r * r * (t1 - t0))
            }
        }
    }
}

/// Distance between a piece and the segment a-b (a == b: a point).
fn dist_to_seg(g: &Geom, a: Point2, b: Point2) -> f64 {
    match *g {
        Geom::Seg { a: p, b: q } => {
            let (d, e) = (sub(q, p), sub(b, a));
            let den = cross(d, e);
            if den != 0.0 {
                let ap = sub(a, p);
                let (t, s) = (cross(ap, e) / den, cross(ap, d) / den);
                if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&s) {
                    return 0.0;
                }
            }
            seg_dist(p, a, b).0.min(seg_dist(q, a, b).0).min(seg_dist(a, p, q).0).min(seg_dist(b, p, q).0)
        }
        Geom::Arc { c, r, t0, t1 } => {
            let span = t1 - t0;
            let mut best = seg_dist(polar(c, r, t0), a, b).0.min(seg_dist(polar(c, r, t1), a, b).0);
            best = best.min(g.nearest(a).0).min(g.nearest(b).0);
            // The segment crossing the arc.
            let d = sub(b, a);
            let f = sub(a, c);
            let (aa, bb, cc) = (dot(d, d), dot(f, d), dot(f, f) - r * r);
            if aa > 0.0 {
                let disc = bb * bb - aa * cc;
                if disc >= 0.0 {
                    let s = disc.sqrt();
                    for t in [(-bb - s) / aa, (-bb + s) / aa] {
                        if (0.0..=1.0).contains(&t) {
                            let q = sub(add(a, mul(d, t)), c);
                            if arc_param(t0, span, q.y.atan2(q.x)).is_some() {
                                return 0.0;
                            }
                        }
                    }
                }
                // Interior critical point: the foot of c on the segment, outside the circle.
                let t = (-bb / aa).clamp(0.0, 1.0);
                let q = sub(add(a, mul(d, t)), c);
                let h = norm(q);
                if h > r && arc_param(t0, span, q.y.atan2(q.x)).is_some() {
                    best = best.min(h - r);
                }
            }
            best
        }
    }
}

/// What a curve is split against: a finite segment, or a circle (whole, or an arc of it given as (t0, span)).
#[derive(Clone, Copy)]
enum Cutter {
    Seg(Point2, Point2),
    Circ(Point2, f64, Option<(f64, f64)>),
}
impl Cutter {
    fn of(g: &Geom) -> Cutter {
        match *g {
            Geom::Seg { a, b } => Cutter::Seg(a, b),
            Geom::Arc { c, r, t0, t1 } => Cutter::Circ(c, r, Some((t0, t1 - t0))),
        }
    }
    /// The piece's carrier moved `e` toward the stock, same ends (angle range for an arc): the boundary of the
    /// stock eroded by e, away from corners. At corners the offsets overshoot or leave a gap of order e.
    fn eroded(p: &Piece, e: f64) -> Cutter {
        match p.geom {
            Geom::Seg { a, b } => {
                let d = sub(b, a);
                let l = norm(d);
                let s = if p.stock_left { e / l } else { -e / l };
                let off = Point2::new(-d.y * s, d.x * s);
                Cutter::Seg(add(a, off), add(b, off))
            }
            Geom::Arc { c, r, t0, t1 } => Cutter::Circ(c, if p.stock_left { r - e } else { r + e }, Some((t0, t1 - t0))),
        }
    }
    fn ends(&self) -> Option<[Point2; 2]> {
        match *self {
            Cutter::Seg(a, b) => Some([a, b]),
            Cutter::Circ(c, r, Some((t0, s))) => Some([polar(c, r, t0), polar(c, r, t0 + s)]),
            Cutter::Circ(_, _, None) => None,
        }
    }
    fn on_arc(&self, q: Point2) -> bool {
        match *self {
            Cutter::Circ(c, _, Some((t0, s))) => {
                let v = sub(q, c);
                arc_param(t0, s, v.y.atan2(v.x)).is_some()
            }
            _ => true,
        }
    }
}

/// Push the parameters of `g` where it crosses `k`, where it comes within NEAR of `k` without crossing, and the
/// projections of `k`'s ends that lie within NEAR of `g`.
fn splits(g: &Geom, k: &Cutter, out: &mut Vec<f64>) {
    splits_x(g, k, out, true);
}

/// `splits`, the crossings left out unless `crossings` (the caller has them from the other side: see `plan_cut`).
fn splits_x(g: &Geom, k: &Cutter, out: &mut Vec<f64>, crossings: bool) {
    match *g {
        Geom::Seg { a, b } => {
            let d = sub(b, a);
            let aa = dot(d, d);
            if aa == 0.0 {
                return;
            }
            match *k {
                Cutter::Seg(p, q) => {
                    let e = sub(q, p);
                    let den = cross(d, e);
                    if crossings && den != 0.0 {
                        let ap = sub(p, a);
                        let (t, s) = (cross(ap, e) / den, cross(ap, d) / den);
                        if (-1e-12..=1.0 + 1e-12).contains(&t) && (-1e-12..=1.0 + 1e-12).contains(&s) {
                            out.push(t.clamp(0.0, 1.0));
                        }
                    }
                }
                Cutter::Circ(c, r, _) => {
                    let f = sub(a, c);
                    let (bb, cc) = (dot(f, d), dot(f, f) - r * r);
                    let disc = bb * bb - aa * cc;
                    if crossings && disc >= 0.0 {
                        let s = disc.sqrt();
                        for t in [(-bb - s) / aa, (-bb + s) / aa] {
                            if (0.0..=1.0).contains(&t) && k.on_arc(add(a, mul(d, t))) {
                                out.push(t);
                            }
                        }
                    }
                    let t = -bb / aa;
                    if (0.0..=1.0).contains(&t) {
                        let q = add(a, mul(d, t));
                        if (norm(sub(q, c)) - r).abs() < NEAR && k.on_arc(q) {
                            out.push(t);
                        }
                    }
                }
            }
            if let Some(ends) = k.ends() {
                for q in ends {
                    let (dd, t) = seg_dist(q, a, b);
                    if dd < NEAR {
                        out.push(t);
                    }
                }
            }
        }
        Geom::Arc { c, r, t0, t1 } => {
            let span = t1 - t0;
            let push_pt = |q: Point2, out: &mut Vec<f64>| {
                let v = sub(q, c);
                if let Some(l) = arc_param(t0, span, v.y.atan2(v.x)) {
                    out.push(l);
                }
            };
            match *k {
                Cutter::Seg(p, q) => {
                    let e = sub(q, p);
                    let aa = dot(e, e);
                    if aa > 0.0 {
                        let f = sub(p, c);
                        let (bb, cc) = (dot(f, e), dot(f, f) - r * r);
                        let disc = bb * bb - aa * cc;
                        if crossings && disc >= 0.0 {
                            let s = disc.sqrt();
                            for t in [(-bb - s) / aa, (-bb + s) / aa] {
                                if (-1e-12..=1.0 + 1e-12).contains(&t) {
                                    push_pt(add(p, mul(e, t)), out);
                                }
                            }
                        }
                        let t = -bb / aa;
                        if (0.0..=1.0).contains(&t) {
                            let x = add(p, mul(e, t));
                            let h = norm(sub(x, c));
                            if (h - r).abs() < NEAR && h > 0.0 {
                                push_pt(x, out);
                            }
                        }
                    }
                }
                Cutter::Circ(c2, r2, _) => {
                    let v = sub(c2, c);
                    let d = norm(v);
                    if d > 0.0 {
                        let phi = v.y.atan2(v.x);
                        let x = (d * d + r * r - r2 * r2) / (2.0 * d * r);
                        if crossings && x.abs() <= 1.0 {
                            let al = x.acos();
                            for ang in [phi - al, phi + al] {
                                let q = polar(c, r, ang);
                                if k.on_arc(q)
                                    && let Some(l) = arc_param(t0, span, ang)
                                {
                                    out.push(l);
                                }
                            }
                        }
                        // Closest approaches lie on the line of centres.
                        for ang in [phi, phi + PI] {
                            let q = polar(c, r, ang);
                            if (norm(sub(q, c2)) - r2).abs() < NEAR && k.on_arc(q)
                                && let Some(l) = arc_param(t0, span, ang)
                            {
                                out.push(l);
                            }
                        }
                    }
                }
            }
            if let Some(ends) = k.ends() {
                for q in ends {
                    if (norm(sub(q, c)) - r).abs() < NEAR {
                        push_pt(q, out);
                    }
                }
            }
        }
    }
}

/// Push the parameter of `g` at the projection of `q`, if `q` lies within NEAR of `g`.
fn push_proj(g: &Geom, q: Point2, out: &mut Vec<f64>) {
    match *g {
        Geom::Seg { a, b } => {
            let (d, t) = seg_dist(q, a, b);
            if d < NEAR {
                out.push(t);
            }
        }
        Geom::Arc { c, r, t0, t1 } => {
            let v = sub(q, c);
            if (norm(v) - r).abs() < NEAR
                && let Some(l) = arc_param(t0, t1 - t0, v.y.atan2(v.x))
            {
                out.push(l);
            }
        }
    }
}

/// Sort and dedupe parameters, add 0 and `end`.
fn breaks(v: &mut Vec<f64>, end: f64) {
    v.push(0.0);
    v.push(end);
    for x in v.iter_mut() {
        *x = x.clamp(0.0, end);
    }
    v.sort_by(f64::total_cmp);
    v.dedup();
}

// ---------------------------------------------------------------------------------------------------------------
// The model.

#[derive(Clone, Copy, Debug)]
pub struct Piece {
    pub geom: Geom,
    /// Bounding box (lo.x, lo.y, hi.x, hi.y), rounded outward to f32.
    bb: [f32; 4],
    /// Which side the stock is on, walking the piece from start to end.
    pub stock_left: bool,
    pub alive: bool,
}

impl Piece {
    fn new(geom: Geom, stock_left: bool) -> Piece {
        let (lo, hi) = geom.bbox();
        let dn = |v: f64| { let f = v as f32; if f as f64 > v { f.next_down() } else { f } };
        let up = |v: f64| { let f = v as f32; if (f as f64) < v { f.next_up() } else { f } };
        Piece { geom, bb: [dn(lo.x), dn(lo.y), up(hi.x), up(hi.y)], stock_left, alive: true }
    }
    /// Distance from p to the bounding box (0 inside): a lower bound on the distance to the piece.
    #[inline]
    fn bb_dist(&self, p: Point2) -> f64 {
        let dx = (self.bb[0] as f64 - p.x).max(p.x - self.bb[2] as f64).max(0.0);
        let dy = (self.bb[1] as f64 - p.y).max(p.y - self.bb[3] as f64).max(0.0);
        (dx * dx + dy * dy).sqrt()
    }
    /// Do the bounding boxes, the other padded by `pad`, meet?
    #[inline]
    fn bb_meets(&self, lo: Point2, hi: Point2, pad: f64) -> bool {
        self.bb[0] as f64 <= hi.x + pad && self.bb[2] as f64 >= lo.x - pad && self.bb[1] as f64 <= hi.y + pad && self.bb[3] as f64 >= lo.y - pad
    }
}

/// A journal entry, stored as one u32 (kind in the low 2 bits, piece id or cut record index above).
#[derive(Clone, Copy, Debug)]
enum Edit {
    Added(u32),
    Killed(u32),
    /// Start of a cut: index of its record in `cuts` (the state to restore).
    Cut(u32),
}
impl Edit {
    fn enc(self) -> u32 {
        match self {
            Edit::Added(i) => i << 2,
            Edit::Killed(i) => (i << 2) | 1,
            Edit::Cut(i) => (i << 2) | 2,
        }
    }
    fn dec(v: u32) -> Edit {
        match v & 3 {
            0 => Edit::Added(v >> 2),
            1 => Edit::Killed(v >> 2),
            _ => Edit::Cut(v >> 2),
        }
    }
}

/// FxHash-style hasher for the bucket keys.
#[derive(Default)]
struct Fx(u64);
impl Hasher for Fx {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0.rotate_left(5) ^ b as u64).wrapping_mul(0x51_7c_c1_b7_27_22_0a_95);
        }
    }
    fn write_i32(&mut self, i: i32) {
        self.0 = (self.0.rotate_left(5) ^ (i as u32 as u64)).wrapping_mul(0x51_7c_c1_b7_27_22_0a_95);
    }
}
type Buckets = HashMap<(i32, i32), Vec<u32>, BuildHasherDefault<Fx>>;

pub struct ArcFront {
    r: f64,
    side: f64,
    pieces: Vec<Piece>,
    free: Vec<u32>,
    index: Buckets,
    /// Bucket range ever used (for the ray cast).
    imax: i32,
    journal: Vec<u32>,
    /// Per journaled cut: (last_cut_end, area) before it.
    cuts: Vec<(Option<(Point2, f64)>, f64)>,
    area: f64,
    origin: Point2,
    /// The outline's bounding box (for `squares`).
    bounds: (Point2, Point2),
    /// The end and radius of the last cut (the chained-cut rule).
    last_cut_end: Option<(Point2, f64)>,
    live: usize,
    stamp: RefCell<Vec<u32>>,
    tick: Cell<u32>,
    scratch: RefCell<Vec<f64>>,
    ids_buf: RefCell<Vec<u32>>,
    /// The read threshold (EPS_READ unless changed for an experiment with `set_eps_read`).
    eps_read: f64,
    /// Debug: check invariants after each cut (off by default: O(pieces) a cut); the first failure is kept in
    /// `fault` (never a panic: the caller decides).
    pub check: bool,
    pub fault: Option<String>,
    /// Ends of the pieces dropped for being shorter than EPS_LEN: the ends that met them are exempt from the
    /// end-matching invariant (debug only; rare).
    pub dropped: Vec<Point2>,
}

/// One split-and-classify result: kills and adds, applied after all geometry is done.
struct Plan {
    kill: Vec<u32>,
    add: Vec<Piece>,
    dropped: Vec<Point2>,
}

impl ArcFront {
    /// The front of the stock bounded by `loops` under the even-odd rule (outer loops and holes, any winding,
    /// loops not crossing), for a cutter of radius `r`.
    pub fn new(loops: &[Vec<Point2>], r: f64, arg: f64) -> ArcFront {
        let side = r * if arg > 0.0 { arg } else { 0.5 };
        let bounds = loops_bounds(loops);
        let origin = bounds.map(|(lo, hi)| mul(add(lo, hi), 0.5)).unwrap_or(Point2::new(0.0, 0.0));
        let mut m = ArcFront {
            r,
            side,
            pieces: Vec::new(),
            free: Vec::new(),
            index: Buckets::default(),
            imax: i32::MIN,
            journal: Vec::new(),
            cuts: Vec::new(),
            area: 0.0,
            origin,
            bounds: bounds.unwrap_or((Point2::new(0.0, 0.0), Point2::new(0.0, 0.0))),
            last_cut_end: None,
            live: 0,
            stamp: RefCell::new(Vec::new()),
            tick: Cell::new(0),
            scratch: RefCell::new(Vec::new()),
            ids_buf: RefCell::new(Vec::new()),
            eps_read: EPS_READ,
            check: false,
            fault: None,
            dropped: Vec::new(),
        };
        for (i, p) in loops.iter().enumerate() {
            if p.len() < 3 {
                continue;
            }
            // Even nesting depth: an outer loop (stock inside); odd: a hole.
            let depth = loops.iter().enumerate().filter(|(j, o)| *j != i && loop_contains(o, p[0])).count();
            let stock_left = (loop_area(p) > 0.0) == (depth % 2 == 0);
            for k in 0..p.len() {
                let (a, b) = (p[k], p[(k + 1) % p.len()]);
                let len = norm(sub(b, a));
                if len <= 0.0 {
                    continue;
                }
                let n = (len / (MAX_EDGE_R * r)).ceil().max(1.0) as usize;
                for j in 0..n {
                    let pa = if j == 0 { a } else { add(a, mul(sub(b, a), j as f64 / n as f64)) };
                    let pb = if j + 1 == n { b } else { add(a, mul(sub(b, a), (j + 1) as f64 / n as f64)) };
                    let pc = Piece::new(Geom::Seg { a: pa, b: pb }, stock_left);
                    m.area += m.green(&pc);
                    m.insert(pc);
                }
            }
        }
        m
    }

    /// Experiment only: a different read threshold than EPS_READ (reads, `clear`).
    pub fn set_eps_read(&mut self, e: f64) {
        self.eps_read = e;
    }
    pub fn r(&self) -> f64 {
        self.r
    }
    pub fn live_pieces(&self) -> usize {
        self.live
    }
    pub fn pieces(&self) -> impl Iterator<Item = &Piece> {
        self.pieces.iter().filter(|p| p.alive)
    }

    fn green(&self, p: &Piece) -> f64 {
        let g = p.geom.green(self.origin);
        if p.stock_left { g } else { -g }
    }

    // --- index -------------------------------------------------------------------------------------------------

    #[inline]
    fn cell(&self, v: f64) -> i32 {
        (v / self.side).floor() as i32
    }
    fn cells_of(&self, g: &Geom, mut f: impl FnMut((i32, i32))) {
        let (lo, hi) = g.bbox();
        let (i0, i1, j0, j1) = (self.cell(lo.x), self.cell(hi.x), self.cell(lo.y), self.cell(hi.y));
        if i0 == i1 && j0 == j1 {
            // Most pieces are short: one cell, no test needed.
            f((i0, j0));
            return;
        }
        let reach = FRAC_1_SQRT_2 * 1.000_005 * self.side * (1.0 + 1e-9) + 1e-12;
        for j in self.cell(lo.y)..=self.cell(hi.y) {
            for i in self.cell(lo.x)..=self.cell(hi.x) {
                let mid = Point2::new((i as f64 + 0.5) * self.side, (j as f64 + 0.5) * self.side);
                if g.nearest(mid).0 <= reach {
                    f((i, j));
                }
            }
        }
    }
    fn file(&mut self, id: u32) {
        let g = self.pieces[id as usize].geom;
        let mut cells = Vec::new();
        self.cells_of(&g, |c| cells.push(c));
        for c in cells {
            self.imax = self.imax.max(c.0);
            self.index.entry(c).or_default().push(id);
        }
    }
    fn unfile(&mut self, id: u32) {
        let g = self.pieces[id as usize].geom;
        let mut cells = Vec::new();
        self.cells_of(&g, |c| cells.push(c));
        for c in cells {
            if let Some(v) = self.index.get_mut(&c) {
                if let Some(k) = v.iter().position(|&x| x == id) {
                    v.swap_remove(k);
                }
                if v.is_empty() {
                    self.index.remove(&c);
                }
            }
        }
    }
    fn insert(&mut self, p: Piece) -> u32 {
        let id = if let Some(id) = self.free.pop() {
            self.pieces[id as usize] = p;
            id
        } else {
            // Grow by a quarter, not double: the slab holds the undo history until keep(), and doubling it would
            // leave up to half of it as empty capacity.
            if self.pieces.len() == self.pieces.capacity() {
                self.pieces.reserve_exact(self.pieces.len() / 4 + 64);
            }
            self.pieces.push(p);
            self.pieces.len() as u32 - 1
        };
        self.file(id);
        self.live += 1;
        id
    }

    /// Live pieces filed in the cells that `keep` accepts within the box lo..hi, once each.
    fn collect(&self, lo: Point2, hi: Point2, out: &mut Vec<u32>, keep: impl Fn(i32, i32) -> bool) {
        out.clear();
        let tick = self.tick.get().wrapping_add(1);
        self.tick.set(tick);
        let mut stamp = self.stamp.borrow_mut();
        if stamp.len() < self.pieces.len() {
            let more = self.pieces.capacity() - stamp.len();
            stamp.reserve_exact(more);
            stamp.resize(self.pieces.len(), 0);
        }
        if tick == 0 {
            stamp.iter_mut().for_each(|s| *s = u32::MAX);
        }
        for j in self.cell(lo.y)..=self.cell(hi.y) {
            for i in self.cell(lo.x)..=self.cell(hi.x) {
                if !keep(i, j) {
                    continue;
                }
                if let Some(v) = self.index.get(&(i, j)) {
                    for &id in v {
                        if stamp[id as usize] != tick {
                            stamp[id as usize] = tick;
                            out.push(id);
                        }
                    }
                }
            }
        }
    }

    // --- point classification ------------------------------------------------------------------------------------

    /// Signed distance from p to the front, positive in stock. Exact within 4 r; beyond, +-4 r by a ray cast.
    pub fn depth(&self, p: Point2) -> f64 {
        let mut ids = Vec::new();
        let mut rad = self.side;
        loop {
            self.collect(sub(p, Point2::new(rad, rad)), add(p, Point2::new(rad, rad)), &mut ids, |_, _| true);
            if let Some(d) = self.nearest_signed(p, &ids, rad) {
                return d;
            }
            if rad >= 4.0 * self.r {
                return if self.ray_cast(p) { 4.0 * self.r } else { -4.0 * self.r };
            }
            rad *= 2.0;
        }
    }

    /// The signed distance to the nearest of `ids`, if it is within `rad`.
    fn nearest_signed(&self, p: Point2, ids: &[u32], rad: f64) -> Option<f64> {
        let mut best = f64::INFINITY;
        let mut near: [(u32, f64, f64, u8); 8] = [(0, 0.0, 0.0, 0); 8];
        let mut n = 0;
        for &id in ids {
            let pc = &self.pieces[id as usize];
            let bd = pc.bb_dist(p);
            if bd > best + 1e-12 || bd > rad {
                continue;
            }
            let g = &pc.geom;
            let (d, u, e) = g.nearest(p);
            if d < best - 1e-12 {
                best = d;
                n = 0;
            }
            if d <= best + 1e-12 && n < near.len() {
                near[n] = (id, d, u, e);
                n += 1;
            }
        }
        if best > rad {
            return None;
        }
        if best == 0.0 {
            return Some(0.0);
        }
        let near = &near[..n];
        let ties = near.iter().filter(|t| t.1 <= best + 1e-12);
        // An interior nearest point decides by its piece's side. At a shared end q, p lies in the normal cone of
        // the corner, and the piece to judge by is the one p stands most squarely beside: the largest
        // dot(inward tangent, unit(p - q)), i.e. the smallest angle between the direction into the piece and the
        // direction to p. (The other piece sees p near its own extension, where its side test is ill-conditioned.)
        let mut pick: Option<(u32, f64, f64)> = None; // (id, u, score)
        for &(id, _, u, e) in ties {
            let g = &self.pieces[id as usize].geom;
            let score = if e == 0 {
                f64::INFINITY
            } else {
                let q = g.at(u);
                let w = sub(p, q);
                let t = g.tangent(u);
                let inward = if e == 1 { t } else { mul(t, -1.0) };
                dot(inward, w) / norm(w)
            };
            if pick.is_none_or(|(_, _, s)| score > s) {
                pick = Some((id, u, score));
            }
        }
        let (id, u, score) = pick?;
        let pc = &self.pieces[id as usize];
        let left = if score == f64::INFINITY {
            pc.geom.left_of(p)
        } else {
            cross(pc.geom.tangent(u), sub(p, pc.geom.at(u))) > 0.0
        };
        Some(if left == pc.stock_left { best } else { -best })
    }

    /// Winding of the front about p by a ray along +x through the index.
    fn ray_cast(&self, p: Point2) -> bool {
        let j = self.cell(p.y);
        let mut ids = Vec::new();
        let i0 = self.cell(p.x);
        if self.imax < i0 {
            return false;
        }
        self.collect(Point2::new(p.x, p.y), Point2::new((self.imax as f64 + 0.5) * self.side, p.y), &mut ids, |_, jj| jj == j);
        let mut w = 0i32;
        for &id in &ids {
            let pc = &self.pieces[id as usize];
            match pc.geom {
                Geom::Seg { a, b } => {
                    let (a, b) = if pc.stock_left { (a, b) } else { (b, a) };
                    if (a.y <= p.y) != (b.y <= p.y) {
                        let x = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
                        if x > p.x {
                            w += if b.y > a.y { 1 } else { -1 };
                        }
                    }
                }
                Geom::Arc { c, r, t0, t1 } => {
                    let dy = p.y - c.y;
                    if dy.abs() < r {
                        let dx = (r * r - dy * dy).sqrt();
                        for sx in [1.0, -1.0] {
                            let x = c.x + sx * dx;
                            if x > p.x && arc_param(t0, t1 - t0, dy.atan2(sx * dx)).is_some() {
                                // CCW travel goes up on the right of the circle.
                                let up = sx > 0.0;
                                w += if up == pc.stock_left { 1 } else { -1 };
                            }
                        }
                    }
                }
            }
        }
        w > 0
    }

    // --- load ------------------------------------------------------------------------------------------------------

    /// The stock intervals of the leading half-rim at c heading u, as (s0, s1) with s = l / r in [-1, 1].
    fn rim_stock(&self, c: Point2, u: Point2, r: f64, mut each: impl FnMut(f64, f64) -> bool) {
        let mut ids = std::mem::take(&mut *self.ids_buf.borrow_mut());
        // Every cell within one side of the leading half-rim: all pieces within `side` of any rim point, so the
        // midpoints can be classified from this list alone when their nearest piece is within `side`.
        let side = self.side;
        let band = FRAC_1_SQRT_2 * 1.000_005 * side + side + NEAR;
        let (lo, hi) = (sub(c, Point2::new(r + band, r + band)), add(c, Point2::new(r + band, r + band)));
        self.collect(lo, hi, &mut ids, |i, j| {
            let m = Point2::new((i as f64 + 0.5) * side, (j as f64 + 0.5) * side);
            let w = sub(m, c);
            (norm(w) - r).abs() <= band && dot(w, u) >= -band
        });
        let t0 = u.y.atan2(u.x) - FRAC_PI_2;
        let rim = Geom::Arc { c, r, t0, t1: t0 + PI };
        let depth_at = |m: Point2| self.nearest_signed(m, &ids, side).unwrap_or_else(|| self.depth(m));
        if ids.is_empty() {
            if depth_at(rim.at(FRAC_PI_2)) > self.eps_read {
                each(-1.0, 1.0);
            }
            *self.ids_buf.borrow_mut() = ids;
            return;
        }
        let mut sp = std::mem::take(&mut *self.scratch.borrow_mut());
        sp.clear();
        // Split where the rim meets the boundary of the stock eroded by the read threshold (each piece moved that
        // far toward stock), so a film that thins through the threshold is split where it does.
        let reach = self.eps_read + 2.0 * NEAR;
        for &id in &ids {
            let pc = &self.pieces[id as usize];
            // Only pieces whose box meets the annulus about the rim.
            let bd = pc.bb_dist(c);
            let far = {
                let dx = (c.x - pc.bb[0] as f64).abs().max((c.x - pc.bb[2] as f64).abs());
                let dy = (c.y - pc.bb[1] as f64).abs().max((c.y - pc.bb[3] as f64).abs());
                (dx * dx + dy * dy).sqrt()
            };
            if bd > r + reach || far < r - reach {
                continue;
            }
            splits(&rim, &Cutter::eroded(pc, self.eps_read), &mut sp);
        }
        breaks(&mut sp, PI);
        for w in sp.windows(2) {
            let (l0, l1) = (w[0], w[1]);
            if l1 - l0 < MIN_RAD {
                continue;
            }
            if depth_at(rim.at(0.5 * (l0 + l1))) > self.eps_read && !each(-l0.cos(), -l1.cos()) {
                break;
            }
        }
        *self.scratch.borrow_mut() = sp;
        *self.ids_buf.borrow_mut() = ids;
    }

    /// The load, stopping once it passes `most` (the planner's early exit: what is told then is only over it).
    pub fn load_upto(&self, c: Point2, u: Point2, most: f64) -> f64 {
        self.load_upto_r(c, u, self.r, most)
    }
    /// The load of a cutter of radius `rr` (the model's own r is only the default).
    pub fn load_upto_r(&self, c: Point2, u: Point2, rr: f64, most: f64) -> f64 {
        let mut s = 0.0;
        self.rim_stock(c, u, rr, |s0, s1| {
            s += s1 - s0;
            0.5 * s <= most
        });
        0.5 * s
    }

    // --- cut -------------------------------------------------------------------------------------------------------

    fn plan_cut(&self, a: Point2, b: Point2, r: f64, chained: bool) -> Plan {
        let len = norm(sub(b, a));
        let mut cands: Vec<Piece> = Vec::with_capacity(4);
        let mut bounds: Vec<Cutter> = Vec::with_capacity(4);
        if len > 0.0 {
            let e = mul(sub(b, a), 1.0 / len);
            let n = Point2::new(-e.y, e.x);
            let ang = e.y.atan2(e.x);
            let (al, bl, ar, br) = (add(a, mul(n, r)), add(b, mul(n, r)), sub(a, mul(n, r)), sub(b, mul(n, r)));
            cands.push(Piece::new(Geom::Seg { a: al, b: bl }, true));
            cands.push(Piece::new(Geom::Seg { a: ar, b: br }, false));
            cands.push(Piece::new(Geom::Arc { c: b, r, t0: ang - FRAC_PI_2, t1: ang + FRAC_PI_2 }, false));
            if !chained {
                cands.push(Piece::new(Geom::Arc { c: a, r, t0: ang + FRAC_PI_2, t1: ang + 3.0 * FRAC_PI_2 }, false));
            }
            bounds.extend([Cutter::Seg(al, bl), Cutter::Seg(ar, br), Cutter::Circ(a, r, None), Cutter::Circ(b, r, None)]);
        } else {
            cands.push(Piece::new(Geom::Arc { c: a, r, t0: 0.0, t1: PI }, false));
            cands.push(Piece::new(Geom::Arc { c: a, r, t0: PI, t1: TAU }, false));
            bounds.push(Cutter::Circ(a, r, None));
        }
        // Everything within `side` of the capsule: candidate midpoints classify from this list when their nearest
        // piece is that close.
        let side = self.side;
        let pad = r + side + 2.0 * NEAR;
        let (clo, chi) = (Point2::new(a.x.min(b.x), a.y.min(b.y)), Point2::new(a.x.max(b.x), a.y.max(b.y)));
        let (lo, hi) = (sub(clo, Point2::new(pad, pad)), add(chi, Point2::new(pad, pad)));
        let mut near = Vec::new();
        self.collect(lo, hi, &mut near, |_, _| true);
        let mut plan = Plan { kill: Vec::new(), add: Vec::new(), dropped: Vec::new() };
        let mut sp = Vec::new();

        // Trim the old pieces: drop the parts strictly inside the capsule. Where an old piece meets the capsule's
        // outline, its split points are kept (`xpts`: piece, point) and each candidate is split at their projections
        // instead of crossing the two afresh: near-parallel lines (a chord turning by 1e-5 rad) put the same crossing
        // microns apart when it is solved from each side, and the old piece's last kept end and the candidate's first
        // would not meet.
        let mut xpts: Vec<(u32, Point2)> = Vec::new();
        let mut seen: Vec<u32> = Vec::new();
        let inside = |p: Point2| seg_dist(p, a, b).0 < r - EPS_CUT;
        for &id in &near {
            let pc = &self.pieces[id as usize];
            if !pc.bb_meets(clo, chi, r) || dist_to_seg(&pc.geom, a, b) >= r - EPS_CUT {
                continue;
            }
            sp.clear();
            for k in &bounds {
                let n0 = sp.len();
                splits(&pc.geom, k, &mut sp);
                let end = pc.geom.pend();
                for &t in &sp[n0..] {
                    xpts.push((id, pc.geom.at(t.clamp(0.0, end))));
                }
            }
            seen.push(id);
            let end = pc.geom.pend();
            breaks(&mut sp, end);
            // An arc on the circle of a capsule end (a chained cut's last end cap, a re-walked one): the open half
            // of it toward the chord is strictly inside the capsule, however shallow near the sides, so it is told
            // by angle. A depth test there leaves a sliver of it standing within EPS_CUT where the capsule's side
            // runs off it at a tangent, and the side, kept in old stock, then doubles it.
            let on_end = match pc.geom {
                Geom::Arc { c, r: rp, .. } if rp == r && a != b => {
                    if c == a {
                        Some(1.0)
                    } else if c == b {
                        Some(-1.0)
                    } else {
                        None
                    }
                }
                _ => None,
            };
            let keep: Vec<bool> = sp
                .windows(2)
                .map(|w| {
                    let m = 0.5 * (w[0] + w[1]);
                    match (on_end, pc.geom) {
                        (Some(sign), Geom::Arc { t0, .. }) => {
                            let t = t0 + m;
                            sign * (t.cos() * (b.x - a.x) + t.sin() * (b.y - a.y)) <= 0.0
                        }
                        _ => !inside(pc.geom.at(m)),
                    }
                })
                .collect();
            if keep.iter().all(|&k| k) {
                continue;
            }
            plan.kill.push(id);
            Self::emit(&pc.geom, pc.stock_left, &sp, &keep, &mut plan.add, &mut plan.dropped);
        }

        // Trim the candidates: keep the parts in old stock.
        let depth_at = |m: Point2| self.nearest_signed(m, &near, side).unwrap_or_else(|| self.depth(m));
        let killed = &plan.kill;
        let trimmed = &plan.add;
        let covered = |m: Point2| {
            near.iter().filter(|id| !killed.contains(id)).any(|&id| {
                let pc = &self.pieces[id as usize];
                pc.bb_dist(m) <= 2.0 * EPS_CUT && pc.geom.nearest(m).0 <= 2.0 * EPS_CUT
            }) || trimmed.iter().any(|pc| pc.geom.nearest(m).0 <= 2.0 * EPS_CUT)
        };
        let mut added = Vec::new();
        let mut dropped = Vec::new();
        for cd in &cands {
            sp.clear();
            let (glo, ghi) = cd.geom.bbox();
            for &id in &near {
                let pc = &self.pieces[id as usize];
                if pc.bb_meets(glo, ghi, 2.0 * NEAR) {
                    if seen.contains(&id) {
                        splits_x(&cd.geom, &Cutter::of(&pc.geom), &mut sp, false);
                        for &(pid, q) in &xpts {
                            if pid == id {
                                push_proj(&cd.geom, q, &mut sp);
                            }
                        }
                    } else {
                        splits(&cd.geom, &Cutter::of(&pc.geom), &mut sp);
                    }
                }
            }
            breaks(&mut sp, cd.geom.pend());
            let keep: Vec<bool> = sp
                .windows(2)
                .map(|w| {
                    let m = cd.geom.at(0.5 * (w[0] + w[1]));
                    let d = depth_at(m);
                    // In old stock but within EPS_CUT of the old boundary: new boundary only if no surviving old
                    // piece already runs there. (An old piece that close to the capsule survives the trim, so the
                    // candidate would duplicate it; but where two near-coincident circles cross, the old piece is
                    // killed on the far side of the crossing and the candidate must take over right from it.)
                    d > EPS_CUT || (d > 0.0 && !covered(m))
                })
                .collect();
            Self::emit(&cd.geom, cd.stock_left, &sp, &keep, &mut added, &mut dropped);
        }
        plan.add.extend(added);
        plan.dropped.extend(dropped);
        plan
    }

    /// Add the kept runs of intervals as pieces (dropping any shorter than EPS_LEN).
    fn emit(g: &Geom, stock_left: bool, br: &[f64], keep: &[bool], out: &mut Vec<Piece>, dropped: &mut Vec<Point2>) {
        let scale = g.scale();
        let mut k = 0;
        while k < keep.len() {
            if !keep[k] {
                k += 1;
                continue;
            }
            let s = k;
            while k < keep.len() && keep[k] {
                k += 1;
            }
            let (u0, u1) = (br[s], br[k]);
            if (u1 - u0) * scale < EPS_LEN {
                dropped.push(g.at(u0));
                dropped.push(g.at(u1));
                continue;
            }
            out.push(Piece::new(if u0 == 0.0 && u1 == g.pend() { *g } else { g.part(u0, u1) }, stock_left));
        }
    }

    fn apply(&mut self, plan: Plan) {
        if self.check {
            self.dropped.extend_from_slice(&plan.dropped);
        }
        for id in plan.kill {
            let pc = self.pieces[id as usize];
            self.unfile(id);
            self.pieces[id as usize].alive = false;
            self.live -= 1;
            self.area -= self.green(&pc);
            self.journal.push(Edit::Killed(id).enc());
        }
        for pc in plan.add {
            self.area += self.green(&pc);
            let id = self.insert(pc);
            self.journal.push(Edit::Added(id).enc());
        }
    }

    // --- debug -----------------------------------------------------------------------------------------------------

    /// The full Green's sum over the live pieces.
    pub fn area_full(&self) -> f64 {
        self.pieces.iter().filter(|p| p.alive).map(|p| self.green(p)).sum()
    }

    /// Invariants near the capsule a-b just cut: (live pieces whose midpoint is strictly inside the capsule, piece
    /// ends within `reach` of the capsule with no other piece end within 1e-6 mm, the ends met by a piece dropped
    /// under EPS_LEN excepted).
    pub fn invariants_near(&self, a: Point2, b: Point2, reach: f64) -> (usize, usize) {
        self.invariants_near_r(a, b, self.r, reach)
    }
    /// As `invariants_near`, for a capsule of radius `r`.
    pub fn invariants_near_r(&self, a: Point2, b: Point2, r: f64, reach: f64) -> (usize, usize) {
        let pad = r + reach;
        let lo = Point2::new(a.x.min(b.x) - pad, a.y.min(b.y) - pad);
        let hi = Point2::new(a.x.max(b.x) + pad, a.y.max(b.y) + pad);
        let mut ids = Vec::new();
        self.collect(lo, hi, &mut ids, |_, _| true);
        let mut inside = 0;
        let mut ends = Vec::new();
        for &id in &ids {
            let g = &self.pieces[id as usize].geom;
            if seg_dist(g.at(0.5 * g.pend()), a, b).0 < r - EPS_CUT - 1e-9 {
                inside += 1;
            }
            for q in [g.start(), g.end()] {
                if seg_dist(q, a, b).0 <= r + reach * 0.5 {
                    ends.push(q);
                }
            }
        }
        let mut all = Vec::new();
        let mut buf = Vec::new();
        for &q in &ends {
            self.collect(sub(q, Point2::new(1e-6, 1e-6)), add(q, Point2::new(1e-6, 1e-6)), &mut buf, |_, _| true);
            let mut n = 0;
            for &id in &buf {
                let g = &self.pieces[id as usize].geom;
                for e in [g.start(), g.end()] {
                    if norm(sub(e, q)) <= 1e-6 {
                        n += 1;
                    }
                }
            }
            if n < 2 && self.dropped.iter().any(|d| norm(sub(*d, q)) <= 2e-6) {
                n = 2;
            }
            all.push(n);
        }
        // Each end counts itself, so n >= 2 means it has a partner. (Not "exactly one": two ends of a piece barely
        // longer than EPS_LEN both lie within 1e-6 of a joint, so a joint next to such a piece counts three.)
        (inside, all.iter().filter(|&&n| n < 2).count())
    }
}

impl ArcFront {
    /// Cut the capsule of radius `rad` about a -> b (the planner bores with r + rh as well as r); returns the area
    /// of stock it cleared (the area before less the area after, both kept by Green's theorem).
    pub fn cut_rad(&mut self, a: Point2, b: Point2, rad: f64) -> f64 {
        let before = self.area;
        self.journal.push(Edit::Cut(self.cuts.len() as u32).enc());
        self.cuts.push((self.last_cut_end, self.area));
        // Chained: the start cap lies within the disc the last cut already removed (no smaller than this one).
        let chained = self.last_cut_end.is_some_and(|(e, lr)| e == a && lr >= rad);
        if !(chained && a == b) {
            let plan = self.plan_cut(a, b, rad, chained);
            self.apply(plan);
        }
        self.last_cut_end = Some((b, rad));
        if self.check && self.fault.is_none() {
            let full = self.area_full();
            let (inside, unpaired) = self.invariants_near_r(a, b, rad, 1e-3);
            if (full - self.area).abs() > 1e-6 * (1.0 + full.abs()) {
                self.fault = Some(format!("incremental area {} vs full {}", self.area, full));
            } else if inside != 0 {
                self.fault = Some(format!("{inside} live pieces strictly inside the capsule just cut"));
            } else if unpaired != 0 {
                self.fault = Some(format!("{unpaired} piece ends unpaired near the capsule just cut"));
            }
        }
        before - self.area
    }
}

impl ArcFront {
    pub fn name(&self) -> String {
        format!("arcfront (exact segment/arc front, bucket {:.2} r)", self.side / self.r)
    }
    /// The journal position, for `undo`.
    pub fn mark(&self) -> usize {
        self.journal.len()
    }
    pub fn undo(&mut self, mark: usize) {
        while self.journal.len() > mark {
            match self.journal.pop().map(Edit::dec) {
                Some(Edit::Added(id)) => {
                    self.unfile(id);
                    self.pieces[id as usize].alive = false;
                    self.live -= 1;
                    self.free.push(id);
                }
                Some(Edit::Killed(id)) => {
                    self.pieces[id as usize].alive = true;
                    self.file(id);
                    self.live += 1;
                }
                Some(Edit::Cut(k)) => {
                    (self.last_cut_end, self.area) = self.cuts[k as usize];
                    self.cuts.truncate(k as usize);
                }
                None => break,
            }
        }
    }
    pub fn keep(&mut self) {
        self.cuts.clear();
        for e in self.journal.drain(..) {
            if let Edit::Killed(id) = Edit::dec(e)
                && !self.pieces[id as usize].alive
            {
                self.free.push(id);
            }
        }
    }
    /// Exact: a is not in stock and no piece comes closer than rad to the chord (within EPS_READ, as reads).
    pub fn clear(&self, a: Point2, b: Point2, rad: f64) -> bool {
        if self.depth(a) > self.eps_read {
            return false;
        }
        let lo = Point2::new(a.x.min(b.x) - rad, a.y.min(b.y) - rad);
        let hi = Point2::new(a.x.max(b.x) + rad, a.y.max(b.y) + rad);
        let mut ids = Vec::new();
        self.collect(lo, hi, &mut ids, |_, _| true);
        ids.iter().all(|&id| dist_to_seg(&self.pieces[id as usize].geom, a, b) >= rad - self.eps_read)
    }
    pub fn area(&self) -> f64 {
        self.area
    }
    pub fn bytes(&self) -> usize {
        use std::mem::size_of;
        self.pieces.capacity() * size_of::<Piece>()
            + self.free.capacity() * 4
            + self.index.capacity() * (size_of::<(i32, i32)>() + size_of::<Vec<u32>>() + 8)
            + self.index.values().map(|v| v.capacity() * 4).sum::<usize>()
            + self.journal.capacity() * 4
            + self.cuts.capacity() * size_of::<(Option<(Point2, f64)>, f64)>()
            + self.stamp.borrow().capacity() * 4
    }
}

impl ArcFront {
    /// Debug: the rim's breaks, and the depth at each interval's midpoint.
    pub fn explain(&self, c: Point2, u: Point2) -> Vec<(f64, f64, f64)> {
        let r = self.r;
        let t0 = u.y.atan2(u.x) - FRAC_PI_2;
        let rim = Geom::Arc { c, r, t0, t1: t0 + PI };
        let mut ids = Vec::new();
        self.collect(sub(c, Point2::new(r, r)), add(c, Point2::new(r, r)), &mut ids, |_, _| true);
        let mut sp = Vec::new();
        for &id in &ids {
            splits(&rim, &Cutter::of(&self.pieces[id as usize].geom), &mut sp);
        }
        breaks(&mut sp, PI);
        sp.windows(2).map(|w| (w[0], w[1], self.depth(rim.at(0.5 * (w[0] + w[1]))))).collect()
    }
}
impl Piece {
    /// Debug: distance from p to this piece.
    pub fn geom_dist(&self, p: Point2) -> f64 {
        self.geom.nearest(p).0
    }
}
impl ArcFront {
    /// Debug: (slab len, free, buckets, bucket entries, journal len).
    pub fn sizes(&self) -> (usize, usize, usize, usize, usize) {
        (self.pieces.len(), self.free.len(), self.index.len(), self.index.values().map(|v| v.len()).sum(), self.journal.len())
    }
}
impl ArcFront {
    /// Debug: the unpaired piece ends near the capsule a-b (end point, piece geometry).
    pub fn unpaired_near(&self, a: Point2, b: Point2, reach: f64) -> Vec<(Point2, Geom, bool)> {
        let pad = self.r + reach;
        let lo = Point2::new(a.x.min(b.x) - pad, a.y.min(b.y) - pad);
        let hi = Point2::new(a.x.max(b.x) + pad, a.y.max(b.y) + pad);
        let mut ids = Vec::new();
        self.collect(lo, hi, &mut ids, |_, _| true);
        let mut out = Vec::new();
        let mut buf = Vec::new();
        for &id in &ids {
            let g = self.pieces[id as usize].geom;
            for q in [g.start(), g.end()] {
                if seg_dist(q, a, b).0 > self.r + reach * 0.5 {
                    continue;
                }
                self.collect(sub(q, Point2::new(1e-6, 1e-6)), add(q, Point2::new(1e-6, 1e-6)), &mut buf, |_, _| true);
                let n: usize = buf.iter().map(|&j| { let h = &self.pieces[j as usize].geom; [h.start(), h.end()].iter().filter(|e| norm(sub(**e, q)) <= 1e-6).count() }).sum();
                if n < 2 && !self.dropped.iter().any(|d| norm(sub(*d, q)) <= 2e-6) {
                    out.push((q, g, self.pieces[id as usize].stock_left));
                }
            }
        }
        out
    }
}

/// The standing stock per square: exact areas (mm2), row after row from the lower corner `o`.
pub struct SquareAreas {
    pub o: Point2,
    pub side: f64,
    pub sx: usize,
    pub sy: usize,
    pub areas: Vec<f64>,
}

impl ArcFront {
    /// Does stock stand at p? The same erosion as the read: deeper than EPS_READ.
    pub fn at(&self, p: Point2) -> bool {
        self.depth(p) > self.eps_read
    }

    /// The exact area of stock in each square of side `side` over the outline's box, with `pad` squares more round
    /// it. Rasterised from the front on demand: each square's area is Green's integral over the pieces clipped to
    /// it plus the parts of its own edges that lie in stock.
    pub fn square_areas(&self, side: f64, pad: usize) -> SquareAreas {
        let (lo, hi) = self.bounds;
        let o = Point2::new(lo.x - pad as f64 * side, lo.y - pad as f64 * side);
        let sx = ((hi.x - lo.x) / side).ceil().max(1.0) as usize + 2 * pad;
        let sy = ((hi.y - lo.y) / side).ceil().max(1.0) as usize + 2 * pad;
        let mut areas = Vec::with_capacity(sx * sy);
        for j in 0..sy {
            for i in 0..sx {
                let a = Point2::new(o.x + i as f64 * side, o.y + j as f64 * side);
                areas.push(self.box_area(a, Point2::new(a.x + side, a.y + side)));
            }
        }
        SquareAreas { o, side, sx, sy, areas }
    }

    /// The exact area of stock in the box lo..hi.
    pub fn box_area(&self, lo: Point2, hi: Point2) -> f64 {
        let side = (hi.x - lo.x).max(hi.y - lo.y);
        let mut ids = Vec::new();
        // Pieces within `side` of the box too, so the box edges' midpoints classify from this list.
        self.collect(sub(lo, Point2::new(side, side)), add(hi, Point2::new(side, side)), &mut ids, |_, _| true);
        let mid = mul(add(lo, hi), 0.5);
        let full = (hi.x - lo.x) * (hi.y - lo.y);
        let touching: Vec<u32> = ids.iter().copied().filter(|&id| self.pieces[id as usize].bb_meets(lo, hi, 2.0 * NEAR)).collect();
        if touching.is_empty() {
            return if self.depth(mid) > 0.0 { full } else { 0.0 };
        }
        let corners = [lo, Point2::new(hi.x, lo.y), hi, Point2::new(lo.x, hi.y)];
        let edges: Vec<Cutter> = (0..4).map(|k| Cutter::Seg(corners[k], corners[(k + 1) % 4])).collect();
        let tol = 1e-12 * (1.0 + side);
        let strictly_in = |q: Point2| q.x > lo.x + tol && q.x < hi.x - tol && q.y > lo.y + tol && q.y < hi.y - tol;
        let on_or_in = |q: Point2| q.x >= lo.x - tol && q.x <= hi.x + tol && q.y >= lo.y - tol && q.y <= hi.y + tol;
        let mut sum = 0.0;
        let mut sp = Vec::new();
        // The front inside the box.
        for &id in &touching {
            let pc = &self.pieces[id as usize];
            sp.clear();
            for k in &edges {
                splits(&pc.geom, k, &mut sp);
            }
            breaks(&mut sp, pc.geom.pend());
            for w in sp.windows(2) {
                if w[1] <= w[0] {
                    continue;
                }
                let um = 0.5 * (w[0] + w[1]);
                let m = pc.geom.at(um);
                let take = if strictly_in(m) {
                    true
                } else if on_or_in(m) {
                    // Along the box's edge: it bounds the stock in the box only if the stock is on the box's side.
                    let t = pc.geom.tangent(um);
                    let n = if pc.stock_left { Point2::new(-t.y, t.x) } else { Point2::new(t.y, -t.x) };
                    strictly_in(add(m, mul(n, 1e-7 * (1.0 + side))))
                } else {
                    false
                };
                if take {
                    let g = pc.geom.part(w[0], w[1]).green(mid);
                    sum += if pc.stock_left { g } else { -g };
                }
            }
        }
        // The box's own edges, counter-clockwise, where they run through stock.
        for k in 0..4 {
            let e = Geom::Seg { a: corners[k], b: corners[(k + 1) % 4] };
            sp.clear();
            for &id in &touching {
                splits(&e, &Cutter::of(&self.pieces[id as usize].geom), &mut sp);
            }
            breaks(&mut sp, 1.0);
            for w in sp.windows(2) {
                if w[1] <= w[0] {
                    continue;
                }
                let m = e.at(0.5 * (w[0] + w[1]));
                let d = self.nearest_signed(m, &ids, side).unwrap_or_else(|| self.depth(m));
                if d > 1e-12 {
                    sum += e.part(w[0], w[1]).green(mid);
                }
            }
        }
        sum
    }
}

fn loops_bounds(loops: &[Vec<Point2>]) -> Option<(Point2, Point2)> {
    let mut it = loops.iter().flatten();
    let f = *it.next()?;
    let (mut lo, mut hi) = (f, f);
    for p in it {
        lo = Point2::new(lo.x.min(p.x), lo.y.min(p.y));
        hi = Point2::new(hi.x.max(p.x), hi.y.max(p.y));
    }
    Some((lo, hi))
}
/// Signed area (positive: counter-clockwise).
fn loop_area(p: &[Point2]) -> f64 {
    let n = p.len();
    0.5 * (0..n).map(|i| cross(p[i], p[(i + 1) % n])).sum::<f64>()
}
/// Even-odd point in polygon.
fn loop_contains(l: &[Point2], p: Point2) -> bool {
    let n = l.len();
    let mut inside = false;
    for i in 0..n {
        let (a, b) = (l[i], l[(i + 1) % n]);
        if (a.y <= p.y) != (b.y <= p.y) && a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y) > p.x {
            inside = !inside;
        }
    }
    inside
}
