//! `eroded`: the oracle for ArcFront's read, an exact capsule-union model of the stock ERODED by `e`.
//!
//! The read the planner gets from ArcFront is the load on the stock eroded by EPS_READ: a rim point counts only
//! when it is deeper than EPS_READ in stock (a film thinner than that is a fraction of a nanometre of metal and
//! reads as air). The eroded stock is
//!     (the outline minus a capsule of radius e about every outline edge) minus (a capsule of radius r + e about
//!     every cut chord),
//! so this model is `arcs` with every capsule inflated by e and the outline edges added as capsules of radius e.
//! Unlike `arcs` it does not rely on the capsules sharing the rim's radius: for each capsule near the rim it
//! splits the leading half-rim where it crosses (or grazes) the capsule's outline and keeps the parts whose
//! midpoint is within the capsule's radius of its chord. A rim lying exactly on a cut's end cap is then strictly
//! inside the inflated capsule, so the read there is robustly 0 (the plain `arcs` oracle is ill-conditioned).
//!
//! It also gives the TRUE (uneroded) depth of a point, for reporting how thick the films are where the eroded and
//! true reads differ. Only `load`, `cut`, `mark`, `undo` and `keep` are meant to be used.
use crate::geo::{Point2, Region};
use crate::Stock;
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI};

#[derive(Clone, Copy)]
struct Cap {
    a: Point2,
    b: Point2,
    rho: f64,
}

pub struct Eroded {
    region: Region,
    r: f64,
    e: f64,
    caps: Vec<Cap>,
    edges: usize,
    cell: f64,
    buckets: HashMap<(i32, i32), Vec<u32>>,
}

fn sub(a: Point2, b: Point2) -> Point2 {
    Point2::new(a.x - b.x, a.y - b.y)
}
fn dot(a: Point2, b: Point2) -> f64 {
    a.x * b.x + a.y * b.y
}
fn seg_dist(p: Point2, a: Point2, b: Point2) -> f64 {
    let d = sub(b, a);
    let l2 = dot(d, d);
    let t = if l2 > 0.0 { (dot(sub(p, a), d) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (p.x - a.x - t * d.x).hypot(p.y - a.y - t * d.y)
}

/// Remove [lo, hi] from a sorted list of disjoint intervals.
fn subtract(rem: &mut Vec<(f64, f64)>, lo: f64, hi: f64) {
    let mut out = Vec::with_capacity(rem.len() + 1);
    for &(a, b) in rem.iter() {
        if hi <= a || lo >= b {
            out.push((a, b));
        } else {
            if lo > a {
                out.push((a, lo));
            }
            if hi < b {
                out.push((hi, b));
            }
        }
    }
    *rem = out;
}

impl Eroded {
    pub fn new(stock: &Region, r: f64, e: f64) -> Eroded {
        let mut m = Eroded { region: stock.clone(), r, e, caps: Vec::new(), edges: 0, cell: r, buckets: HashMap::new() };
        for l in stock.loops() {
            let p = l.points();
            for i in 0..p.len() {
                // Long edges are split so the bucket index stays local.
                let (a, b) = (p[i], p[(i + 1) % p.len()]);
                let n = ((b.x - a.x).hypot(b.y - a.y) / (4.0 * r)).ceil().max(1.0) as usize;
                for j in 0..n {
                    let t0 = j as f64 / n as f64;
                    let t1 = (j + 1) as f64 / n as f64;
                    let pa = Point2::new(a.x + t0 * (b.x - a.x), a.y + t0 * (b.y - a.y));
                    let pb = if j + 1 == n { b } else { Point2::new(a.x + t1 * (b.x - a.x), a.y + t1 * (b.y - a.y)) };
                    m.push(Cap { a: pa, b: pb, rho: e });
                }
            }
        }
        m.edges = m.caps.len();
        m
    }
    fn key(&self, v: f64) -> i32 {
        (v / self.cell).floor() as i32
    }
    fn cells(&self, k: &Cap) -> Vec<(i32, i32)> {
        let pad = k.rho;
        let mut out = Vec::new();
        for j in self.key(k.a.y.min(k.b.y) - pad)..=self.key(k.a.y.max(k.b.y) + pad) {
            for i in self.key(k.a.x.min(k.b.x) - pad)..=self.key(k.a.x.max(k.b.x) + pad) {
                let mid = Point2::new((i as f64 + 0.5) * self.cell, (j as f64 + 0.5) * self.cell);
                if seg_dist(mid, k.a, k.b) <= 0.70711 * self.cell + pad + 1e-9 {
                    out.push((i, j));
                }
            }
        }
        out
    }
    fn push(&mut self, k: Cap) {
        let id = self.caps.len() as u32;
        for c in self.cells(&k) {
            self.buckets.entry(c).or_default().push(id);
        }
        self.caps.push(k);
    }
    fn pop(&mut self) {
        let k = self.caps.pop().expect("pop");
        let id = self.caps.len() as u32;
        for c in self.cells(&k) {
            if let Some(v) = self.buckets.get_mut(&c) {
                if let Some(i) = v.iter().rposition(|&x| x == id) {
                    v.remove(i);
                }
            }
        }
    }
    /// Capsules whose filed cells meet the box p +- reach, once each.
    fn near(&self, p: Point2, reach: f64) -> Vec<u32> {
        let mut out = Vec::new();
        for j in self.key(p.y - reach)..=self.key(p.y + reach) {
            for i in self.key(p.x - reach)..=self.key(p.x + reach) {
                if let Some(v) = self.buckets.get(&(i, j)) {
                    out.extend_from_slice(v);
                }
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }

    /// The covered parts of the leading half-rim (offsets lambda in [0, pi] from the rim's right end) by capsule k.
    fn covered(&self, c: Point2, t0: f64, k: &Cap, out: &mut Vec<(f64, f64)>) {
        let r = self.r;
        let rho = k.rho;
        let pt = |l: f64| Point2::new(c.x + r * (t0 + l).cos(), c.y + r * (t0 + l).sin());
        let lam = |q: Point2| {
            let v = sub(q, c);
            let l = (v.y.atan2(v.x) - t0).rem_euclid(2.0 * PI);
            if l <= PI { Some(l) } else if l > 2.0 * PI - 1e-12 { Some(0.0) } else { None }
        };
        let mut sp: Vec<f64> = vec![0.0, PI];
        // Circles about the chord ends (all crossings and closest approaches; extras are harmless).
        for o in [k.a, k.b] {
            let v = sub(o, c);
            let d = v.x.hypot(v.y);
            if d > 0.0 {
                let phi = v.y.atan2(v.x);
                let x = (d * d + r * r - rho * rho) / (2.0 * d * r);
                if x.abs() <= 1.0 {
                    let al = x.acos();
                    for ang in [phi - al, phi + al] {
                        if let Some(l) = lam(Point2::new(c.x + r * ang.cos(), c.y + r * ang.sin())) {
                            sp.push(l);
                        }
                    }
                }
                for ang in [phi, phi + PI] {
                    if let Some(l) = lam(Point2::new(c.x + r * ang.cos(), c.y + r * ang.sin())) {
                        sp.push(l);
                    }
                }
            }
        }
        // The two sides: lines at +-rho from the chord (whole lines; extras are harmless).
        let d = sub(k.b, k.a);
        let len = d.x.hypot(d.y);
        if len > 0.0 {
            let e = Point2::new(d.x / len, d.y / len);
            let n = Point2::new(-e.y, e.x);
            for s in [rho, -rho] {
                let p = Point2::new(k.a.x + s * n.x, k.a.y + s * n.y);
                // Line p + t e; circle about c.
                let f = sub(p, c);
                let bb = dot(f, e);
                let cc = dot(f, f) - r * r;
                let disc = bb * bb - cc;
                if disc >= 0.0 {
                    let sq = disc.sqrt();
                    for t in [-bb - sq, -bb + sq] {
                        if let Some(l) = lam(Point2::new(p.x + t * e.x, p.y + t * e.y)) {
                            sp.push(l);
                        }
                    }
                }
                let foot = Point2::new(p.x - bb * e.x, p.y - bb * e.y);
                let v = sub(foot, c);
                if v.x.hypot(v.y) > 0.0 {
                    for sgn in [1.0, -1.0] {
                        let ang = (sgn * v.y).atan2(sgn * v.x);
                        if let Some(l) = lam(Point2::new(c.x + r * ang.cos(), c.y + r * ang.sin())) {
                            sp.push(l);
                        }
                    }
                }
            }
        }
        sp.sort_by(f64::total_cmp);
        sp.dedup();
        let mut cur: Option<(f64, f64)> = None;
        for w in sp.windows(2) {
            let (l0, l1) = (w[0], w[1]);
            if l1 <= l0 {
                continue;
            }
            if seg_dist(pt(0.5 * (l0 + l1)), k.a, k.b) <= rho {
                cur = Some(match cur {
                    Some((a, b)) if b == l0 => (a, l1),
                    Some(iv) => {
                        out.push(iv);
                        (l0, l1)
                    }
                    None => (l0, l1),
                });
            }
        }
        if let Some(iv) = cur {
            out.push(iv);
        }
    }

    /// Is p in the eroded stock?
    pub fn in_eroded(&self, p: Point2) -> bool {
        self.region.contains(p) && self.near(p, self.r + self.e).iter().all(|&id| { let k = &self.caps[id as usize]; seg_dist(p, k.a, k.b) > k.rho })
    }
    /// The true (uneroded) signed depth of p, positive in stock: exact when it is under 1e-3 mm in size, else
    /// clamped to +-1e-3.
    pub fn true_depth(&self, p: Point2) -> f64 {
        let mut d: f64 = 1e-3;
        let mut cut = false;
        for id in self.near(p, 1e-3) {
            let k = &self.caps[id as usize];
            let s = seg_dist(p, k.a, k.b);
            if (id as usize) < self.edges {
                d = d.min(s);
            } else {
                let rad = k.rho - self.e;
                d = d.min((s - rad).abs());
                cut |= s < rad;
            }
        }
        if self.region.contains(p) && !cut { d } else { -d }
    }
}

impl Eroded {
    /// Cut a capsule of radius `rad` (tested at rad + e).
    pub fn cut_rad(&mut self, a: Point2, b: Point2, rad: f64) {
        self.push(Cap { a, b, rho: rad + self.e });
    }
    /// The load of a cutter of radius `rr` other than the model's r.
    pub fn load_r(&self, c: Point2, u: Point2, rr: f64) -> f64 {
        let r0 = self.r;
        // The rim radius is only used through self.r: a shallow copy with it changed.
        let tmp = Eroded { region: self.region.clone(), r: rr, e: self.e, caps: self.caps.clone(), edges: self.edges, cell: self.cell, buckets: self.buckets.clone() };
        let _ = r0;
        tmp.load(c, u)
    }
}

impl Stock for Eroded {
    fn name(&self) -> String {
        format!("eroded oracle (capsule union, eroded by {:e} mm)", self.e)
    }
    fn load(&self, c: Point2, u: Point2) -> f64 {
        let r = self.r;
        let t0 = u.y.atan2(u.x) - FRAC_PI_2;
        let mut rem = vec![(0.0, PI)];
        let mut cov = Vec::new();
        // Newest first (the latest cuts are the likeliest to cover what is left), so the early exit pays.
        for id in self.near(c, 2.0 * r + self.e).into_iter().rev() {
            let k = self.caps[id as usize];
            if seg_dist(c, k.a, k.b) >= r + k.rho {
                continue;
            }
            // Wholly behind the leading half-rim.
            if dot(sub(k.a, c), u).max(dot(sub(k.b, c), u)) + k.rho < 0.0 {
                continue;
            }
            cov.clear();
            self.covered(c, t0, &k, &mut cov);
            for &(lo, hi) in &cov {
                subtract(&mut rem, lo, hi);
            }
            if rem.is_empty() {
                return 0.0;
            }
        }
        // What is left is at least e from every outline edge: inside or outside the region throughout each piece
        // (no edge crosses it), so one midpoint test per piece decides it.
        let mut s = 0.0;
        for (l0, l1) in rem {
            let m = 0.5 * (l0 + l1);
            if self.region.contains(Point2::new(c.x + r * (t0 + m).cos(), c.y + r * (t0 + m).sin())) {
                s += (-l1.cos()) - (-l0.cos());
            }
        }
        0.5 * s
    }
    fn cut(&mut self, a: Point2, b: Point2) {
        self.push(Cap { a, b, rho: self.r + self.e });
    }
    fn mark(&mut self) -> usize {
        self.caps.len()
    }
    fn undo(&mut self, mark: usize) {
        while self.caps.len() > mark.max(self.edges) {
            self.pop();
        }
    }
    fn keep(&mut self) {}
    fn clear(&self, _a: Point2, _b: Point2, _rad: f64) -> bool {
        unimplemented!("eroded is a read oracle only")
    }
    fn area(&self) -> f64 {
        f64::NAN
    }
    fn bytes(&self) -> usize {
        self.caps.capacity() * std::mem::size_of::<Cap>()
    }
}
