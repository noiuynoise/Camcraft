//! `sdf` / `sdfc`: the stock as a coarse grid of clamped signed distances.
//!
//! A node every h = D / arg holds phi = signed distance to the stock boundary
//! (positive inside the stock), clamped to +-BAND cells. The boundary is the
//! zero set of the bilinear interpolant of the nodes.
//!   new    phi = signed distance to the stock polygons (even-odd)
//!   cut    phi = min(phi, dist(node, chord) - r) on the nodes within r + band
//!   load   walk the leading half-rim at h/4, bisect each in/out change, sum the
//!          lateral widths r (sin t2 - sin t1) of the in-stock arcs
//!   undo   a log of (node, old value), 8 bytes a changed node
//!
//! `sdfc` (the conservative variant) adds one bit a cell, "stock may stand in
//! this cell", kept the way the dense grid keeps its safe layer: set where the
//! cell meets the initial stock, cleared only when one capsule covers the whole
//! cell. A rim point then reads as stock when its cell's bit is set AND either
//! the interpolant says stock (+ a small bias), or the cell's nodes cannot be
//! trusted to locate a boundary: all four are outside (the stock in it is
//! smaller than a cell: a film, a cusp tip) or the field's gradient there is
//! short of 1 (two boundaries closer than a cell: a film, a cusp).
use crate::geo::{Point2, Region};
use crate::Stock;

/// The clamp, in cells.
const BAND: f64 = 3.0;
/// Rim sample spacing, in cells.
const STEP: f64 = 0.25;
/// `sdfc`: a cell whose bilinear gradient is under this is read whole.
const GRAD_MIN: f32 = 0.95;
/// `sdfc`: the interpolant counts as stock down to minus this many cells.
/// Measured, not derived: at 0.05 plan `s` still read up to 0.17 % of D low at 50 cells/D
/// (0.05 % at 100); at 0.15 no station of `s` reads low at 50, 100 or 200.
const BIAS: f32 = 0.15;
/// The top bit of a log index marks half of a flag word.
const FLAG: u32 = 1 << 31;

pub struct Sdf {
    r: f64,
    h: f64,
    x0: f64,
    y0: f64,
    nx: usize,
    ny: usize,
    clamp: f32,
    phi: Vec<f32>,
    /// `sdfc` only: bit `j * nx + i` = stock may stand in the cell whose lower-left node is (i, j).
    flag: Vec<u64>,
    cons: bool,
    /// (node, old phi bits), or two entries (FLAG | word, half of the old word).
    log: Vec<(u32, u32)>,
    /// Diagnostic switches (env SDF_NOSKIP=1: no distance-based skipping along the rim).
    skip: bool,
    /// Experiment knobs (env SDF_BIAS, SDF_STEP; default the constants).
    bias: f32,
    step: f64,
}

fn env_or(k: &str, d: f64) -> f64 {
    std::env::var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(d)
}

fn seg_dist(px: f64, py: f64, a: Point2, b: Point2) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((px - a.x) * dx + (py - a.y) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (px - a.x - t * dx).hypot(py - a.y - t * dy)
}

/// The x-interval of the capsule of radius `rho` about a -> b on the line at `y`.
fn capsule_span(a: Point2, b: Point2, rho: f64, y: f64) -> Option<(f64, f64)> {
    let mut out: Option<(f64, f64)> = None;
    let mut add = |l: f64, r: f64| {
        out = Some(match out { None => (l, r), Some((p, q)) => (p.min(l), q.max(r)) });
    };
    for c in [a, b] {
        let dy = y - c.y;
        if dy.abs() <= rho {
            let w = (rho * rho - dy * dy).sqrt();
            add(c.x - w, c.x + w);
        }
    }
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let len = dx.hypot(dy);
    if len > 1e-12 {
        let (ux, uy) = (dx / len, dy / len);
        // 0 <= (x - a.x) ux + (y - a.y) uy <= len  and  |(x - a.x) uy - (y - a.y) ux| <= rho
        let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
        let mut lin = |k: f64, c: f64, l: f64, u: f64| {
            // l <= k (x - a.x) + c <= u
            if k.abs() < 1e-12 {
                if c < l || c > u {
                    lo = f64::INFINITY;
                }
            } else {
                let (p, q) = ((l - c) / k, (u - c) / k);
                lo = lo.max(p.min(q));
                hi = hi.min(p.max(q));
            }
        };
        lin(ux, (y - a.y) * uy, 0.0, len);
        lin(uy, -(y - a.y) * ux, -rho, rho);
        if lo <= hi {
            add(a.x + lo, a.x + hi);
        }
    }
    out
}

impl Sdf {
    pub fn new(stock: &Region, r: f64, cells_per_d: f64, cons: bool) -> Result<Sdf, String> {
        let h = 2.0 * r / cells_per_d;
        let (lo, hi) = stock.bounds().ok_or("empty stock")?;
        // Off the stock's own coordinates, so an axis-aligned edge does not lie on a node line.
        let pad = (BAND + 1.37) * h;
        let (x0, y0) = (lo.x - pad, lo.y - pad);
        let nx = ((hi.x - x0 + pad) / h).ceil() as usize + 1;
        let ny = ((hi.y - y0 + pad) / h).ceil() as usize + 1;
        if (nx as f64) * (ny as f64) > (FLAG as f64 - 1.0) {
            return Err(format!("{nx} x {ny} nodes: too many"));
        }
        let clamp = (BAND * h) as f32;
        let mut s = Sdf { r, h, x0, y0, nx, ny, clamp, phi: vec![clamp; nx * ny], flag: Vec::new(), cons, log: Vec::new(), skip: std::env::var("SDF_NOSKIP").is_err(), bias: env_or("SDF_BIAS", BIAS as f64) as f32, step: env_or("SDF_STEP", STEP) };
        // The edges in pieces of at most 16 cells, so each piece's box is small.
        let mut pieces = Vec::new();
        for l in stock.loops() {
            let p = l.points();
            for i in 0..p.len() {
                let (a, b) = (p[i], p[(i + 1) % p.len()]);
                let n = ((b.x - a.x).hypot(b.y - a.y) / (16.0 * h)).ceil().max(1.0) as usize;
                for k in 0..n {
                    let at = |t: f64| Point2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
                    pieces.push((at(k as f64 / n as f64), at((k + 1) as f64 / n as f64)));
                }
            }
        }
        // Unsigned distance in the band about the edges.
        let c = clamp as f64;
        for &(a, b) in &pieces {
            let (i0, i1) = (s.ix_ceil(a.x.min(b.x) - c), s.ix_floor(a.x.max(b.x) + c));
            let (j0, j1) = (s.iy_ceil(a.y.min(b.y) - c), s.iy_floor(a.y.max(b.y) + c));
            for j in j0..=j1 {
                let y = y0 + j as f64 * h;
                for i in i0..=i1 {
                    let d = seg_dist(x0 + i as f64 * h, y, a, b) as f32;
                    let v = &mut s.phi[j * nx + i];
                    if d < *v {
                        *v = d;
                    }
                }
            }
        }
        // The sign, a scanline a row (the half-open rule of `Region::contains`).
        let mut xs: Vec<f64> = Vec::new();
        for j in 0..ny {
            let y = y0 + j as f64 * h;
            xs.clear();
            for l in stock.loops() {
                let p = l.points();
                for i in 0..p.len() {
                    let (a, b) = (p[i], p[(i + 1) % p.len()]);
                    if (a.y <= y) != (b.y <= y) {
                        xs.push(a.x + (y - a.y) * (b.x - a.x) / (b.y - a.y));
                    }
                }
            }
            xs.sort_by(f64::total_cmp);
            let mut k = 0;
            for i in 0..nx {
                let x = x0 + i as f64 * h;
                while k < xs.len() && xs[k] <= x {
                    k += 1;
                }
                if (xs.len() - k) % 2 == 0 {
                    s.phi[j * nx + i] = -s.phi[j * nx + i];
                }
            }
        }
        if cons {
            s.flag = vec![0u64; (nx * ny + 63) / 64];
            // A cell with a node in the stock...
            for j in 0..ny - 1 {
                for i in 0..nx - 1 {
                    let k = j * nx + i;
                    if s.phi[k] > 0.0 || s.phi[k + 1] > 0.0 || s.phi[k + nx] > 0.0 || s.phi[k + nx + 1] > 0.0 {
                        s.flag[k >> 6] |= 1 << (k & 63);
                    }
                }
            }
            // ... or one an edge crosses (its line splits the cell's corners, and the piece's box meets the cell).
            for &(a, b) in &pieces {
                let (i0, i1) = (s.ix_floor(a.x.min(b.x)), s.ix_floor(a.x.max(b.x)).min(nx - 2));
                let (j0, j1) = (s.iy_floor(a.y.min(b.y)), s.iy_floor(a.y.max(b.y)).min(ny - 2));
                for j in j0..=j1 {
                    for i in i0..=i1 {
                        let side = |ci: usize, cj: usize| (b.x - a.x) * (y0 + cj as f64 * h - a.y) - (b.y - a.y) * (x0 + ci as f64 * h - a.x);
                        let q = [side(i, j), side(i + 1, j), side(i, j + 1), side(i + 1, j + 1)];
                        if !(q.iter().all(|v| *v > 0.0) || q.iter().all(|v| *v < 0.0)) {
                            let k = j * nx + i;
                            s.flag[k >> 6] |= 1 << (k & 63);
                        }
                    }
                }
            }
        }
        Ok(s)
    }

    fn ix_ceil(&self, x: f64) -> usize {
        (((x - self.x0) / self.h).ceil().max(0.0) as usize).min(self.nx - 1)
    }
    fn ix_floor(&self, x: f64) -> usize {
        (((x - self.x0) / self.h).floor().max(0.0) as usize).min(self.nx - 1)
    }
    fn iy_ceil(&self, y: f64) -> usize {
        (((y - self.y0) / self.h).ceil().max(0.0) as usize).min(self.ny - 1)
    }
    fn iy_floor(&self, y: f64) -> usize {
        (((y - self.y0) / self.h).floor().max(0.0) as usize).min(self.ny - 1)
    }
    /// The nodes of row `j` inside the capsule of radius `rho` (first, last), if any.
    fn nodes(&self, a: Point2, b: Point2, rho: f64, j: usize) -> Option<(usize, usize)> {
        if rho <= 0.0 {
            return None;
        }
        let (xl, xr) = capsule_span(a, b, rho, self.y0 + j as f64 * self.h)?;
        let (fl, fr) = ((xl - self.x0) / self.h, (xr - self.x0) / self.h);
        if fr < 0.0 || fl > (self.nx - 1) as f64 {
            return None;
        }
        let (i0, i1) = (fl.ceil().max(0.0) as usize, (fr.floor() as usize).min(self.nx - 1));
        (i0 <= i1).then_some((i0, i1))
    }

    /// (is stock, interpolated phi) at a point.
    #[inline]
    fn at(&self, x: f64, y: f64) -> (bool, f32) {
        let (fx, fy) = ((x - self.x0) / self.h, (y - self.y0) / self.h);
        if !(fx >= 0.0 && fy >= 0.0 && fx < (self.nx - 1) as f64 && fy < (self.ny - 1) as f64) {
            return (false, -self.clamp);
        }
        let (i, j) = (fx as usize, fy as usize);
        let (tx, ty) = ((fx - i as f64) as f32, (fy - j as f64) as f32);
        let k = j * self.nx + i;
        let (v00, v10, v01, v11) = (self.phi[k], self.phi[k + 1], self.phi[k + self.nx], self.phi[k + self.nx + 1]);
        let v = (v00 * (1.0 - tx) + v10 * tx) * (1.0 - ty) + (v01 * (1.0 - tx) + v11 * tx) * ty;
        if !self.cons {
            return (v > 0.0, v);
        }
        if self.flag[k >> 6] >> (k & 63) & 1 == 0 {
            return (false, v);
        }
        let h = self.h as f32;
        let mx = v00.max(v10).max(v01).max(v11);
        if mx <= 0.0 {
            return (true, v);
        }
        let mn = v00.min(v10).min(v01).min(v11);
        if mn > 0.0 {
            return (true, v);
        }
        let (gx, gy) = (0.5 * (v10 - v00 + v11 - v01), 0.5 * (v01 - v00 + v11 - v10));
        if gx * gx + gy * gy < GRAD_MIN * GRAD_MIN * h * h {
            return (true, v);
        }
        (v > -self.bias * h, v)
    }

    fn set(&mut self, k: usize, v: f32) {
        self.log.push((k as u32, self.phi[k].to_bits()));
        self.phi[k] = v;
    }

    /// `sdfc`: clear the bits of the cells i0..=i1 of row j.
    fn clear_cells(&mut self, j: usize, i0: usize, i1: usize) {
        let (k0, k1) = (j * self.nx + i0, j * self.nx + i1);
        for w in (k0 >> 6)..=(k1 >> 6) {
            let lo = if w == k0 >> 6 { k0 & 63 } else { 0 };
            let hi = if w == k1 >> 6 { k1 & 63 } else { 63 };
            let mask = (u64::MAX >> (63 - hi)) & (u64::MAX << lo);
            let old = self.flag[w];
            if old & mask != 0 {
                self.log.push((FLAG | w as u32, old as u32));
                self.log.push((FLAG | w as u32, (old >> 32) as u32));
                self.flag[w] = old & !mask;
            }
        }
    }
}

impl Stock for Sdf {
    fn name(&self) -> String {
        format!("{} h {:.4} mm", if self.cons { "sdfc (distance field + may-stand bit)" } else { "sdf (distance field)" }, self.h)
    }

    fn load(&self, c: Point2, u: Point2) -> f64 {
        let r = self.r;
        let dt = self.step * self.h / r;
        let (sd, cd) = dt.sin_cos();
        let half = std::f64::consts::FRAC_PI_2;
        // The rim point at angle t from the heading: c + r (cos t u + sin t n), n = (-u.y, u.x); l = r sin t.
        let pt = |s: f64, co: f64| (c.x + r * (co * u.x - s * u.y), c.y + r * (co * u.y + s * u.x));
        let (mut t, mut s, mut co) = (-half, -1.0f64, 0.0f64);
        let (px, py) = pt(s, co);
        let (mut inside, mut v) = self.at(px, py);
        let mut from = s;
        let mut sum = 0.0;
        while t < half {
            // Far from any boundary the field itself says how far the next one is.
            let far = (v.abs() as f64 - self.h) / r;
            let (t2, s2, c2) = if self.skip && far > dt {
                let t2 = (t + far).min(half);
                (t2, t2.sin(), t2.cos())
            } else if t + dt >= half {
                (half, 1.0, 0.0)
            } else {
                (t + dt, s * cd + co * sd, co * cd - s * sd)
            };
            let (px, py) = pt(s2, c2);
            let (in2, v2) = self.at(px, py);
            if in2 != inside {
                // Bisect the change between t and t2.
                let (mut lo, mut hi) = (t, t2);
                for _ in 0..12 {
                    let m = 0.5 * (lo + hi);
                    let (px, py) = pt(m.sin(), m.cos());
                    if self.at(px, py).0 == inside { lo = m } else { hi = m }
                }
                let sm = (0.5 * (lo + hi)).sin();
                if inside { sum += sm - from } else { from = sm }
            }
            (t, s, co, inside, v) = (t2, s2, c2, in2, v2);
        }
        if inside {
            sum += 1.0 - from;
        }
        0.5 * sum
    }

    fn cut(&mut self, a: Point2, b: Point2) {
        let (r, c, nx) = (self.r, self.clamp as f64, self.nx);
        let big = r + c;
        let (j0, j1) = (self.iy_ceil(a.y.min(b.y) - big), self.iy_floor(a.y.max(b.y) + big));
        let mut last: Option<(usize, usize)> = None;
        for j in j0..=j1 {
            let y = self.y0 + j as f64 * self.h;
            if let Some((o0, o1)) = self.nodes(a, b, big, j) {
                // Deep inside the capsule: the clamp, no distance needed.
                let (n0, n1) = match self.nodes(a, b, r - c, j) { Some((n0, n1)) => (n0, n1 + 1), None => (o1 + 1, o1 + 1) };
                for i in n0..n1 {
                    if self.phi[j * nx + i] > -self.clamp {
                        self.set(j * nx + i, -self.clamp);
                    }
                }
                for i in (o0..n0.min(o1 + 1)).chain(n1..=o1) {
                    let v = ((seg_dist(self.x0 + i as f64 * self.h, y, a, b) - r) as f32).max(-self.clamp);
                    if v < self.phi[j * nx + i] {
                        self.set(j * nx + i, v);
                    }
                }
            }
            if self.cons {
                // A cell whose four nodes one capsule holds is empty for good.
                let now = self.nodes(a, b, r, j);
                if let (Some((p0, p1)), Some((q0, q1))) = (last, now) {
                    let (i0, i1) = (p0.max(q0), p1.min(q1));
                    if i1 > i0 {
                        self.clear_cells(j - 1, i0, i1 - 1);
                    }
                }
                last = now;
            }
        }
    }

    fn mark(&mut self) -> usize {
        self.log.len()
    }
    fn undo(&mut self, mark: usize) {
        while self.log.len() > mark {
            let Some((k, v)) = self.log.pop() else { break };
            if k & FLAG != 0 {
                let Some((_, lo)) = self.log.pop() else { break };
                self.flag[(k & !FLAG) as usize] = (v as u64) << 32 | lo as u64;
            } else {
                self.phi[k as usize] = f32::from_bits(v);
            }
        }
    }
    fn keep(&mut self) {
        self.log.clear();
        self.log.shrink_to(1 << 16);
    }

    fn clear(&self, a: Point2, b: Point2, rad: f64) -> bool {
        // A node in the stock whose free distance phi reaches into the capsule: stock stands in it.
        // (A node on a wall the capsule only grazes has phi = its distance from the capsule: the hair is for that.)
        let tol = 0.02 * self.h;
        let (j0, j1) = (self.iy_ceil(a.y.min(b.y) - rad - self.h), self.iy_floor(a.y.max(b.y) + rad + self.h));
        let mut last: Option<(usize, usize)> = None;
        for j in j0..=j1 {
            let y = self.y0 + j as f64 * self.h;
            if let Some((i0, i1)) = self.nodes(a, b, rad + self.h, j) {
                for i in i0..=i1 {
                    let v = self.phi[j * self.nx + i] as f64;
                    if v > tol && v > (seg_dist(self.x0 + i as f64 * self.h, y, a, b) - rad).max(0.0) + tol {
                        return false;
                    }
                }
            }
            if self.cons {
                // A cell wholly in the capsule that may hold stock no node sees.
                let now = self.nodes(a, b, rad, j);
                if let (Some((p0, p1)), Some((q0, q1))) = (last, now) {
                    for i in p0.max(q0)..p1.min(q1) {
                        let k = (j - 1) * self.nx + i;
                        if self.flag[k >> 6] >> (k & 63) & 1 == 1 {
                            return false;
                        }
                    }
                }
                last = now;
            }
        }
        true
    }

    fn area(&self) -> f64 {
        // Whole cells where all four nodes agree; a 4 x 4 count of the interpolant where they do not.
        let mut cells = 0.0;
        for j in 0..self.ny - 1 {
            for i in 0..self.nx - 1 {
                let k = j * self.nx + i;
                let v = [self.phi[k], self.phi[k + 1], self.phi[k + self.nx], self.phi[k + self.nx + 1]];
                if v.iter().all(|x| *x > 0.0) {
                    cells += 1.0;
                } else if v.iter().any(|x| *x > 0.0) {
                    let mut n = 0;
                    for q in 0..16 {
                        let (tx, ty) = (((q % 4) as f32 + 0.5) / 4.0, ((q / 4) as f32 + 0.5) / 4.0);
                        if (v[0] * (1.0 - tx) + v[1] * tx) * (1.0 - ty) + (v[2] * (1.0 - tx) + v[3] * tx) * ty > 0.0 {
                            n += 1;
                        }
                    }
                    cells += n as f64 / 16.0;
                }
            }
        }
        cells * self.h * self.h
    }

    fn bytes(&self) -> usize {
        self.phi.len() * 4 + self.flag.len() * 8 + self.log.len() * 8
    }
}

impl Sdf {
    /// Diagnostics: the cells that may hold stock though no node of theirs is in it.
    pub fn hidden_cells(&self) -> usize {
        let mut n = 0;
        if self.cons {
            for j in 0..self.ny - 1 {
                for i in 0..self.nx - 1 {
                    let k = j * self.nx + i;
                    if self.flag[k >> 6] >> (k & 63) & 1 == 1 && self.phi[k] <= 0.0 && self.phi[k + 1] <= 0.0 && self.phi[k + self.nx] <= 0.0 && self.phi[k + self.nx + 1] <= 0.0 {
                        n += 1;
                    }
                }
            }
        }
        n
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Stock;
    #[test]
    fn undo_and_clear() {
        for cons in [false, true] {
            let stock = Region::rect(0.0, -30.0, 80.0, 0.0).rotated(17.0);
            let mut m = Sdf::new(&stock, 5.0, 100.0, cons).unwrap();
            let p = |x: f64, y: f64| crate::geo::rot(Point2::new(x, y), 17.0);
            m.cut(p(-10.0, 3.5), p(40.0, 3.5));
            m.keep();
            let (phi, flag, area) = (m.phi.clone(), m.flag.clone(), m.area());
            let mark = m.mark();
            m.cut(p(40.0, 3.5), p(60.0, 2.0));
            let mark2 = m.mark();
            m.cut(p(60.0, 2.0), p(70.0, -5.0));
            assert!(m.area() < area - 10.0);
            m.undo(mark2);
            m.undo(mark);
            assert!(m.phi == phi && m.flag == flag && m.log.is_empty());
            // The path just cut is clear at the tool radius, and a hair more is not (stock 1.5 mm deep beside it).
            assert!(m.clear(p(0.0, 3.5), p(40.0, 3.5), 5.0));
            assert!(!m.clear(p(0.0, 3.5), p(40.0, 3.5), 5.05));
            assert!(!m.clear(p(20.0, -10.0), p(30.0, -10.0), 1.0));
            assert!(m.clear(p(20.0, 9.0), p(30.0, 9.0), 3.0));
        }
    }
}
