//! The stock of the steered planner: one bit per square cell, held only
//! over the stock's own bounds (off it there is none), one row of 64-bit
//! words after the other. The part is not in it: the planner keeps off the
//! part by exact geometry. An undo log takes cuts back without a copy of
//! the grid. The concept (the stock on a grid sized by the cut tolerance)
//! is the user's; the data structure is ours.

use crate::geo2d::{Point2, Region};


/// The finest cell, in tool diameters: finer buys nothing the overlap
/// reading needs and doubles the rows each step cuts.
const FINEST_PER_D: f64 = 1.0 / 1000.0;
/// The coarsest cell, in tool diameters: on it the overlap reads at most a
/// third of the margin between the full step and the limit too little
/// (`overlap_tests`); the planner's old stock has cells of D / 120.
const COARSEST_PER_D: f64 = 1.0 / 500.0;
/// Most cells held (a bit each: 64 MB); past it the cell grows.
const MAX_CELLS: f64 = 512e6;

/// The cell (mm) for a cut tolerance `tol` and a tool of diameter `d`.
pub(super) fn cell_for(tol: f64, d: f64) -> f64 {
    tol.clamp(FINEST_PER_D * d, COARSEST_PER_D * d)
}

pub(super) struct Grid {
    x0: f64,
    y0: f64,
    pub h: f64,
    nx: usize,
    ny: usize,
    /// Words a row.
    nw: usize,
    bits: Vec<u64>,
    /// The words changed, as they were: cuts are taken back from its end.
    log: Vec<(usize, u64)>,
    /// The row spans of one cut, kept between cuts so none allocates.
    spans: Vec<(usize, usize, usize)>,
}

impl Grid {
    /// The cells whose centres lie inside `stock`.
    pub fn new(stock: &Region, cell: f64) -> Result<Grid, String> {
        let Some((lo, hi)) = stock.bounds() else { return Err("there is no stock to steer in".into()) };
        let (w, t) = (hi.x - lo.x, hi.y - lo.y);
        if !(cell.is_finite() && cell > 0.0 && w.is_finite() && t.is_finite()) {
            return Err("the stock grid needs a finite stock and a cell above 0".into());
        }
        let mut h = cell;
        while (w / h + 2.0) * (t / h + 2.0) > MAX_CELLS {
            h *= 1.25;
        }
        let (nx, ny) = ((w / h).ceil() as usize + 2, (t / h).ceil() as usize + 2);
        let nw = nx.div_ceil(64);
        let mut g = Grid { x0: lo.x - h, y0: lo.y - h, h, nx, ny, nw, bits: vec![0; nw * ny], log: Vec::new(), spans: Vec::new() };
        let mut xs: Vec<f64> = Vec::new();
        for iy in 0..ny {
            let y = g.y0 + (iy as f64 + 0.5) * h;
            xs.clear();
            for l in stock.loops() {
                let pts = l.points();
                for (i, &a) in pts.iter().enumerate() {
                    let b = pts[(i + 1) % pts.len()];
                    if (a.y <= y) != (b.y <= y) {
                        xs.push(a.x + (y - a.y) * (b.x - a.x) / (b.y - a.y));
                    }
                }
            }
            xs.sort_by(f64::total_cmp);
            for p in xs.as_chunks::<2>().0 {
                if let Some((i0, i1)) = g.span(p[0], p[1]) {
                    for (w, m) in masks(i0, i1) {
                        g.bits[iy * nw + w] |= m;
                    }
                }
            }
        }
        Ok(g)
    }

    /// The cells of a row whose centres lie in `[xl, xr]`, clipped.
    fn span(&self, xl: f64, xr: f64) -> Option<(usize, usize)> {
        let i0 = ((xl - self.x0) / self.h - 0.5).ceil().max(0.0);
        let i1 = ((xr - self.x0) / self.h - 0.5).floor().min(self.nx as f64 - 1.0);
        (i0 <= i1).then_some((i0 as usize, i1 as usize))
    }

    /// The rows whose centres lie in `[yl, yr]`, clipped.
    fn rows(&self, yl: f64, yr: f64) -> std::ops::Range<usize> {
        let i0 = ((yl - self.y0) / self.h - 0.5).ceil().max(0.0);
        let i1 = ((yr - self.y0) / self.h - 0.5).floor().min(self.ny as f64 - 1.0);
        if i0 <= i1 { i0 as usize..i1 as usize + 1 } else { 0..0 }
    }

    /// Does stock stand at `p`?
    #[inline]
    pub fn at(&self, p: Point2) -> bool {
        let (fx, fy) = ((p.x - self.x0) / self.h, (p.y - self.y0) / self.h);
        if !(fx >= 0.0 && fy >= 0.0 && fx < self.nx as f64 && fy < self.ny as f64) {
            return false;
        }
        let (ix, iy) = (fx as usize, fy as usize);
        self.bits[iy * self.nw + ix / 64] >> (ix % 64) & 1 == 1
    }

    /// How many of the places `rim` (ahead, left; mm) stand in stock, the
    /// cutter at `c` heading along the unit `u`; given up (the count then over
    /// `over`) once more than `over` places are met, at the end of a run of 32.
    pub fn count_upto(&self, rim: &[(f64, f64)], c: Point2, u: Point2, over: usize) -> usize {
        let k = 1.0 / self.h;
        let (cx, cy) = ((c.x - self.x0) * k, (c.y - self.y0) * k);
        let (ux, uy) = (u.x * k, u.y * k);
        let (nx, ny) = (self.nx as u32, self.ny as u32);
        let last = self.bits.len().saturating_sub(1);
        let mut n = 0;
        for part in rim.chunks(32) {
            for &(a, l) in part {
                // A cast rounds toward zero: one is added first, so a place
                // just off the grid does not fall on its first row.
                let ix = (cx + a * ux - l * uy + 1.0) as i32 - 1;
                let iy = (cy + a * uy + l * ux + 1.0) as i32 - 1;
                let inside = (ix as u32) < nx && (iy as u32) < ny;
                let w = (iy as usize).wrapping_mul(self.nw).wrapping_add(ix as usize / 64).min(last);
                n += ((self.bits[w] >> (ix & 63)) & 1) as usize & inside as usize;
            }
            if n > over {
                break;
            }
        }
        n
    }

    /// The words (index, mask) of the capsule of radius `rad` about `a -> b`.
    fn capsule(&self, a: Point2, b: Point2, rad: f64) -> impl Iterator<Item = (usize, u64)> + use<> {
        let row = Capsule::new(a, b, rad);
        let finite = [a.x, a.y, b.x, b.y, rad].iter().all(|v| v.is_finite());
        let rows = if finite { self.rows(a.y.min(b.y) - rad, a.y.max(b.y) + rad) } else { 0..0 };
        let (x0, y0, h, nx, nw) = (self.x0, self.y0, self.h, self.nx, self.nw);
        rows.filter_map(move |iy| {
            let (xl, xr) = row.at(y0 + (iy as f64 + 0.5) * h)?;
            let i0 = ((xl - x0) / h - 0.5).ceil().max(0.0);
            let i1 = ((xr - x0) / h - 0.5).floor().min(nx as f64 - 1.0);
            (i0 <= i1).then_some((iy, i0 as usize, i1 as usize))
        })
        .flat_map(move |(iy, i0, i1)| masks(i0, i1).map(move |(w, m)| (iy * nw + w, m)))
    }

    /// Cut the capsule of radius `rad` about `a -> b`; the cells it cleared.
    pub fn cut(&mut self, a: Point2, b: Point2, rad: f64) -> usize {
        let mut n = 0;
        let finite = [a.x, a.y, b.x, b.y, rad].iter().all(|v| v.is_finite());
        let rows = if finite { self.rows(a.y.min(b.y) - rad, a.y.max(b.y) + rad) } else { 0..0 };
        let cap = Capsule::new(a, b, rad);
        let (x0, y0, h, nw) = (self.x0, self.y0, self.h, self.nw);
        let nxm = self.nx as i64 - 1;
        let mut spans = std::mem::take(&mut self.spans);
        for iy in rows {
            let Some((xl, xr)) = cap.at(y0 + (iy as f64 + 0.5) * h) else { continue };
            let (c0, c1) = ((xl - x0) / h - 0.5, (xr - x0) / h - 0.5);
            let i0 = if c0.is_nan() { 0 } else { ceil_i(c0).max(0) };
            let i1 = if c1.is_nan() { nxm } else { floor_i(c1).min(nxm) };
            if i0 > i1 {
                continue;
            }
            let (i0, i1) = (i0 as usize, i1 as usize);
            spans.push((iy * nw, i0, i1));
        }
        for &(base, i0, i1) in &spans {
            let (w0, w1) = (i0 / 64, i1 / 64);
            let (lo, hi) = (u64::MAX << (i0 % 64), u64::MAX >> (63 - i1 % 64));
            let Some(row) = self.bits.get_mut(base + w0..=base + w1) else { continue };
            let last = row.len() - 1;
            for (k, word) in row.iter_mut().enumerate() {
                let mut m = u64::MAX;
                if k == 0 {
                    m &= lo;
                }
                if k == last {
                    m &= hi;
                }
                let old = *word;
                let hit = old & m;
                if hit != 0 {
                    n += hit.count_ones() as usize;
                    self.log.push((base + w0 + k, old));
                    *word = old & !m;
                }
            }
        }
        spans.clear();
        self.spans = spans;
        n
    }

    /// Is the capsule of radius `rad` about `a -> b` clear of stock?
    pub fn clear(&self, a: Point2, b: Point2, rad: f64) -> bool {
        self.capsule(a, b, rad).all(|(i, m)| self.bits[i] & m == 0)
    }

    /// A place in the undo log.
    pub fn mark(&self) -> usize {
        self.log.len()
    }

    /// Take back every cut since `mark`.
    pub fn undo(&mut self, mark: usize) {
        while self.log.len() > mark {
            if let Some((i, old)) = self.log.pop() {
                self.bits[i] = old;
            }
        }
    }

    /// Keep every cut so far for good.
    pub fn keep(&mut self) {
        self.log.clear();
    }

    /// The cells standing.
    pub fn standing(&self) -> usize {
        self.bits.iter().map(|w| w.count_ones() as usize).sum()
    }

    /// The cells standing per square of `k` by `k` cells, with `pad`
    /// squares more round the grid: (the lower corner of square (0, 0),
    /// squares across, squares up, the counts row after row).
    pub fn squares(&self, k: usize, pad: usize) -> (Point2, usize, usize, Vec<u32>) {
        let k = k.max(1);
        let (cx, cy) = (self.nx.div_ceil(k), self.ny.div_ceil(k));
        let (sx, sy) = (cx + 2 * pad, cy + 2 * pad);
        let mut n = vec![0u32; sx * sy];
        for (iy, row) in self.bits.chunks(self.nw.max(1)).enumerate() {
            if row.iter().all(|&w| w == 0) {
                continue;
            }
            let base = (iy / k + pad) * sx + pad;
            for jx in 0..cx {
                let (i0, i1) = (jx * k, ((jx + 1) * k - 1).min(self.nx.saturating_sub(1)));
                let c: u32 = masks(i0, i1).map(|(w, m)| row.get(w).map_or(0, |b| (b & m).count_ones())).sum();
                if let Some(o) = n.get_mut(base + jx) {
                    *o += c;
                }
            }
        }
        let side = k as f64 * self.h;
        (Point2::new(self.x0 - pad as f64 * side, self.y0 - pad as f64 * side), sx, sy, n)
    }
}

/// `x.ceil()` as an integer (saturating): a truncation and a compare.
#[inline(always)]
fn ceil_i(x: f64) -> i64 {
    let t = x as i64;
    t + ((t as f64) < x) as i64
}

/// `x.floor()` as an integer (saturating).
#[inline(always)]
fn floor_i(x: f64) -> i64 {
    let t = x as i64;
    t - ((t as f64) > x) as i64
}

/// The words of a row that hold the cells `i0..=i1`, each with its mask.
fn masks(i0: usize, i1: usize) -> impl Iterator<Item = (usize, u64)> {
    (i0 / 64..=i1 / 64).map(move |w| {
        let lo = if w == i0 / 64 { i0 % 64 } else { 0 };
        let hi = if w == i1 / 64 { i1 % 64 } else { 63 };
        (w, (u64::MAX << lo) & (u64::MAX >> (63 - hi)))
    })
}

/// The row intervals of one capsule, with what does not depend on the row
/// worked out once; each interval is bit for bit that of `capsule_row`.
struct Capsule {
    a: Point2,
    b: Point2,
    r: f64,
    rr: f64,
    band: bool,
    ux: f64,
    uy: f64,
    nx: f64,
    ny: f64,
    len: f64,
    ax_ux: f64,
    ax_nx: f64,
}

impl Capsule {
    fn new(a: Point2, b: Point2, r: f64) -> Capsule {
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let len = dx.hypot(dy);
        let (ux, uy) = (dx / len, dy / len);
        let (nx, ny) = (-uy, ux);
        Capsule { a, b, r, rr: r * r, band: len > 1e-12, ux, uy, nx, ny, len, ax_ux: a.x * ux, ax_nx: a.x * nx }
    }

    #[inline]
    fn at(&self, y: f64) -> Option<(f64, f64)> {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for c in [self.a, self.b] {
            let dy = y - c.y;
            let s = self.rr - dy * dy;
            if s >= 0.0 {
                let w = s.sqrt();
                lo = lo.min(c.x - w);
                hi = hi.max(c.x + w);
            }
        }
        if self.band {
            let mut t0 = f64::NEG_INFINITY;
            let mut t1 = f64::INFINITY;
            let ya = y - self.a.y;
            for (k, c, lo_b, hi_b) in [(self.ux, ya * self.uy - self.ax_ux, 0.0, self.len), (self.nx, ya * self.ny - self.ax_nx, -self.r, self.r)] {
                if k.abs() < 1e-15 {
                    if c < lo_b || c > hi_b {
                        t0 = f64::INFINITY;
                    }
                    continue;
                }
                let (x0, x1) = ((lo_b - c) / k, (hi_b - c) / k);
                t0 = t0.max(x0.min(x1));
                t1 = t1.min(x0.max(x1));
            }
            if t0 <= t1 {
                lo = lo.min(t0);
                hi = hi.max(t1);
            }
        }
        (lo <= hi).then_some((lo, hi))
    }
}

