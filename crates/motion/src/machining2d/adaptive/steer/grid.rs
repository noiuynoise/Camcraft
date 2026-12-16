//! The stock of the steered planner: two bits per square cell, held only
//! over the stock's own bounds (off it there is none), each layer one row
//! of 64-bit words after the other. The centre layer holds a cell while its
//! centre is uncut: starts, fronts, links and the rest read it. The safe
//! layer holds a cell while any stock may stand in it (set where the stock
//! touches the cell, cleared only where one cut covers all of the cell's
//! stock): the load is read on it, so a film thinner than a cell is never
//! read as air. The part is not in it: the planner keeps off the part by
//! exact geometry. An undo log takes cuts back without a copy of the grid. Ours: a bit grid
//! with an undo log is a textbook structure; the cell rules follow the
//! user's concept (2D Adaptive ledger, DM, 2026-12-14).
//! The concept (the stock on a grid sized by the cut tolerance) is the
//! user's; the data structure and the safe layer (an outer rasterisation,
//! as in conservative rasterisation, Hasselgren et al., GPU Gems 2, ch. 42)
//! are ours.

use std::collections::HashMap;

use crate::geo2d::{Point2, Region};

use super::overlap::Cutter;
use super::stock::{Squares, Stock};

/// The finest cell, in tool diameters: finer buys nothing the overlap
/// reading needs and doubles the rows each step cuts.
const FINEST_PER_D: f64 = 1.0 / 1000.0;
/// The coarsest cell, in tool diameters: on it the overlap reads never too
/// little and at most three quarters of the margin between the full step
/// and the limit too much (`overlap_tests`); the planner's old stock has
/// cells of D / 120.
const COARSEST_PER_D: f64 = 1.0 / 500.0;
/// Most cells held (two bits each: 128 MB); past it the grid is refused.
const MAX_CELLS: f64 = 512e6;
/// On the stock's own edge the safe layer takes a cell's stock as cut when
/// the cut comes this close (mm) to all of it: the steering keeps
/// `path::INSET` (3 um) inside the legal centres and a chord cuts inside its
/// arc, so a film that thin stands along the part by design and is not read.
pub(super) const EDGE_TOL: f64 = 0.005;

/// The cell (mm) for a cut tolerance `tol` and a tool of diameter `d`.
pub(super) fn cell_for(tol: f64, d: f64) -> f64 {
    tol.clamp(FINEST_PER_D * d, COARSEST_PER_D * d)
}

pub(in crate::machining2d) struct Grid {
    x0: f64,
    y0: f64,
    pub h: f64,
    nx: usize,
    ny: usize,
    /// Words a row.
    nw: usize,
    /// Words a layer: the safe layer starts there.
    lay: usize,
    /// The centre layer, then the safe layer.
    bits: Vec<u64>,
    /// The cells the stock's edge crosses (centre layer's shape).
    edge: Vec<u64>,
    /// For each edge cell (`iy * nx + ix`), its points in `pts`: the
    /// corners of the cell's stock (the cell clipped to the stock).
    corners: HashMap<usize, (u32, u32)>,
    pts: Vec<Point2>,
    /// The words changed, as they were: cuts are taken back from its end.
    log: Vec<(usize, u64)>,
    /// The row spans of one cut, kept between cuts so none allocates.
    spans: Vec<(usize, usize, usize)>,
}

/// The sorted crossings of `stock`'s edges with the line at `y` (the
/// half-open rule of `Grid::new`'s rows).
fn crossings(stock: &Region, y: f64, xs: &mut Vec<f64>) {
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
}

impl Grid {
    /// The centre layer: the cells whose centres lie inside `stock`; the
    /// safe layer: those and every cell the stock's edge crosses.
    pub fn new(stock: &Region, cell: f64) -> Result<Grid, String> {
        Grid::new_upto(stock, cell, MAX_CELLS)
    }

    /// [`Grid::new`] holding up to `most` cells; past it `Err` names the cells
    /// the stock needs, the cell and the cap (the cell never grows by itself).
    pub fn new_upto(stock: &Region, cell: f64, most: f64) -> Result<Grid, String> {
        let Some((lo, hi)) = stock.bounds() else { return Err("there is no stock to steer in".into()) };
        let (w, t) = (hi.x - lo.x, hi.y - lo.y);
        if !(cell.is_finite() && cell > 0.0 && w.is_finite() && t.is_finite()) {
            return Err("the stock grid needs a finite stock and a cell above 0".into());
        }
        let h = cell;
        let needs = (w / h + 2.0) * (t / h + 2.0);
        if needs > most {
            return Err(format!(
                "steered: the stock needs {needs:.3e} cells at cell {cell:.4} mm, over the cap of {most:.3e}; use a larger cut tolerance or split the region"
            ));
        }
        let (nx, ny) = ((w / h).ceil() as usize + 2, (t / h).ceil() as usize + 2);
        let nw = nx.div_ceil(64);
        let lay = nw * ny;
        let mut g = Grid {
            x0: lo.x - h,
            y0: lo.y - h,
            h,
            nx,
            ny,
            nw,
            lay,
            bits: vec![0; 2 * lay],
            edge: vec![0; lay],
            corners: HashMap::new(),
            pts: Vec::new(),
            log: Vec::new(),
            spans: Vec::new(),
        };
        let mut xs: Vec<f64> = Vec::new();
        for iy in 0..ny {
            crossings(stock, g.y0 + (iy as f64 + 0.5) * h, &mut xs);
            for p in xs.as_chunks::<2>().0 {
                if let Some((i0, i1)) = g.span(p[0], p[1]) {
                    for (w, m) in masks(i0, i1) {
                        g.bits[iy * nw + w] |= m;
                    }
                }
            }
        }
        g.edges(stock);
        for i in 0..lay {
            g.bits[lay + i] = g.bits[i] | g.edge[i];
        }
        Ok(g)
    }

    /// Mark the cells the edges of `stock` cross, each with the corners of
    /// its stock: the stock's vertices in it, where the edges cross its
    /// sides, and its own corners that lie inside the stock.
    fn edges(&mut self, stock: &Region) {
        let (x0, y0, h) = (self.x0, self.y0, self.h);
        let (nx, ny) = (self.nx as i64, self.ny as i64);
        let cell_x = |x: f64| (((x - x0) / h).floor() as i64).clamp(0, nx - 1);
        let mut found: Vec<(usize, Point2)> = Vec::new();
        for l in stock.loops() {
            let pts = l.points();
            for (i, &a) in pts.iter().enumerate() {
                let b = pts[(i + 1) % pts.len()];
                let (ya, yb) = (a.y.min(b.y), a.y.max(b.y));
                let r0 = (((ya - y0) / h).floor() as i64).clamp(0, ny - 1);
                let r1 = (((yb - y0) / h).floor() as i64).clamp(0, ny - 1);
                for iy in r0..=r1 {
                    let (bl, bt) = (y0 + iy as f64 * h, y0 + (iy + 1) as f64 * h);
                    // The edge within the row's band.
                    let (p, q) = if (b.y - a.y).abs() < 1e-300 {
                        (a, b)
                    } else {
                        let at = |y: f64| {
                            let t = ((y - a.y) / (b.y - a.y)).clamp(0.0, 1.0);
                            Point2::new(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y))
                        };
                        (at(bl.max(ya)), at(bt.min(yb)))
                    };
                    let (p, q) = if p.x <= q.x { (p, q) } else { (q, p) };
                    let (c0, c1) = (cell_x(p.x), cell_x(q.x));
                    for ix in c0..=c1 {
                        // The edge within the cell: clipped to its sides.
                        let (cl, cr) = (x0 + ix as f64 * h, x0 + (ix + 1) as f64 * h);
                        let at = |x: f64| {
                            if (q.x - p.x).abs() < 1e-300 {
                                p
                            } else {
                                let t = ((x - p.x) / (q.x - p.x)).clamp(0.0, 1.0);
                                Point2::new(p.x + t * (q.x - p.x), p.y + t * (q.y - p.y))
                            }
                        };
                        let k = iy as usize * self.nx + ix as usize;
                        found.push((k, at(cl.max(p.x))));
                        found.push((k, at(cr.min(q.x))));
                    }
                }
            }
        }
        // The cells' own corners inside the stock, read off the crossings
        // of the row lines.
        let mut cells: Vec<usize> = found.iter().map(|f| f.0).collect();
        cells.sort_unstable();
        cells.dedup();
        let mut xs = Vec::new();
        for row in 0..=self.ny {
            let y = y0 + row as f64 * h;
            crossings(stock, y, &mut xs);
            let inside = |x: f64| xs.partition_point(|&v| v <= x) % 2 == 1;
            for iy in [row.wrapping_sub(1), row] {
                if iy >= self.ny {
                    continue;
                }
                let lo = iy * self.nx;
                let a = cells.partition_point(|&k| k < lo);
                let b = cells.partition_point(|&k| k < lo + self.nx);
                for &k in &cells[a..b] {
                    let ix = k - lo;
                    for cx in [x0 + ix as f64 * h, x0 + (ix + 1) as f64 * h] {
                        if inside(cx) {
                            found.push((k, Point2::new(cx, y)));
                        }
                    }
                }
            }
        }
        found.sort_by_key(|f| f.0);
        let mut i = 0;
        while i < found.len() {
            let k = found[i].0;
            let start = self.pts.len();
            while i < found.len() && found[i].0 == k {
                self.pts.push(found[i].1);
                i += 1;
            }
            let (iy, ix) = (k / self.nx, k % self.nx);
            self.edge[iy * self.nw + ix / 64] |= 1 << (ix % 64);
            self.corners.insert(k, (start as u32, (self.pts.len() - start) as u32));
        }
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

    /// Does stock stand at `p` (the centre layer)?
    #[inline]
    fn at_bit(&self, p: Point2) -> bool {
        let (fx, fy) = ((p.x - self.x0) / self.h, (p.y - self.y0) / self.h);
        if !(fx >= 0.0 && fy >= 0.0 && fx < self.nx as f64 && fy < self.ny as f64) {
            return false;
        }
        let (ix, iy) = (fx as usize, fy as usize);
        self.bits[iy * self.nw + ix / 64] >> (ix % 64) & 1 == 1
    }

    /// How many of the places `rim` (ahead, left; mm) stand in stock on
    /// the centre layer, the cutter at `c` heading along the unit `u`; given
    /// up (the count then over `over`) once more than `over` are met, at the
    /// end of a run of 32.
    ///
    /// With `ends` (one more than the samples), sample `k` is the run of
    /// places `ends[k]..=ends[k + 1]` along the rim and is met where any of
    /// them stands on the safe layer.
    fn count_upto(&self, rim: &[(f64, f64)], ends: &[u32], c: Point2, u: Point2, over: usize) -> usize {
        let k = 1.0 / self.h;
        let (cx, cy) = ((c.x - self.x0) * k, (c.y - self.y0) * k);
        let (ux, uy) = (u.x * k, u.y * k);
        let (nx, ny) = (self.nx as u32, self.ny as u32);
        let base = if ends.is_empty() { 0 } else { self.lay };
        let last = self.lay.saturating_sub(1);
        let layer = self.bits.get(base..).unwrap_or(&[]);
        let hit = |(a, l): (f64, f64)| {
            // A cast rounds toward zero: one is added first, so a place
            // just off the grid does not fall on its first row.
            let ix = (cx + a * ux - l * uy + 1.0) as i32 - 1;
            let iy = (cy + a * uy + l * ux + 1.0) as i32 - 1;
            let inside = (ix as u32) < nx && (iy as u32) < ny;
            let w = (iy as usize).wrapping_mul(self.nw).wrapping_add(ix as usize / 64).min(last);
            layer.get(w).map_or(0, |b| ((b >> (ix & 63)) & 1) as usize & inside as usize)
        };
        let mut n = 0;
        if ends.is_empty() {
            for part in rim.chunks(32) {
                for &q in part {
                    n += hit(q);
                }
                if n > over {
                    break;
                }
            }
            return n;
        }
        // The places' hits as bits, a block at a time (a tight loop), then
        // the samples that end in it; given up at a block's end.
        let mut buf = [0u64; 64];
        if rim.len() > 64 * buf.len() {
            let mut prev = rim.first().map_or(0, |&q| hit(q));
            for w in ends.windows(2) {
                let mut any = prev;
                for &q in rim.get(w[0] as usize + 1..=w[1] as usize).unwrap_or(&[]) {
                    prev = hit(q);
                    any |= prev;
                }
                n += any;
            }
            return n;
        }
        let mut s = 0;
        for (bi, block) in rim.chunks(BLOCK).enumerate() {
            let first = bi * BLOCK;
            for (j, &q) in block.iter().enumerate() {
                let i = first + j;
                buf[i / 64] |= (hit(q) as u64) << (i % 64);
            }
            let done = first + block.len();
            while let Some(&[a, b]) = ends.get(s..s + 2).and_then(|w| w.as_array::<2>()) {
                if b as usize >= done {
                    break;
                }
                n += any_in(&buf, a as usize, b as usize) as usize;
                s += 1;
            }
            if n > over {
                return n;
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

    /// Cut the capsule of radius `rad` about `a -> b`; the cells it cleared
    /// on the centre layer. The safe layer loses only the cells whose stock
    /// the capsule covers whole.
    pub fn cut_cells(&mut self, a: Point2, b: Point2, rad: f64) -> usize {
        let finite = [a.x, a.y, b.x, b.y, rad].iter().all(|v| v.is_finite());
        if !finite {
            return 0;
        }
        let cap = Capsule::new(a, b, rad);
        let (x0, y0, h, nw, lay) = (self.x0, self.y0, self.h, self.nw, self.lay);
        let nxm = self.nx as i64 - 1;
        let mut spans = std::mem::take(&mut self.spans);
        for iy in self.rows(a.y.min(b.y) - rad, a.y.max(b.y) + rad) {
            let Some((xl, xr)) = cap.at(y0 + (iy as f64 + 0.5) * h) else { continue };
            let (c0, c1) = ((xl - x0) / h - 0.5, (xr - x0) / h - 0.5);
            let i0 = if c0.is_nan() { 0 } else { ceil_i(c0).max(0) };
            let i1 = if c1.is_nan() { nxm } else { floor_i(c1).min(nxm) };
            if i0 <= i1 {
                spans.push((iy * nw, i0 as usize, i1 as usize));
            }
        }
        let n = self.clear_spans(&spans);
        spans.clear();
        // The safe layer: a cell is covered whole where its four corners
        // are (the capsule is convex), so where its sides lie within the
        // capsule's row at the band's bottom and its top.
        let (ylo, yhi) = (a.y.min(b.y) - rad, a.y.max(b.y) + rad);
        let r0 = floor_i((ylo - y0) / h).max(0);
        let r1 = floor_i((yhi - y0) / h).min(self.ny as i64 - 1);
        let mut part: Vec<(usize, usize)> = Vec::new();
        let mut below = cap.at(y0 + r0 as f64 * h);
        for iy in r0..=r1 {
            let (bl, bt) = (y0 + iy as f64 * h, y0 + (iy + 1) as f64 * h);
            let above = cap.at(bt);
            let iy = iy as usize;
            let (mut i0, mut i1) = (1i64, 0i64);
            if let (Some(p), Some(q)) = (below, above) {
                i0 = ceil_i((p.0.max(q.0) - x0) / h).max(0);
                i1 = (floor_i((p.1.min(q.1) - x0) / h) - 1).min(nxm);
                if i0 <= i1 {
                    spans.push((lay + iy * nw, i0 as usize, i1 as usize));
                }
            }
            // Cells the capsule only touches: an edge cell goes where the
            // capsule holds its stock's corners. Its widest in the band is
            // at a side or at the band's end centre.
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            let inner = [a.y, b.y].into_iter().filter(|&y| bl < y && y < bt).map(|y| cap.at(y));
            for (l, r) in [below, above].into_iter().chain(inner).flatten() {
                (lo, hi) = (lo.min(l), hi.max(r));
            }
            below = above;
            if lo > hi {
                continue;
            }
            let j0 = floor_i((lo - x0) / h).max(0);
            let j1 = floor_i((hi - x0) / h).min(nxm);
            let (k0, k1) = if i0 <= i1 { (i0.max(j0), i1.min(j1)) } else { (j1 + 1, j1) };
            for (c0, c1) in [(j0, k0.min(j1 + 1) - 1), ((k1 + 1).max(j0), j1)] {
                if c0 > c1 {
                    continue;
                }
                for (w, m) in masks(c0 as usize, c1 as usize) {
                    let w = iy * nw + w;
                    let mut set = self.bits[lay + w] & self.edge[w] & m;
                    while set != 0 {
                        let j = (w - iy * nw) * 64 + set.trailing_zeros() as usize;
                        part.push((iy * self.nx + j, lay + w));
                        set &= set - 1;
                    }
                }
            }
        }
        self.clear_spans(&spans);
        spans.clear();
        self.spans = spans;
        let lim = rad + EDGE_TOL;
        for (k, w) in part {
            let Some(&(s, len)) = self.corners.get(&k) else { continue };
            let pts = self.pts.get(s as usize..(s + len) as usize).unwrap_or(&[]);
            if pts.iter().all(|&p| seg_dist(p, a, b) <= lim) {
                let old = self.bits[w];
                self.log.push((w, old));
                self.bits[w] = old & !(1u64 << ((k % self.nx) % 64));
            }
        }
        n
    }

    /// Clear the cells of `spans` (word base, first cell, last cell); the
    /// cells cleared.
    fn clear_spans(&mut self, spans: &[(usize, usize, usize)]) -> usize {
        let mut n = 0;
        for &(base, i0, i1) in spans {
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
        n
    }

    /// The cells standing per square of `k` by `k` cells, with `pad`
    /// squares more round the grid: (the lower corner of square (0, 0),
    /// squares across, squares up, the counts row after row).
    fn squares_of(&self, k: usize, pad: usize) -> (Point2, usize, usize, Vec<u32>) {
        let k = k.max(1);
        let (cx, cy) = (self.nx.div_ceil(k), self.ny.div_ceil(k));
        let (sx, sy) = (cx + 2 * pad, cy + 2 * pad);
        let mut n = vec![0u32; sx * sy];
        for (iy, row) in self.bits[..self.lay].chunks(self.nw.max(1)).enumerate() {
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

impl Grid {
    /// The cells a side of the squares about `side` mm across.
    fn square_cells(&self, side: f64) -> usize {
        ((side / self.h).round() as usize).max(1)
    }

    /// The cells standing on the centre layer.
    fn standing_cells(&self) -> usize {
        self.bits.iter().take(self.lay).map(|w| w.count_ones() as usize).sum()
    }
}

impl Stock for Grid {
    fn cell(&self) -> f64 {
        self.h
    }

    /// A cell: a cell whose centre a cut missed may stand at its edge.
    fn margin(&self) -> f64 {
        self.h
    }

    /// A cell: the safe layer is read whole at that pitch.
    fn pitch(&self) -> f64 {
        self.h
    }

    #[inline]
    fn at(&self, p: Point2) -> bool {
        self.at_bit(p)
    }

    #[inline]
    fn load_upto(&self, cutter: &Cutter, c: Point2, u: Point2, most: f64) -> f64 {
        let (rim, ends) = cutter.places();
        let n = cutter.samples() as f64;
        // The most places that may be met: `hit as f64 > most * n` is the
        // same test as `hit > over` (a NaN `most` never gives up).
        let m = most * n;
        let over = if m < 0.0 { 0 } else if m < usize::MAX as f64 { m.floor() as usize } else { usize::MAX };
        let hit = self.count_upto(rim, ends, c, u, over);
        hit as f64 / n
    }

    fn cut(&mut self, a: Point2, b: Point2, rad: f64) -> f64 {
        let n = self.cut_cells(a, b, rad) as f64;
        n * self.h * self.h
    }

    fn clear(&self, a: Point2, b: Point2, rad: f64) -> bool {
        self.capsule(a, b, rad).all(|(i, m)| self.bits[i] & m == 0)
    }

    fn mark(&self) -> usize {
        self.log.len()
    }

    fn undo(&mut self, mark: usize) {
        while self.log.len() > mark {
            if let Some((i, old)) = self.log.pop() {
                self.bits[i] = old;
            }
        }
    }

    fn keep(&mut self) {
        self.log.clear();
    }

    fn standing(&self) -> usize {
        self.standing_cells()
    }

    /// The cells standing on the safe layer: any stock may stand in them.
    fn standing_safe(&self) -> usize {
        self.bits.iter().skip(self.lay).map(|w| w.count_ones() as usize).sum()
    }

    fn square(&self, side: f64) -> f64 {
        self.square_cells(side) as f64 * self.h
    }

    fn squares(&self, side: f64, pad: usize) -> Squares {
        let k = self.square_cells(side);
        let (o, sx, sy, counts) = self.squares_of(k, pad);
        let full = u32::try_from(k.saturating_mul(k)).unwrap_or(u32::MAX);
        Squares { o, side: k as f64 * self.h, sx, sy, counts, full }
    }

    fn bytes(&self) -> usize {
        use std::mem::size_of;
        (self.bits.capacity() + self.edge.capacity()) * size_of::<u64>()
            + self.log.capacity() * size_of::<(usize, u64)>()
            + self.spans.capacity() * size_of::<(usize, usize, usize)>()
            + self.pts.capacity() * size_of::<Point2>()
            + self.corners.capacity() * (size_of::<usize>() + size_of::<(u32, u32)>())
    }
}

/// The places of the rim read before the samples ending in them are told.
const BLOCK: usize = 256;

/// Is any of the bits `a..=b` of `buf` set?
#[inline]
fn any_in(buf: &[u64], a: usize, b: usize) -> bool {
    let (wa, wb) = (a / 64, b / 64);
    let lo = u64::MAX << (a % 64);
    let hi = u64::MAX >> (63 - b % 64);
    if wa == wb {
        return buf.get(wa).is_some_and(|&w| w & lo & hi != 0);
    }
    buf.get(wa).is_some_and(|&w| w & lo != 0) || buf.get(wa + 1..wb).is_some_and(|m| m.iter().any(|&w| w != 0)) || buf.get(wb).is_some_and(|&w| w & hi != 0)
}

/// The distance from `p` to the segment `a -> b`.
fn seg_dist(p: Point2, a: Point2, b: Point2) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let ll = dx * dx + dy * dy;
    let t = if ll > 0.0 { (((p.x - a.x) * dx + (p.y - a.y) * dy) / ll).clamp(0.0, 1.0) } else { 0.0 };
    (p.x - a.x - t * dx).hypot(p.y - a.y - t * dy)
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

