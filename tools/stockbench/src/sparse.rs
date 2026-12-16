//! `sparse`: the shipped two-layer bit grid (src/dense), same cells, same rules,
//! stored on two levels. The coarse level holds one `u32` per block of 64 x 64
//! cells: EMPTY (no bit on either layer), FULL (every cell set on both layers,
//! no edge cell inside) or the index of a `Slot` (64 words of the centre layer,
//! 64 of the safe layer). Slots exist only along the stock's outline and along
//! the cut front; a cut turns the FULL blocks it touches into slots and slots
//! whose last bit clears into EMPTY.
//!
//! The row arithmetic of a cut (`Capsule`), the edge-cell rule and the rim
//! places of a read are copied from src/dense/{grid,overlap}.rs so every bit is
//! decided by the same floating-point expressions; only where the bits live and
//! which rows / rim places are *skipped* differs (a skipped row or place is one
//! whose answer the coarse level already gives).
use crate::geo::{Point2, Region};
use crate::Stock;

/// Cells a block side. Fixed: one `u64` is one block row.
const B: usize = 64;
const EMPTY: u32 = 0;
const FULL: u32 = 1;
/// A block state `s >= SLOT0` is slot `s`.
const SLOT0: u32 = 2;
const NONE: u32 = u32::MAX;
/// As src/dense/grid.rs.
const EDGE_TOL: f64 = 0.005;
/// As src/dense/overlap.rs.
const RIM_GAP: f64 = 1.0;

/// The bitmaps of one mixed block.
struct Slot {
    /// Words 0..64: the centre layer's rows; 64..128: the safe layer's.
    bits: [u64; 2 * B],
    /// Bit j: row j has a bit set on either layer.
    rows: u64,
    /// Bits set on both layers together.
    live: u32,
    /// This block's `EdgeBlock`, or NONE.
    edge: u32,
}

/// The edge cells of one block (static after the build) and where their corner points are.
struct EdgeBlock {
    bits: [u64; B],
    /// Edge cells of the block before row j.
    rowstart: [u16; B],
    /// The block's first cell in `offs`.
    base: u32,
}

pub struct Sparse {
    x0: f64,
    y0: f64,
    h: f64,
    nx: usize,
    ny: usize,
    /// Blocks across and up.
    nbx: usize,
    nby: usize,
    st: Vec<u32>,
    slots: Vec<Slot>,
    free: Vec<u32>,
    /// Slots whose block went EMPTY since the last `keep`: an undo may want them back.
    dead: Vec<u32>,
    edges: Vec<EdgeBlock>,
    /// Edge cell n's corner points are `pts[offs[n]..offs[n + 1]]`.
    offs: Vec<u32>,
    pts: Vec<Point2>,
    /// (slot, word, old word), or (NONE, block, old state).
    log: Vec<(u32, u32, u64)>,
    /// Centre-layer cells standing.
    standing: u64,
    r: f64,
    /// The rim places and samples of `overlap::Cutter::new`.
    rim: Vec<(f64, f64)>,
    ends: Vec<u32>,
    /// For a place p, the last j with `ends[j] <= p`.
    cnt: Vec<u32>,
    /// Scratch of one cut.
    part: Vec<(u32, u8, u8)>,
    /// BENCH counters: rows visited by cuts, cuts, rim places worked out, reads.
    n_rows: std::cell::Cell<u64>,
    n_cuts: std::cell::Cell<u64>,
    n_places: std::cell::Cell<u64>,
    n_reads: std::cell::Cell<u64>,
}

impl Sparse {
    pub fn new(stock: &Region, r: f64, cells_per_d: f64) -> Result<Sparse, String> {
        let cell = 2.0 * r / cells_per_d;
        let Some((lo, hi)) = stock.bounds() else { return Err("there is no stock to steer in".into()) };
        let (w, t) = (hi.x - lo.x, hi.y - lo.y);
        if !(cell.is_finite() && cell > 0.0 && w.is_finite() && t.is_finite()) {
            return Err("the stock grid needs a finite stock and a cell above 0".into());
        }
        let h = cell;
        let (nx, ny) = ((w / h).ceil() as usize + 2, (t / h).ceil() as usize + 2);
        let (nbx, nby) = (nx.div_ceil(B), ny.div_ceil(B));
        // The limits of this layout: block ids and cell columns are 32-bit.
        if nbx as f64 * nby as f64 > 4.0e9 || nx > i32::MAX as usize / 2 || ny > i32::MAX as usize / 2 {
            return Err(format!("sparse: {nbx} x {nby} blocks is over the 4e9 block cap"));
        }
        let mut g = Sparse {
            x0: lo.x - h,
            y0: lo.y - h,
            h,
            nx,
            ny,
            nbx,
            nby,
            st: vec![EMPTY; nbx * nby],
            slots: Vec::new(),
            free: Vec::new(),
            dead: Vec::new(),
            edges: Vec::new(),
            offs: vec![0],
            pts: Vec::new(),
            log: Vec::new(),
            standing: 0,
            r,
            rim: Vec::new(),
            ends: Vec::new(),
            cnt: Vec::new(),
            part: Vec::new(),
            n_rows: Default::default(),
            n_cuts: Default::default(),
            n_places: Default::default(),
            n_reads: Default::default(),
        };
        g.alloc(0);
        g.alloc(u64::MAX);
        g.cutter(r);
        let eblk = g.build_edges(stock);
        g.build_blocks(stock, &eblk);
        Ok(g)
    }

    /// `overlap::Cutter::new`, verbatim, plus `cnt`.
    fn cutter(&mut self, r: f64) {
        let h = self.h;
        let n = (4.0 * r / h).ceil().max(8.0) as usize;
        let gap = RIM_GAP * h;
        let at = |l: f64| ((r * r - l * l).max(0.0).sqrt(), l);
        let mut rim = vec![at(-r)];
        let mut ends = vec![0u32];
        for k in 0..n {
            let (l0, l1) = (r * (2.0 * k as f64 / n as f64 - 1.0), r * (2.0 * (k + 1) as f64 / n as f64 - 1.0));
            let (t0, t1) = ((l0 / r).clamp(-1.0, 1.0).asin(), (l1 / r).clamp(-1.0, 1.0).asin());
            let m = ((r * (t1 - t0) / gap - 1e-6).ceil().max(1.0)) as usize;
            for j in 1..=m {
                rim.push(at(r * (t0 + (t1 - t0) * j as f64 / m as f64).sin()));
            }
            ends.push((rim.len() - 1) as u32);
        }
        let mut cnt = vec![0u32; rim.len()];
        let mut j = 0;
        for (p, c) in cnt.iter_mut().enumerate() {
            while j + 1 < ends.len() && ends[j + 1] as usize <= p {
                j += 1;
            }
            *c = j as u32;
        }
        (self.rim, self.ends, self.cnt) = (rim, ends, cnt);
    }

    /// `Grid::edges` (the same points for the same cells), stored per block.
    /// Returns the sorted block ids that hold edge cells (index = edge block).
    fn build_edges(&mut self, stock: &Region) -> Vec<u32> {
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
        // The cells' own corners inside the stock. Dense walks every row line; only the
        // lines under and over a row that has edge cells can add a point, so only those
        // are walked here (the same points).
        let mut cells: Vec<usize> = found.iter().map(|f| f.0).collect();
        cells.sort_unstable();
        cells.dedup();
        let mut xs = Vec::new();
        let mut a = 0;
        while a < cells.len() {
            let iy = cells[a] / self.nx;
            let lo = iy * self.nx;
            let b = a + cells[a..].partition_point(|&k| k < lo + self.nx);
            for row in [iy, iy + 1] {
                let y = y0 + row as f64 * h;
                crossings(stock, y, &mut xs);
                let inside = |x: f64| xs.partition_point(|&v| v <= x) % 2 == 1;
                for &k in &cells[a..b] {
                    let ix = k - lo;
                    for cx in [x0 + ix as f64 * h, x0 + (ix + 1) as f64 * h] {
                        if inside(cx) {
                            found.push((k, Point2::new(cx, y)));
                        }
                    }
                }
            }
            a = b;
        }
        drop(cells);
        // Regroup by block, then row, then column.
        let nxc = self.nx;
        let nbx = self.nbx;
        let key = |k: usize| {
            let (iy, ix) = (k / nxc, k % nxc);
            (((iy / B) * nbx + ix / B) as u32, ((iy % B) * B + ix % B) as u16)
        };
        found.sort_by_key(|f| key(f.0));
        let mut eblk: Vec<u32> = Vec::new();
        let mut i = 0;
        while i < found.len() {
            let k = found[i].0;
            let (blk, jx) = key(k);
            if eblk.last() != Some(&blk) {
                eblk.push(blk);
                self.edges.push(EdgeBlock { bits: [0; B], rowstart: [0; B], base: (self.offs.len() - 1) as u32 });
            }
            while i < found.len() && found[i].0 == k {
                self.pts.push(found[i].1);
                i += 1;
            }
            self.offs.push(self.pts.len() as u32);
            if let Some(e) = self.edges.last_mut() {
                e.bits[jx as usize / B] |= 1 << (jx as usize % B);
            }
        }
        for e in &mut self.edges {
            let mut n = 0u16;
            for j in 0..B {
                e.rowstart[j] = n;
                n += e.bits[j].count_ones() as u16;
            }
        }
        self.pts.shrink_to_fit();
        self.offs.shrink_to_fit();
        eblk
    }

    /// The centre layer as `Grid::new_upto` rasterises it (the same crossings and
    /// spans, row by row), written only into the blocks that are not uniform.
    fn build_blocks(&mut self, stock: &Region, eblk: &[u32]) {
        let nbx = self.nbx;
        let mut xs: Vec<f64> = Vec::new();
        let mut spans: Vec<(u8, usize, usize)> = Vec::new();
        let mut diff = vec![0i32; nbx + 1];
        let mut touched = vec![false; nbx];
        let mut mixed: Vec<usize> = Vec::new();
        for by in 0..self.nby {
            spans.clear();
            diff.iter_mut().for_each(|d| *d = 0);
            touched.iter_mut().for_each(|d| *d = false);
            for j in 0..B {
                let iy = by * B + j;
                if iy >= self.ny {
                    break;
                }
                crossings(stock, self.y0 + (iy as f64 + 0.5) * self.h, &mut xs);
                for p in xs.chunks_exact(2) {
                    if let Some((i0, i1)) = self.span(p[0], p[1]) {
                        spans.push((j as u8, i0, i1));
                        // Blocks this span covers whole on this row.
                        let (fb, lb) = (i0.div_ceil(B), (i1 + 1) / B);
                        if fb < lb {
                            diff[fb] += 1;
                            diff[lb] -= 1;
                        }
                        touched[i0 / B] = true;
                        touched[i1 / B] = true;
                    }
                }
            }
            let e0 = eblk.partition_point(|&b| (b as usize) < by * nbx);
            let e1 = eblk.partition_point(|&b| (b as usize) < (by + 1) * nbx);
            for &b in &eblk[e0..e1] {
                touched[b as usize - by * nbx] = true;
            }
            mixed.clear();
            let mut cover = 0;
            let mut e = e0;
            for bx in 0..nbx {
                cover += diff[bx];
                let blk = by * nbx + bx;
                let edge = if e < e1 && eblk[e] as usize == blk { e += 1; (e - 1) as u32 } else { NONE };
                if cover == B as i32 && edge == NONE {
                    self.st[blk] = FULL;
                    self.standing += (B * B) as u64;
                } else if cover > 0 || touched[bx] {
                    let s = self.alloc(0);
                    self.slots[s].edge = edge;
                    self.st[blk] = s as u32;
                    mixed.push(bx);
                }
            }
            for &(j, i0, i1) in &spans {
                let m0 = mixed.partition_point(|&bx| bx < i0 / B);
                for &bx in mixed[m0..].iter().take_while(|&&bx| bx <= i1 / B) {
                    let s = (self.st[by * nbx + bx]) as usize;
                    self.slots[s].bits[j as usize] |= mask(bx, i0, i1);
                }
            }
            for &bx in &mixed {
                let blk = by * nbx + bx;
                let si = (self.st[blk]) as usize;
                let (slot, edges) = (&mut self.slots[si], &self.edges);
                let (mut live, mut rows) = (0, 0u64);
                for j in 0..B {
                    let c = slot.bits[j];
                    let s = c | edges.get(slot.edge as usize).map_or(0, |e| e.bits[j]);
                    slot.bits[B + j] = s;
                    live += c.count_ones() + s.count_ones();
                    rows |= ((s != 0) as u64) << j;
                    self.standing += c.count_ones() as u64;
                }
                (slot.live, slot.rows) = (live, rows);
                if live == 0 {
                    self.st[blk] = EMPTY;
                    self.free.push(si as u32);
                }
            }
        }
    }

    /// A slot with every word `fill`.
    fn alloc(&mut self, fill: u64) -> usize {
        let s = Slot { bits: [fill; 2 * B], rows: if fill == 0 { 0 } else { u64::MAX }, live: fill.count_ones() * 2 * B as u32, edge: NONE };
        match self.free.pop() {
            Some(i) => {
                self.slots[i as usize] = s;
                i as usize
            }
            None => {
                self.slots.push(s);
                self.slots.len() - 1
            }
        }
    }

    /// The cells of a row whose centres lie in `[xl, xr]`, clipped (as dense).
    fn span(&self, xl: f64, xr: f64) -> Option<(usize, usize)> {
        let i0 = ((xl - self.x0) / self.h - 0.5).ceil().max(0.0);
        let i1 = ((xr - self.x0) / self.h - 0.5).floor().min(self.nx as f64 - 1.0);
        (i0 <= i1).then_some((i0 as usize, i1 as usize))
    }

    /// The rows whose centres lie in `[yl, yr]`, clipped (as dense).
    fn rows(&self, yl: f64, yr: f64) -> std::ops::Range<usize> {
        let i0 = ((yl - self.y0) / self.h - 0.5).ceil().max(0.0);
        let i1 = ((yr - self.y0) / self.h - 0.5).floor().min(self.ny as f64 - 1.0);
        if i0 <= i1 { i0 as usize..i1 as usize + 1 } else { 0..0 }
    }

    /// The blocks of block row `by` the capsule can reach (a cell of margin each side):
    /// its widest in the band is at the band's ends or at an end centre inside it.
    fn band(&self, cap: &Capsule, by: usize) -> Option<(usize, usize)> {
        let (yb0, yb1) = (self.y0 + (by * B) as f64 * self.h, self.y0 + ((by + 1) * B) as f64 * self.h);
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        let inner = [cap.a.y, cap.b.y].into_iter().filter(|&y| yb0 <= y && y <= yb1).map(|y| cap.at(y));
        for (l, r) in [cap.at(yb0), cap.at(yb1)].into_iter().chain(inner).flatten() {
            if l.is_nan() || r.is_nan() {
                return Some((0, self.nbx - 1));
            }
            (lo, hi) = (lo.min(l), hi.max(r));
        }
        if lo > hi {
            return None;
        }
        let nxm = self.nx as i64 - 1;
        let j0 = (floor_i((lo - self.x0) / self.h) - 1).max(0);
        let j1 = (floor_i((hi - self.x0) / self.h) + 1).min(nxm);
        (j0 <= j1).then_some((j0 as usize / B, j1 as usize / B))
    }

    /// Bit j: row j of block row `by` has a bit set (either layer; `centre`: FULL and
    /// slots alike count whole) in one of the blocks `bxa..=bxb`.
    fn live_rows(&self, by: usize, bxa: usize, bxb: usize) -> u64 {
        let mut need = 0u64;
        for &s in &self.st[by * self.nbx + bxa..=by * self.nbx + bxb] {
            need |= match s {
                EMPTY => 0,
                FULL => u64::MAX,
                s => self.slots[(s) as usize].rows,
            };
        }
        need
    }

    /// Clear the cells `i0..=i1` of row `iy` on `layer` (0 centre, 1 safe).
    fn clear_span(&mut self, layer: usize, iy: usize, i0: usize, i1: usize) {
        let (by, j) = (iy / B, iy % B);
        for bx in i0 / B..=i1 / B {
            if self.st[by * self.nbx + bx] != EMPTY {
                self.clear_word(by * self.nbx + bx, layer, j, mask(bx, i0, i1));
            }
        }
    }

    fn clear_word(&mut self, blk: usize, layer: usize, j: usize, m: u64) {
        let mut st = self.st[blk];
        if st == EMPTY {
            return;
        }
        if st == FULL {
            st = self.alloc(u64::MAX) as u32;
            self.log.push((NONE, blk as u32, FULL as u64));
            self.st[blk] = st;
        }
        let si = (st) as usize;
        let slot = &mut self.slots[si];
        let w = layer * B + j;
        let old = slot.bits[w];
        let hit = old & m;
        if hit == 0 {
            return;
        }
        self.log.push((si as u32, w as u32, old));
        slot.bits[w] = old & !m;
        let n = hit.count_ones();
        slot.live -= n;
        if layer == 0 {
            self.standing -= n as u64;
        }
        if slot.bits[j] | slot.bits[B + j] == 0 {
            slot.rows &= !(1u64 << j);
        }
        if slot.live == 0 {
            self.log.push((NONE, blk as u32, st as u64));
            self.st[blk] = EMPTY;
            self.dead.push(si as u32);
        }
    }

    /// `Grid::cut`: the same rows, spans and edge-cell tests; rows with nothing
    /// standing near the capsule are not visited.
    fn cut_capsule(&mut self, a: Point2, b: Point2, rad: f64) {
        if ![a.x, a.y, b.x, b.y, rad].iter().all(|v| v.is_finite()) {
            return;
        }
        let cap = Capsule::new(a, b, rad);
        let (x0, y0, h) = (self.x0, self.y0, self.h);
        let nxm = self.nx as i64 - 1;
        let (ylo, yhi) = (a.y.min(b.y) - rad, a.y.max(b.y) + rad);
        let crows = self.rows(ylo, yhi);
        let r0 = floor_i((ylo - y0) / h).max(0);
        let r1 = floor_i((yhi - y0) / h).min(self.ny as i64 - 1);
        let (mut ra, mut rb) = (r0, r1);
        if !crows.is_empty() {
            (ra, rb) = if ra > rb { (crows.start as i64, crows.end as i64 - 1) } else { (ra.min(crows.start as i64), rb.max(crows.end as i64 - 1)) };
        }
        if ra > rb {
            return;
        }
        let lim = rad + EDGE_TOL;
        let mut part = std::mem::take(&mut self.part);
        // The capsule's row at the top of the last row done (the next row's bottom).
        let mut carried: (i64, Option<(f64, f64)>) = (-2, None);
        self.n_cuts.set(self.n_cuts.get() + 1);
        for by in ra as usize / B..=rb as usize / B {
            let Some((bxa, bxb)) = self.band(&cap, by) else { continue };
            let mut need = self.live_rows(by, bxa, bxb);
            self.n_rows.set(self.n_rows.get() + need.count_ones() as u64);
            while need != 0 {
                let j = need.trailing_zeros() as usize;
                need &= need - 1;
                let iy = by * B + j;
                if (iy as i64) < ra || iy as i64 > rb {
                    continue;
                }
                // The centre layer: cells whose centres the capsule holds.
                if crows.contains(&iy) {
                    if let Some((xl, xr)) = cap.at(y0 + (iy as f64 + 0.5) * h) {
                        let (c0, c1) = ((xl - x0) / h - 0.5, (xr - x0) / h - 0.5);
                        let i0 = if c0.is_nan() { 0 } else { ceil_i(c0).max(0) };
                        let i1 = if c1.is_nan() { nxm } else { floor_i(c1).min(nxm) };
                        if i0 <= i1 {
                            self.clear_span(0, iy, i0 as usize, i1 as usize);
                        }
                    }
                }
                if (iy as i64) < r0 || iy as i64 > r1 {
                    continue;
                }
                // The safe layer: cells the capsule covers whole, then edge cells.
                let (bl, bt) = (y0 + iy as f64 * h, y0 + (iy + 1) as f64 * h);
                let below = if carried.0 + 1 == iy as i64 { carried.1 } else { cap.at(bl) };
                let above = cap.at(bt);
                carried = (iy as i64, above);
                let (mut i0, mut i1) = (1i64, 0i64);
                if let (Some(p), Some(q)) = (below, above) {
                    i0 = ceil_i((p.0.max(q.0) - x0) / h).max(0);
                    i1 = (floor_i((p.1.min(q.1) - x0) / h) - 1).min(nxm);
                    if i0 <= i1 {
                        self.clear_span(1, iy, i0 as usize, i1 as usize);
                    }
                }
                let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
                let inner = [a.y, b.y].into_iter().filter(|&y| bl < y && y < bt).map(|y| cap.at(y));
                for (l, r) in [below, above].into_iter().chain(inner).flatten() {
                    (lo, hi) = (lo.min(l), hi.max(r));
                }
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
                    let (c0, c1) = (c0 as usize, c1 as usize);
                    for bx in c0 / B..=c1 / B {
                        let blk = by * self.nbx + bx;
                        let s = self.st[blk];
                        if s < SLOT0 {
                            continue;
                        }
                        let slot = &self.slots[(s) as usize];
                        let Some(e) = self.edges.get(slot.edge as usize) else { continue };
                        let mut set = slot.bits[B + j] & e.bits[j] & mask(bx, c0, c1);
                        while set != 0 {
                            let x = set.trailing_zeros() as usize;
                            set &= set - 1;
                            let n = e.base as usize + e.rowstart[j] as usize + (e.bits[j] & ((1u64 << x) - 1)).count_ones() as usize;
                            let pts = &self.pts[self.offs[n] as usize..self.offs[n + 1] as usize];
                            if pts.iter().all(|&p| seg_dist(p, a, b) <= lim) {
                                part.push((blk as u32, j as u8, x as u8));
                            }
                        }
                    }
                }
                for (blk, j, x) in part.drain(..) {
                    self.clear_word(blk as usize, 1, j as usize, 1u64 << x);
                }
            }
        }
        self.part = part;
    }

    /// `Grid::count_upto` on the safe layer with no give-up: the samples met.
    /// Every place is decided as dense decides it; a place in an EMPTY or FULL block
    /// also tells how many places after it must still lie in that block (places are
    /// at most `RIM_GAP` cells apart along the rim), and those are not worked out.
    fn count(&self, c: Point2, u: Point2) -> usize {
        let k = 1.0 / self.h;
        let (cx, cy) = ((c.x - self.x0) * k, (c.y - self.y0) * k);
        let (ux, uy) = (u.x * k, u.y * k);
        let (nx, ny) = (self.nx as u32, self.ny as u32);
        // Cells between consecutive places, at most (`u` is a unit; if it is not, still right).
        let step = 1.001 * RIM_GAP * u.x.hypot(u.y) + 1e-9;
        let inv_step = if step.is_finite() && step > 0.0 { 1.0 / step } else { 0.0 };
        // (stands, places after this one known to read the same)
        let mut np = 0u64;
        let mut place = |(a, l): (f64, f64)| -> (usize, usize) {
            np += 1;
            let (fx, fy) = (cx + a * ux - l * uy, cy + a * uy + l * ux);
            let ix = (fx + 1.0) as i32 - 1;
            let iy = (fy + 1.0) as i32 - 1;
            if !((ix as u32) < nx && (iy as u32) < ny) {
                // Off the grid: no stock; cells to the grid, less one for rounding.
                let d = (-fx).max(fx - nx as f64).max(-fy).max(fy - ny as f64) - 1.0;
                return (0, if d > 0.0 { (d * inv_step) as usize } else { 0 });
            }
            let (bx, by) = (ix as usize / B, iy as usize / B);
            let st = self.st[by * self.nbx + bx];
            let v = (self.slots[st as usize].bits[B + (iy as usize & 63)] >> (ix & 63) & 1) as usize;
            if st >= SLOT0 {
                return (v, 0);
            }
            // Cells to the nearest side of the block, less one for rounding.
            let (lx, ly) = (fx - (bx * B) as f64, fy - (by * B) as f64);
            let d = lx.min(B as f64 - lx).min(ly).min(B as f64 - ly) - 1.0;
            (v, if d > 0.0 { (d * inv_step) as usize } else { 0 })
        };
        let (rim, ends) = (&self.rim, &self.ends);
        let last = rim.len() - 1;
        let nsamp = ends.len() - 1;
        let (mut prev, run) = place(rim[0]);
        // Places up to `until` read `kv`.
        let (mut until, mut kv) = (run, prev);
        let (mut n, mut s) = (0, 0);
        while s < nsamp {
            let i = ends[s] as usize;
            if until > i {
                let s2 = self.cnt[until.min(last)] as usize;
                if s2 > s {
                    n += kv * (s2 - s);
                    s = s2;
                    prev = kv;
                    continue;
                }
            }
            let mut any = prev;
            for p in i + 1..=ends[s + 1] as usize {
                if p <= until {
                    prev = kv;
                } else {
                    let (v, run) = place(rim[p]);
                    prev = v;
                    if run > 0 {
                        (until, kv) = (p + run, v);
                    }
                }
                any |= prev;
            }
            n += any;
            s += 1;
        }
        self.n_places.set(self.n_places.get() + np);
        self.n_reads.set(self.n_reads.get() + 1);
        n
    }
}

impl Stock for Sparse {
    fn name(&self) -> String {
        format!("sparse 2-level bit grid (B {B}), cell {:.4} mm", self.h)
    }
    fn load(&self, c: Point2, u: Point2) -> f64 {
        let n = (self.ends.len() - 1) as f64;
        self.count(c, u) as f64 / n
    }
    fn cut(&mut self, a: Point2, b: Point2) {
        self.cut_capsule(a, b, self.r);
    }
    fn mark(&mut self) -> usize {
        self.log.len()
    }
    fn undo(&mut self, mark: usize) {
        while self.log.len() > mark {
            let Some((s, i, old)) = self.log.pop() else { break };
            if s != NONE {
                let slot = &mut self.slots[s as usize];
                let (w, j) = (i as usize, i as usize % B);
                let cur = slot.bits[w];
                slot.bits[w] = old;
                let back = old.count_ones() - cur.count_ones();
                slot.live += back;
                if w < B {
                    self.standing += back as u64;
                }
                slot.rows |= ((slot.bits[j] | slot.bits[B + j] != 0) as u64) << j;
            } else if old == FULL as u64 {
                // The block was FULL and got a slot: give the slot back.
                let cur = self.st[i as usize];
                self.free.push(cur);
                self.st[i as usize] = FULL;
            } else {
                // The block's slot emptied: it is the last one that did.
                self.dead.pop();
                self.st[i as usize] = old as u32;
            }
        }
    }
    fn keep(&mut self) {
        self.log.clear();
        self.free.append(&mut self.dead);
    }
    fn clear(&self, a: Point2, b: Point2, rad: f64) -> bool {
        if ![a.x, a.y, b.x, b.y, rad].iter().all(|v| v.is_finite()) {
            return true;
        }
        let cap = Capsule::new(a, b, rad);
        let rows = self.rows(a.y.min(b.y) - rad, a.y.max(b.y) + rad);
        if rows.is_empty() {
            return true;
        }
        for by in rows.start / B..=(rows.end - 1) / B {
            let Some((bxa, bxb)) = self.band(&cap, by) else { continue };
            let mut need = self.live_rows(by, bxa, bxb);
            while need != 0 {
                let j = need.trailing_zeros() as usize;
                need &= need - 1;
                let iy = by * B + j;
                if !rows.contains(&iy) {
                    continue;
                }
                let Some((xl, xr)) = cap.at(self.y0 + (iy as f64 + 0.5) * self.h) else { continue };
                let Some((i0, i1)) = self.span(xl, xr) else { continue };
                for bx in i0 / B..=i1 / B {
                    let hit = match self.st[by * self.nbx + bx] {
                        EMPTY => false,
                        FULL => true,
                        s => self.slots[(s) as usize].bits[j] & mask(bx, i0, i1) != 0,
                    };
                    if hit {
                        return false;
                    }
                }
            }
        }
        true
    }
    fn area(&self) -> f64 {
        self.standing as f64 * self.h * self.h
    }
    fn bytes(&self) -> usize {
        use std::mem::size_of;
        4 * self.st.len()
            + size_of::<Slot>() * self.slots.capacity()
            + size_of::<EdgeBlock>() * self.edges.capacity()
            + 4 * (self.offs.capacity() + self.free.capacity() + self.dead.capacity() + self.cnt.len() + self.ends.len())
            + 16 * (self.pts.capacity() + self.rim.len())
            + 16 * self.log.capacity()
    }
}

/// The mask of block column `bx` for the cells `i0..=i1` of a row.
#[inline]
fn mask(bx: usize, i0: usize, i1: usize) -> u64 {
    let lo = if bx == i0 / B { i0 % B } else { 0 };
    let hi = if bx == i1 / B { i1 % B } else { B - 1 };
    (u64::MAX << lo) & (u64::MAX >> (63 - hi))
}

// ---- below: copied from src/dense/grid.rs (private there), unchanged ----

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

fn seg_dist(p: Point2, a: Point2, b: Point2) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let ll = dx * dx + dy * dy;
    let t = if ll > 0.0 { (((p.x - a.x) * dx + (p.y - a.y) * dy) / ll).clamp(0.0, 1.0) } else { 0.0 };
    (p.x - a.x - t * dx).hypot(p.y - a.y - t * dy)
}

#[inline(always)]
fn ceil_i(x: f64) -> i64 {
    let t = x as i64;
    t + ((t as f64) < x) as i64
}

#[inline(always)]
fn floor_i(x: f64) -> i64 {
    let t = x as i64;
    t - ((t as f64) > x) as i64
}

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

/// BENCH: with SPARSE_STATS set, what the structure holds at the end (stderr).
impl Drop for Sparse {
    fn drop(&mut self) {
        if std::env::var_os("SPARSE_STATS").is_none() {
            return;
        }
        use std::mem::size_of;
        let (mut e, mut f, mut m) = (0, 0, 0);
        for &s in &self.st {
            match s {
                EMPTY => e += 1,
                FULL => f += 1,
                _ => m += 1,
            }
        }
        eprintln!(
            "   sparse: grid {} x {} cells, blocks {} (empty {e}, full {f}, mixed {m}); bytes: states {}, slots {} ({} allocated), edge bitmaps {}, corner points {} ({} edge cells), undo log {} | rows/cut {:.0}, places/read {:.0} of {}",
            self.nx, self.ny, self.st.len(), 4 * self.st.len(), size_of::<Slot>() * self.slots.capacity(), self.slots.len(),
            size_of::<EdgeBlock>() * self.edges.capacity(), 16 * self.pts.capacity() + 4 * self.offs.capacity(), self.offs.len() - 1, 16 * self.log.capacity(),
            self.n_rows.get() as f64 / self.n_cuts.get().max(1) as f64, self.n_places.get() as f64 / self.n_reads.get().max(1) as f64, self.rim.len()
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dense::Dense;

    /// Replay a case on both models with cuts taken back at random (a failed step, a
    /// failed pass), `keep` now and then, `clear` asked on the way: every load, every
    /// `clear` and the area must be the dense grid's, bit for bit.
    fn same(case: &str, every: usize) {
        let c = crate::case(case).unwrap();
        let mut d = Dense::new(&c.stock, c.r, 500.0).unwrap();
        let mut s = Sparse::new(&c.stock, c.r, 500.0).unwrap();
        assert_eq!(d.area().to_bits(), s.area().to_bits());
        let mut seed = 12345u64;
        let mut rnd = move || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 33) as usize
        };
        let (mut pass_d, mut pass_s) = (d.mark(), s.mark());
        let mut pass_at = 0;
        let mut i = 0;
        let mut redo = 0;
        while i < c.stations.len() {
            let st = c.stations[i];
            if st.first {
                d.keep();
                s.keep();
                (pass_d, pass_s, pass_at) = (d.mark(), s.mark(), i);
                d.cut(st.prev, st.prev);
                s.cut(st.prev, st.prev);
            }
            assert_eq!(d.load(st.p, st.u).to_bits(), s.load(st.p, st.u).to_bits(), "load at {i}");
            // A step tried and taken back.
            let (md, ms) = (d.mark(), s.mark());
            let far = Point2::new(st.p.x + 0.7 * st.u.x - 0.4 * st.u.y, st.p.y + 0.7 * st.u.y + 0.4 * st.u.x);
            if i % 7 == 0 {
                d.cut(st.prev, far);
                s.cut(st.prev, far);
                assert_eq!(d.load(far, st.u).to_bits(), s.load(far, st.u).to_bits(), "tried load at {i}");
                d.undo(md);
                s.undo(ms);
                assert_eq!(d.load(st.p, st.u).to_bits(), s.load(st.p, st.u).to_bits(), "load after undo at {i}");
            }
            for rad in [0.2, c.r, 1.7 * c.r] {
                assert_eq!(d.clear(st.prev, far, rad), s.clear(st.prev, far, rad), "clear at {i}");
            }
            d.cut(st.prev, st.p);
            s.cut(st.prev, st.p);
            i += every;
            // A whole pass taken back, once in a while, then cut again.
            if redo < 6 && i < c.stations.len() && rnd() % 40 == 0 && c.stations[pass_at..i.min(c.stations.len())].iter().skip(1).all(|q| !q.first) {
                d.undo(pass_d);
                s.undo(pass_s);
                assert_eq!(d.area().to_bits(), s.area().to_bits(), "area after pass undo at {i}");
                i = pass_at;
                redo += 1;
                let st = c.stations[i];
                d.cut(st.prev, st.prev);
                s.cut(st.prev, st.prev);
            }
        }
        assert_eq!(d.area().to_bits(), s.area().to_bits());
        // The books kept by hand agree with the bitmaps.
        let mut standing = 0u64;
        for &b in &s.st {
            let slot = &s.slots[b as usize];
            let (mut live, mut rows) = (0, 0u64);
            for j in 0..B {
                standing += slot.bits[j].count_ones() as u64;
                live += slot.bits[j].count_ones() + slot.bits[B + j].count_ones();
                rows |= ((slot.bits[j] | slot.bits[B + j] != 0) as u64) << j;
            }
            assert_eq!((live, rows), (slot.live, slot.rows));
            assert!(b < SLOT0 || live > 0);
        }
        assert_eq!(standing, s.standing);
    }

    #[test]
    fn undo_and_clear_as_dense_s() {
        same("s", 3);
    }
    #[test]
    fn undo_and_clear_as_dense_q() {
        same("q", 3);
    }
    #[test]
    fn undo_and_clear_as_dense_wall() {
        same("wall:1.464:17", 1);
        same("film:0.05:0", 1);
    }
}
