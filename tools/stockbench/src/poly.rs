//! poly: the stock as explicit boundary polygons (a "front"), updated by polygon booleans
//! (clipper2-rust, integer coordinates, 1 unit = 1 nm).
//!
//! stock = `paths` (committed polygons with holes) MINUS the capsules of the `pending` chords.
//!  - `cut` only appends the chord to a list. When 2 N chords are pending, the oldest N are
//!    committed: their swept shape (Clipper inflate of the open polyline, round joins and ends,
//!    arc tolerance `tol`) is subtracted from the polygons it can touch in ONE boolean, and the
//!    edge index is rebuilt. So the last N..2N cuts are always exact capsules and cheap to undo.
//!  - `load` is analytic: the leading half-rim is split at every crossing with a committed
//!    polygon edge (found through the edge index) and with the boundary of a pending capsule;
//!    each piece is classified by ONE exact point test at its middle, and the lateral widths
//!    (l = r sin(theta)) of the in-stock pieces are summed. No sampling.
//!  - the edge index is a sparse bucket grid (only occupied cells are stored, by row), each
//!    cell knowing whether its lower-left corner is in stock, so a point test costs one cell.
//!
//! Knobs: `arg` = arc tolerance in microns (default 1). Environment (experiments only):
//! POLY_N (commit batch, default 24), POLY_BIAS (microns added to the swept radius, default 0:
//! the swept polygon is inscribed in the true capsule, so stock is never under-estimated by
//! the tessellation), POLY_EXACT=1 (never commit: every cut stays an exact capsule; a slow
//! exact reference), POLY_STATS=1 (print counters when dropped).
use crate::geo::{Point2, Region};
use crate::Stock;
use clipper2_rust::{EndType, FillRule, JoinType, Path64, Paths64, Point64};
use std::time::Instant;

/// Clipper units per mm.
const SCALE: f64 = 1e6;
/// Slack (mm) for "is this crossing on the piece": an extra split point is harmless, a missed one is not.
const PAD: f64 = 1e-9;

fn env(name: &str, default: f64) -> f64 {
    std::env::var(name).ok().and_then(|v| v.parse().ok()).unwrap_or(default)
}
/// POLY_SWAP=1 (experiment): hand Clipper the mirror image (x and y swapped), to show how its
/// cost depends on the direction of its sweep.
fn swap() -> bool {
    static S: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *S.get_or_init(|| env("POLY_SWAP", 0.0) > 0.0)
}
fn to64(p: Point2) -> Point64 {
    let q = Point64::new((p.x * SCALE).round() as i64, (p.y * SCALE).round() as i64);
    if swap() { Point64::new(q.y, q.x) } else { q }
}
fn dist2_seg(p: Point2, a: Point2, b: Point2) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let dd = dx * dx + dy * dy;
    let t = if dd > 0.0 { (((p.x - a.x) * dx + (p.y - a.y) * dy) / dd).clamp(0.0, 1.0) } else { 0.0 };
    let (ex, ey) = (a.x + t * dx - p.x, a.y + t * dy - p.y);
    ex * ex + ey * ey
}
fn segs_cross(a: Point2, b: Point2, c: Point2, d: Point2) -> bool {
    let o = |p: Point2, q: Point2, r: Point2| (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    (o(a, b, c) > 0.0) != (o(a, b, d) > 0.0) && (o(c, d, a) > 0.0) != (o(c, d, b) > 0.0)
}
fn dist2_seg_seg(a: Point2, b: Point2, c: Point2, d: Point2) -> f64 {
    if segs_cross(a, b, c, d) {
        return 0.0;
    }
    dist2_seg(a, c, d).min(dist2_seg(b, c, d)).min(dist2_seg(c, a, b)).min(dist2_seg(d, a, b))
}

/// Where the circle (c, r) meets the segment a -> b: pushes the points.
#[inline]
fn circle_segment(c: Point2, r: f64, a: Point2, b: Point2, mut hit: impl FnMut(Point2)) {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let (fx, fy) = (a.x - c.x, a.y - c.y);
    let qa = dx * dx + dy * dy;
    if qa <= 0.0 {
        return;
    }
    let qb = 2.0 * (fx * dx + fy * dy);
    let qc = fx * fx + fy * fy - r * r;
    let disc = qb * qb - 4.0 * qa * qc;
    if disc <= 0.0 {
        return;
    }
    let sq = disc.sqrt();
    let slack = PAD / qa.sqrt();
    for t in [(-qb - sq) / (2.0 * qa), (-qb + sq) / (2.0 * qa)] {
        if t >= -slack && t <= 1.0 + slack {
            hit(Point2::new(a.x + t * dx, a.y + t * dy));
        }
    }
}

struct Cell {
    ix: i32,
    /// Is the cell's lower-left corner in the polygons?
    inside: bool,
    start: u32,
    end: u32,
}

/// Sparse bucket grid over the polygon edges: per row, the occupied cells sorted by column.
struct Index {
    ox: f64,
    oy: f64,
    h: f64,
    nx: i32,
    ny: i32,
    edges: Vec<[f64; 4]>,
    row_start: Vec<u32>,
    cells: Vec<Cell>,
    ids: Vec<u32>,
}

impl Index {
    fn cx(&self, x: f64) -> i32 {
        ((x - self.ox) / self.h).floor() as i32
    }
    fn cy(&self, y: f64) -> i32 {
        ((y - self.oy) / self.h).floor() as i32
    }
    fn row(&self, iy: i32) -> &[Cell] {
        &self.cells[self.row_start[iy as usize] as usize..self.row_start[iy as usize + 1] as usize]
    }
    fn bytes(&self) -> usize {
        self.edges.len() * 32 + self.row_start.len() * 4 + self.cells.len() * std::mem::size_of::<Cell>() + self.ids.len() * 4
    }

    fn build(&mut self, paths: &Paths64) {
        self.edges.clear();
        for p in paths {
            for i in 0..p.len() {
                let (mut a, mut b) = (p[i], p[(i + 1) % p.len()]);
                if swap() {
                    (a, b) = (Point64::new(a.y, a.x), Point64::new(b.y, b.x));
                }
                self.edges.push([a.x as f64 / SCALE, a.y as f64 / SCALE, b.x as f64 / SCALE, b.y as f64 / SCALE]);
            }
        }
        // (row, column, edge) for every cell an edge may touch, conservatively.
        let mut keys: Vec<u64> = Vec::with_capacity(self.edges.len() * 3);
        let key = |iy: i32, ix: i32, id: usize| ((iy as u64) << 44) | ((ix as u64) << 24) | id as u64;
        for (id, e) in self.edges.iter().enumerate() {
            let [ax, ay, bx, by] = *e;
            let cl = |v: i32, n: i32| v.clamp(0, n - 1);
            let (ix0, ix1) = (cl(self.cx(ax.min(bx) - PAD), self.nx), cl(self.cx(ax.max(bx) + PAD), self.nx));
            let (iy0, iy1) = (cl(self.cy(ay.min(by) - PAD), self.ny), cl(self.cy(ay.max(by) + PAD), self.ny));
            if (ix1 - ix0 + 1) * (iy1 - iy0 + 1) <= 4 {
                for iy in iy0..=iy1 {
                    for ix in ix0..=ix1 {
                        keys.push(key(iy, ix, id));
                    }
                }
                continue;
            }
            // A long edge: column by column, the rows it spans inside that column.
            for ix in ix0..=ix1 {
                let (xl, xr) = (self.ox + ix as f64 * self.h - PAD, self.ox + (ix + 1) as f64 * self.h + PAD);
                let (mut t0, mut t1) = (0.0f64, 1.0f64);
                if bx != ax {
                    let (ta, tb) = ((xl - ax) / (bx - ax), (xr - ax) / (bx - ax));
                    t0 = t0.max(ta.min(tb));
                    t1 = t1.min(ta.max(tb));
                }
                let (ya, yb) = (ay + t0 * (by - ay), ay + t1 * (by - ay));
                for iy in cl(self.cy(ya.min(yb) - PAD), self.ny)..=cl(self.cy(ya.max(yb) + PAD), self.ny) {
                    keys.push(key(iy, ix, id));
                }
            }
        }
        keys.sort_unstable();
        self.cells.clear();
        self.ids.clear();
        self.row_start.clear();
        self.row_start.resize(self.ny as usize + 1, 0);
        let mut k = 0;
        for iy in 0..self.ny {
            self.row_start[iy as usize] = self.cells.len() as u32;
            // Walk the row's bottom line left to right: `inside` flips at each edge crossing it.
            let y0 = self.oy + iy as f64 * self.h;
            let mut inside = false;
            while k < keys.len() && (keys[k] >> 44) as i32 == iy {
                let ix = ((keys[k] >> 24) & 0xF_FFFF) as i32;
                let start = self.ids.len() as u32;
                let mut flips = false;
                while k < keys.len() && keys[k] >> 24 == ((iy as u64) << 20 | ix as u64) {
                    let id = (keys[k] & 0xFF_FFFF) as u32;
                    let [ax, ay, bx, by] = self.edges[id as usize];
                    if (ay < y0) != (by < y0) && self.cx(ax + (y0 - ay) * (bx - ax) / (by - ay)) == ix {
                        flips = !flips;
                    }
                    self.ids.push(id);
                    k += 1;
                }
                self.cells.push(Cell { ix, inside, start, end: self.ids.len() as u32 });
                inside ^= flips;
            }
        }
        self.row_start[self.ny as usize] = self.cells.len() as u32;
    }

    /// Exact point-in-polygons (even-odd), from the corner state of the point's cell.
    fn inside(&self, p: Point2) -> bool {
        let (ix, iy) = (self.cx(p.x), self.cy(p.y));
        if ix < 0 || iy < 0 || ix >= self.nx || iy >= self.ny {
            return false;
        }
        let row = self.row(iy);
        let k = row.partition_point(|c| c.ix < ix);
        if k == row.len() {
            return false;
        }
        let c = &row[k];
        if c.ix != ix {
            // An empty cell: all of it is as the next occupied cell's corner along the bottom line.
            return c.inside;
        }
        let mut s = c.inside;
        let x0 = self.ox + ix as f64 * self.h;
        for &id in &self.ids[c.start as usize..c.end as usize] {
            let [ax, ay, bx, by] = self.edges[id as usize];
            // Up the cell's left side from the corner to p.y ...
            if (ax < x0) != (bx < x0) {
                let y = ay + (x0 - ax) * (by - ay) / (bx - ax);
                if self.cy(y) >= iy && y < p.y {
                    s = !s;
                }
            }
            // ... then across to p.
            if (ay <= p.y) != (by <= p.y) {
                let x = ax + (p.y - ay) * (bx - ax) / (by - ay);
                if self.cx(x) >= ix && x < p.x {
                    s = !s;
                }
            }
        }
        s
    }

    /// The occupied cells of the box [lo, hi] that pass `want(cell lower-left corner)`.
    fn cells_in(&self, lo: Point2, hi: Point2, mut f: impl FnMut(&Cell, f64, f64)) {
        let (ix0, ix1) = (self.cx(lo.x).max(0), self.cx(hi.x).min(self.nx - 1));
        let (iy0, iy1) = (self.cy(lo.y).max(0), self.cy(hi.y).min(self.ny - 1));
        for iy in iy0..=iy1 {
            let row = self.row(iy);
            let k = row.partition_point(|c| c.ix < ix0);
            for c in &row[k..] {
                if c.ix > ix1 {
                    break;
                }
                f(c, self.ox + c.ix as f64 * self.h, self.oy + iy as f64 * self.h);
            }
        }
    }

    /// Is the capsule of radius `rad` about a -> b free of the polygons?
    fn clear(&self, a: Point2, b: Point2, rad: f64) -> bool {
        let lo = Point2::new(a.x.min(b.x) - rad, a.y.min(b.y) - rad);
        let hi = Point2::new(a.x.max(b.x) + rad, a.y.max(b.y) + rad);
        let mut hit = false;
        let reach = rad + 0.7072 * self.h;
        self.cells_in(lo, hi, |c, x0, y0| {
            if hit || dist2_seg(Point2::new(x0 + 0.5 * self.h, y0 + 0.5 * self.h), a, b) > reach * reach {
                return;
            }
            for &id in &self.ids[c.start as usize..c.end as usize] {
                let [ax, ay, bx, by] = self.edges[id as usize];
                if dist2_seg_seg(a, b, Point2::new(ax, ay), Point2::new(bx, by)) <= rad * rad {
                    hit = true;
                    return;
                }
            }
        });
        // No edge within reach: the capsule is wholly in or wholly out.
        !hit && !self.inside(a)
    }
}

#[derive(Default)]
struct Stats {
    commits: usize,
    bool_s: f64,
    index_s: f64,
    peak_verts: usize,
    peak_paths: usize,
    deep_undos: usize,
    min_path_area: f64,
    inflate_s: std::cell::Cell<f64>,
    swept_verts: std::cell::Cell<usize>,
    near_verts: std::cell::Cell<usize>,
}

pub struct Poly {
    r: f64,
    tol: f64,
    bias: f64,
    batch: usize,
    exact: bool,
    /// Committed stock: Clipper paths, outers and holes (even-odd).
    paths: Paths64,
    idx: Index,
    /// The cuts since `base` (the last keep, or the last commit when no mark is live).
    chords: Vec<(Point2, Point2)>,
    /// Absolute number of the cut `chords[0]`.
    base: usize,
    /// `chords[..done]` are in `paths`; `chords[done..]` are pending.
    done: usize,
    /// The committed polygons as they were at chord `.1`, kept while a mark is live.
    snap: Option<(Paths64, usize)>,
    marked: bool,
    st: Stats,
}

impl Poly {
    pub fn new(stock: &Region, r: f64, arg: f64) -> Result<Poly, String> {
        let (lo, hi) = stock.bounds().ok_or("empty stock")?;
        let raw: Paths64 = stock.loops().iter().map(|l| l.points().iter().map(|&p| to64(p)).collect()).collect();
        let paths = clipper2_rust::union_subjects_64(&raw, FillRule::EvenOdd);
        // Cell: an eighth of the radius (a handful of tessellated edges a cell).
        let h = r / env("POLY_CELL", 8.0);
        let (ox, oy) = (lo.x - 1.2345678 * h, lo.y - 1.3456789 * h);
        let idx = Index {
            ox,
            oy,
            h,
            nx: ((hi.x - ox) / h).ceil() as i32 + 2,
            ny: ((hi.y - oy) / h).ceil() as i32 + 2,
            edges: Vec::new(),
            row_start: Vec::new(),
            cells: Vec::new(),
            ids: Vec::new(),
        };
        if idx.nx >= 1 << 20 || idx.ny >= 1 << 20 {
            return Err("stock too large for the index key".into());
        }
        let mut m = Poly {
            r,
            tol: 1e-3 * if arg > 0.0 { arg } else { 1.0 },
            bias: 1e-3 * env("POLY_BIAS", 0.0),
            batch: env("POLY_N", 24.0) as usize,
            exact: env("POLY_EXACT", 0.0) > 0.0,
            paths,
            idx,
            chords: Vec::new(),
            base: 0,
            done: 0,
            snap: None,
            marked: false,
            st: Stats { min_path_area: f64::INFINITY, ..Stats::default() },
        };
        m.idx.build(&m.paths);
        m.note();
        Ok(m)
    }

    fn note(&mut self) {
        self.st.peak_verts = self.st.peak_verts.max(self.paths.iter().map(|p| p.len()).sum());
        self.st.peak_paths = self.st.peak_paths.max(self.paths.len());
    }

    /// `paths` minus the swept shape of `chords`: only the paths whose box meets the shape's
    /// box go through the boolean (under even-odd the others cannot change).
    fn subtract(&self, paths: &Paths64, chords: &[(Point2, Point2)]) -> Paths64 {
        if chords.is_empty() {
            return paths.clone();
        }
        let mut lines: Paths64 = Vec::new();
        let mut last: Option<Point64> = None;
        for &(a, b) in chords {
            let (a, b) = (to64(a), to64(b));
            if last != Some(a) {
                lines.push(vec![a]);
            }
            if b != a {
                lines.last_mut().unwrap().push(b);
            }
            last = Some(b);
        }
        let t = Instant::now();
        let swept = clipper2_rust::inflate_paths_64(&lines, (self.r + self.bias) * SCALE, JoinType::Round, EndType::Round, 2.0, self.tol * SCALE);
        self.st.inflate_s.set(self.st.inflate_s.get() + t.elapsed().as_secs_f64());
        self.st.swept_verts.set(self.st.swept_verts.get() + swept.iter().map(|p| p.len()).sum::<usize>());
        let bbox = |p: &Path64| p.iter().fold((i64::MAX, i64::MAX, i64::MIN, i64::MIN), |b, q| (b.0.min(q.x), b.1.min(q.y), b.2.max(q.x), b.3.max(q.y)));
        let sb = swept.iter().map(bbox).fold((i64::MAX, i64::MAX, i64::MIN, i64::MIN), |b, q| (b.0.min(q.0), b.1.min(q.1), b.2.max(q.2), b.3.max(q.3)));
        let (mut near, mut out) = (Paths64::new(), Paths64::new());
        for p in paths {
            let b = bbox(p);
            if b.0 > sb.2 || b.2 < sb.0 || b.1 > sb.3 || b.3 < sb.1 { out.push(p.clone()) } else { near.push(p.clone()) }
        }
        self.st.near_verts.set(self.st.near_verts.get() + near.iter().map(|p| p.len()).sum::<usize>());
        if !near.is_empty() {
            let t = Instant::now();
            let res = clipper2_rust::difference_64(&near, &swept, FillRule::EvenOdd);
            if std::env::var("POLY_STATS").as_deref() == Ok("3") && t.elapsed().as_secs_f64() > 0.005 {
                let a = |p: &Paths64| p.iter().map(clipper2_rust::area).sum::<f64>() / (SCALE * SCALE);
                let t2 = Instant::now();
                let u = clipper2_rust::union_subjects_64(&near, FillRule::EvenOdd);
                let t3 = Instant::now();
                let far: Paths64 = swept.iter().map(|p| p.iter().map(|q| Point64::new(q.x + 1_000_000_000, q.y)).collect()).collect();
                let _ = clipper2_rust::difference_64(&near, &far, FillRule::EvenOdd);
                let bb = near.iter().flatten().fold((i64::MAX, i64::MAX, i64::MIN, i64::MIN), |b, q| (b.0.min(q.x), b.1.min(q.y), b.2.max(q.x), b.3.max(q.y)));
                eprintln!("   (subject alone, union: {:.1} ms -> {} v; minus a far clip: {:.1} ms; subject box {:.1} x {:.1} mm)", 1e3 * (t3 - t2).as_secs_f64(), u.iter().map(|p| p.len()).sum::<usize>(), 1e3 * t3.elapsed().as_secs_f64(), (bb.2 - bb.0) as f64 / SCALE, (bb.3 - bb.1) as f64 / SCALE);
                eprintln!("   slow difference {:.1} ms: subject {} v / {} paths, area {:.6}; swept {} v / {} paths, area {:.6}; result {} v, area {:.6}", 1e3 * t.elapsed().as_secs_f64(), near.iter().map(|p| p.len()).sum::<usize>(), near.len(), a(&near), swept.iter().map(|p| p.len()).sum::<usize>(), swept.len(), a(&swept), res.iter().map(|p| p.len()).sum::<usize>(), a(&res));
            }
            out.extend(res);
        }
        out
    }

    /// Move `chords[done..upto]` from pending into the polygons.
    fn commit(&mut self, upto: usize) {
        if upto <= self.done {
            return;
        }
        if self.marked && self.snap.is_none() {
            self.snap = Some((self.paths.clone(), self.done));
        }
        let t = Instant::now();
        self.paths = self.subtract(&self.paths, &self.chords[self.done..upto]);
        let t1 = Instant::now();
        if std::env::var("POLY_STATS").as_deref() == Ok("2") && (t1 - t).as_secs_f64() > 0.005 {
            eprintln!("   slow commit {}: {:.1} ms, cuts {}..{}, front {} vertices in {} paths, first chord {:?}", self.st.commits, 1e3 * (t1 - t).as_secs_f64(), self.base + self.done, self.base + upto, self.vertices(), self.paths.len(), self.chords[self.done]);
        }
        self.idx.build(&self.paths);
        self.st.bool_s += (t1 - t).as_secs_f64();
        self.st.index_s += t1.elapsed().as_secs_f64();
        self.st.commits += 1;
        self.done = upto;
        if !self.marked {
            // Nothing can undo into the committed chords: forget them.
            self.chords.drain(..self.done);
            self.base += self.done;
            self.done = 0;
        }
        self.note();
        if std::env::var("POLY_STATS").is_ok() {
            for p in &self.paths {
                self.st.min_path_area = self.st.min_path_area.min(clipper2_rust::area(p).abs() / (SCALE * SCALE));
            }
        }
    }

    fn pending(&self) -> &[(Point2, Point2)] {
        &self.chords[self.done..]
    }

    /// The polygons with the pending chords subtracted too, and an index on them (clear, area).
    fn settled(&self) -> (Paths64, Index) {
        let paths = self.subtract(&self.paths, self.pending());
        let i = &self.idx;
        let mut idx = Index { ox: i.ox, oy: i.oy, h: i.h, nx: i.nx, ny: i.ny, edges: Vec::new(), row_start: Vec::new(), cells: Vec::new(), ids: Vec::new() };
        idx.build(&paths);
        (paths, idx)
    }

    pub fn vertices(&self) -> usize {
        self.paths.iter().map(|p| p.len()).sum()
    }
    pub fn pieces(&self) -> usize {
        self.paths.len()
    }
}

impl Drop for Poly {
    fn drop(&mut self) {
        if std::env::var("POLY_STATS").is_ok() {
            let s = &self.st;
            eprintln!(
                "   poly stats: commits {}  inflate {:.0} us each ({} vertices out), subject {} vertices each;  inflate+boolean {:.1} ms total ({:.0} us each)  index rebuild {:.1} ms total ({:.0} us each)  peak vertices {}  peak paths {}  smallest path ever {:.3e} mm2  deep undos {}  now: {} vertices, {} paths, {} cells, {} cell entries",
                s.commits, 1e6 * s.inflate_s.get() / s.commits.max(1) as f64, s.swept_verts.get() / s.commits.max(1), s.near_verts.get() / s.commits.max(1), 1e3 * s.bool_s, 1e6 * s.bool_s / s.commits.max(1) as f64, 1e3 * s.index_s, 1e6 * s.index_s / s.commits.max(1) as f64,
                s.peak_verts, s.peak_paths, s.min_path_area, s.deep_undos, self.vertices(), self.paths.len(), self.idx.cells.len(), self.idx.ids.len()
            );
        }
    }
}

impl Stock for Poly {
    fn name(&self) -> String {
        if self.exact {
            return "poly front, EXACT (never commits)".into();
        }
        format!("poly front (clipper2), arc tol {:.2} um, commit {} of {} pending", 1e3 * self.tol, self.batch, 2 * self.batch)
    }

    fn load(&self, c: Point2, u: Point2) -> f64 {
        let r = self.r;
        let n = Point2::new(-u.y, u.x);
        // Split points of the leading half-rim, as lateral offsets l.
        let mut br: Vec<f64> = Vec::with_capacity(32);
        br.push(-r);
        br.push(r);
        let mut hit = |q: Point2| {
            let (wx, wy) = (q.x - c.x, q.y - c.y);
            if wx * u.x + wy * u.y >= -PAD {
                br.push((wx * n.x + wy * n.y).clamp(-r, r));
            }
        };
        // 1. Committed polygon edges, in the cells the rim passes through.
        let i = &self.idx;
        let ext = r * (u.x.abs() + u.y.abs());
        let (ex, ey) = (r * n.x.abs(), r * n.y.abs());
        let lo = Point2::new(c.x - ex + (r * u.x).min(0.0), c.y - ey + (r * u.y).min(0.0));
        let hi = Point2::new(c.x + ex + (r * u.x).max(0.0), c.y + ey + (r * u.y).max(0.0));
        let _ = ext;
        i.cells_in(lo, hi, |cell, x0, y0| {
            let (x1, y1) = (x0 + i.h, y0 + i.h);
            let dx = (x0 - c.x).max(c.x - x1).max(0.0);
            let dy = (y0 - c.y).max(c.y - y1).max(0.0);
            let fx = (x0 - c.x).abs().max((x1 - c.x).abs());
            let fy = (y0 - c.y).abs().max((y1 - c.y).abs());
            // The cell must straddle the circle (with the registration slack).
            if dx * dx + dy * dy > (r + 2.0 * PAD) * (r + 2.0 * PAD) || fx * fx + fy * fy < (r - 2.0 * PAD) * (r - 2.0 * PAD) {
                return;
            }
            for &id in &i.ids[cell.start as usize..cell.end as usize] {
                let [ax, ay, bx, by] = i.edges[id as usize];
                circle_segment(c, r, Point2::new(ax, ay), Point2::new(bx, by), &mut hit);
            }
        });
        // 2. Pending capsules: their boundary is part of two circles and two side segments.
        let pend = self.pending();
        let reach2 = |a: Point2, b: Point2| {
            let l = (b.x - a.x).abs() + (b.y - a.y).abs() + 2.0 * r + PAD;
            let (dx, dy) = (a.x - c.x, a.y - c.y);
            dx * dx + dy * dy <= l * l
        };
        let mut last: Option<Point2> = None;
        for &(a, b) in pend {
            if !reach2(a, b) {
                last = None;
                continue;
            }
            for e in [a, b] {
                if (e == a && last == Some(a)) || (e == b && b == a && last == Some(a)) {
                    continue;
                }
                let (dx, dy) = (e.x - c.x, e.y - c.y);
                let d2 = dx * dx + dy * dy;
                if d2 > 1e-24 && d2 <= 4.0 * r * r {
                    let k = (r * r / d2 - 0.25).max(0.0).sqrt();
                    let (mx, my) = (c.x + 0.5 * dx, c.y + 0.5 * dy);
                    hit(Point2::new(mx - k * dy, my + k * dx));
                    hit(Point2::new(mx + k * dy, my - k * dx));
                }
                if b == a {
                    break;
                }
            }
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let len = dx.hypot(dy);
            if len > 0.0 {
                let (ox, oy) = (-dy / len * r, dx / len * r);
                circle_segment(c, r, Point2::new(a.x + ox, a.y + oy), Point2::new(b.x + ox, b.y + oy), &mut hit);
                circle_segment(c, r, Point2::new(a.x - ox, a.y - oy), Point2::new(b.x - ox, b.y - oy), &mut hit);
            }
            last = Some(b);
        }
        // 3. Classify each piece by its middle point.
        br.sort_unstable_by(f64::total_cmp);
        let cut2 = (r + PAD) * (r + PAD);
        let mut sum = 0.0;
        for w in br.windows(2) {
            if w[1] - w[0] <= 1e-12 {
                continue;
            }
            let l = 0.5 * (w[0] + w[1]);
            let f = (r * r - l * l).max(0.0).sqrt();
            let p = Point2::new(c.x + f * u.x + l * n.x, c.y + f * u.y + l * n.y);
            if self.idx.inside(p) && !pend.iter().any(|&(a, b)| reach2(a, b) && dist2_seg(p, a, b) <= cut2) {
                sum += w[1] - w[0];
            }
        }
        sum / (2.0 * r)
    }

    fn cut(&mut self, a: Point2, b: Point2) {
        self.chords.push((a, b));
        if !self.exact && self.chords.len() - self.done >= 2 * self.batch {
            self.commit(self.done + self.batch);
        }
    }

    fn mark(&mut self) -> usize {
        self.marked = true;
        self.base + self.chords.len()
    }

    /// Back to `mark`. Within the pending chords: drop them (free). Past a commit: restore the
    /// polygons saved at the first commit after the first mark, and re-commit what stays cut.
    fn undo(&mut self, mark: usize) {
        let k = mark.saturating_sub(self.base).min(self.chords.len());
        self.chords.truncate(k);
        if k >= self.done {
            return;
        }
        let Some((paths, at)) = self.snap.clone() else { return };
        self.st.deep_undos += 1;
        self.paths = paths;
        self.done = at;
        if !self.exact && k > at + self.batch {
            let upto = k - self.batch;
            let t = Instant::now();
            self.paths = self.subtract(&self.paths, &self.chords[at..upto]);
            self.st.bool_s += t.elapsed().as_secs_f64();
            self.done = upto;
        }
        self.idx.build(&self.paths);
    }

    fn keep(&mut self) {
        self.marked = false;
        self.snap = None;
        if !self.exact {
            self.commit(self.chords.len());
        }
    }

    fn clear(&self, a: Point2, b: Point2, rad: f64) -> bool {
        if self.pending().is_empty() {
            return self.idx.clear(a, b, rad);
        }
        // Pending cuts: settle a private copy first (a boolean and an index build per call).
        self.settled().1.clear(a, b, rad)
    }

    fn area(&self) -> f64 {
        let paths = if self.pending().is_empty() { self.paths.clone() } else { self.subtract(&self.paths, self.pending()) };
        paths.iter().map(clipper2_rust::area).sum::<f64>().abs() / (SCALE * SCALE)
    }

    fn bytes(&self) -> usize {
        let pb = |p: &Paths64| p.iter().map(|q| 24 + 16 * q.capacity()).sum::<usize>();
        pb(&self.paths) + self.idx.bytes() + 32 * self.chords.capacity() + self.snap.as_ref().map_or(0, |s| pb(&s.0))
    }
}
