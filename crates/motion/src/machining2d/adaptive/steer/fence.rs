//! Where the cutter's centre may stand, read fast: the exact legal region
//! (the part grown by the tool radius, opened by the minimum cutting
//! radius: `zones::Map`) with, per square, a lower bound of the distance to
//! its edge, so only points next to the edge ask the polygon itself (the
//! even-odd crossing rule, a textbook test). Ours.

use crate::geo2d::{Point2, Region};

/// The side of a square (mm).
const SIDE: f64 = 0.25;
/// Most squares held (the cap past which a region is refused).
const MAX_FENCE_CELLS: f64 = 64e6;
/// Distances are told up to this many squares.
const FAR: usize = 24;

/// The refusal of a legal region with no area: no centre of the tool fits
/// anywhere in the area. The op reads it back to name the widest piece.
pub(in crate::machining2d) const NO_LEGAL_CENTRE: &str = "there is no legal cutter centre";

pub(super) struct Fence {
    x0: f64,
    y0: f64,
    nx: usize,
    ny: usize,
    /// Per square: at least this far from the edge, inside (> 0) or
    /// outside (< 0); 0 next to it.
    near: Vec<f32>,
    /// Per row of squares: the edges that cross it.
    rows: Vec<Vec<[Point2; 2]>>,
}

impl Fence {
    pub fn new(legal: &Region) -> Result<Fence, String> {
        let Some((lo, hi)) = legal.bounds() else { return Err(NO_LEGAL_CENTRE.into()) };
        let (x0, y0) = (lo.x - SIDE, lo.y - SIDE);
        let (fx, fy) = ((hi.x - x0) / SIDE, (hi.y - y0) / SIDE);
        if !(fx.is_finite() && fy.is_finite()) {
            return Err("steered: the legal cutter centres have no finite extent".into());
        }
        if fx * fy >= MAX_FENCE_CELLS {
            return Err(format!(
                "steered: the legal cutter centres span {:.3e} fence cells of {SIDE} mm, over the cap of {MAX_FENCE_CELLS:.3e}; split the region",
                fx * fy
            ));
        }
        let (nx, ny) = (fx as usize + 2, fy as usize + 2);
        let mut f = Fence { x0, y0, nx, ny, near: vec![0.0; nx * ny], rows: vec![Vec::new(); ny] };
        let mut on = vec![false; nx * ny];
        for l in legal.loops() {
            let pts = l.points();
            for (i, &a) in pts.iter().enumerate() {
                let b = pts[(i + 1) % pts.len()];
                let (j0, j1) = (f.row(a.y.min(b.y)), f.row(a.y.max(b.y)));
                for row in &mut f.rows[j0..=j1] {
                    row.push([a, b]);
                }
                let n = ((b.x - a.x).hypot(b.y - a.y) / (0.5 * SIDE)).ceil().max(1.0) as usize;
                for k in 0..=n {
                    let t = k as f64 / n as f64;
                    let (ix, iy) = (((a.x + (b.x - a.x) * t - x0) / SIDE) as usize, f.row(a.y + (b.y - a.y) * t));
                    on[ix.min(nx - 1) + iy * nx] = true;
                }
            }
        }
        let d = distances(&on, (nx, ny), FAR);
        for (i, &d) in d.iter().enumerate() {
            // Edge and point anywhere in their squares, the edge marked
            // within half a square of where it runs.
            let gap = ((f64::from(d) - 2.0) * SIDE).max(0.0);
            let c = Point2::new(x0 + ((i % nx) as f64 + 0.5) * SIDE, y0 + ((i / nx) as f64 + 0.5) * SIDE);
            f.near[i] = if gap <= 0.0 { 0.0 } else if f.exact(c) { gap as f32 } else { -gap as f32 };
        }
        Ok(f)
    }

    fn row(&self, y: f64) -> usize {
        (((y - self.y0) / SIDE).max(0.0) as usize).min(self.ny - 1)
    }

    /// The even-odd rule on the edges of the point's row.
    fn exact(&self, p: Point2) -> bool {
        self.rows[self.row(p.y)].iter().filter(|[a, b]| (a.y <= p.y) != (b.y <= p.y) && a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y) > p.x).count() % 2 == 1
    }

    /// At least how far inside `p` is (mm; 0: inside next to the edge);
    /// `None` where it is not legal.
    pub fn depth(&self, p: Point2) -> Option<f64> {
        let (fx, fy) = ((p.x - self.x0) / SIDE, (p.y - self.y0) / SIDE);
        if !(fx >= 0.0 && fy >= 0.0 && fx < self.nx as f64 && fy < self.ny as f64) {
            return None;
        }
        let d = f64::from(self.near[fx as usize + fy as usize * self.nx]);
        if d > 0.0 || (d == 0.0 && self.exact(p)) { Some(d) } else { None }
    }

    /// Is the straight from `a` along the unit `u` legal for `len`? Read
    /// every `fine` mm next to the edge.
    pub fn ray(&self, a: Point2, u: Point2, len: f64, fine: f64) -> bool {
        let mut s = 0.0;
        loop {
            let Some(d) = self.depth(Point2::new(a.x + s * u.x, a.y + s * u.y)) else { return false };
            if s >= len {
                return true;
            }
            s = (s + d.max(fine)).min(len);
        }
    }
}

/// Per square: the distance (in squares, centre to centre, up to `far`) to
/// the nearest square that is `on`; two passes, down the columns and then
/// along the rows.
pub(super) fn distances(on: &[bool], (nx, ny): (usize, usize), far: usize) -> Vec<f32> {
    let top = far as u32 + 1;
    let mut col = vec![top; nx * ny];
    for ix in 0..nx {
        let mut d = top;
        for iy in 0..ny {
            d = if on[ix + iy * nx] { 0 } else { (d + 1).min(top) };
            col[ix + iy * nx] = d;
        }
        d = top;
        for iy in (0..ny).rev() {
            d = if on[ix + iy * nx] { 0 } else { (d + 1).min(top) };
            col[ix + iy * nx] = col[ix + iy * nx].min(d);
        }
    }
    let mut out = Vec::with_capacity(nx * ny);
    for row in col.chunks(nx.max(1)) {
        for ix in 0..nx {
            let mut best = top * top;
            let mut k = 0u32;
            while k <= far as u32 && k * k < best {
                for j in [ix.checked_sub(k as usize), Some(ix + k as usize)].into_iter().flatten() {
                    if let Some(&v) = row.get(j).filter(|v| **v < top) {
                        best = best.min(v * v + k * k);
                    }
                }
                k += 1;
            }
            out.push((best as f32).sqrt());
        }
    }
    out
}
