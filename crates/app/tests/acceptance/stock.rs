//! The checker's own stock: a grid of column tops over the fixture's
//! polygons, cut by the exact swept disc of each feed, and the distance
//! transform that says what a legal centre can reach. It shares no code
//! with the planner's raster, the measuring stock or the verifier's.
//! Provenance: a column (Z-map) stock model, machining textbook material;
//! the exact distance transform is Felzenszwalb and Huttenlocher,
//! "Distance Transforms of Sampled Functions" (2012).

use super::fixture::Fixture;
use super::geom::{P2, inside, pt_seg, edges};

/// The cell (mm): 1% of the suite's tool. The load reading errs by one.
pub const CELL: f64 = 0.1;

/// Height slack (mm) for "stock stands above this".
pub const Z_EPS: f64 = 1e-3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Is {
    /// No material, or material already cut to the plane.
    Open,
    /// The part: never to be cut.
    Wall,
    Stock,
}

/// Stock met by a disc ([`Stock::met`]).
#[derive(Clone, Copy, Debug)]
pub struct Met {
    pub p: P2,
    pub over: f64,
    pub into: f64,
}

pub struct Stock {
    x0: f64,
    y0: f64,
    nx: usize,
    ny: usize,
    /// The column tops; minus infinity where there never was stock.
    top: Vec<f64>,
    wall: Vec<bool>,
}

impl Stock {
    /// The stock of `f` before the operation: its outline (the selected
    /// contour under decision DA) less the part, with air round it.
    pub fn of(f: &Fixture) -> Self {
        let outline = f.stock_outline();
        let m = 2.5 * f.tool_d;
        let lo = outline.iter().chain(&f.part.wall).fold((f64::MAX, f64::MAX), |l, p| (l.0.min(p.0), l.1.min(p.1)));
        let hi = outline.iter().chain(&f.part.wall).fold((f64::MIN, f64::MIN), |l, p| (l.0.max(p.0), l.1.max(p.1)));
        let n = |a: f64, b: f64| ((b - a + 2.0 * m) / CELL).ceil() as usize;
        let mut s = Stock { x0: lo.0 - m, y0: lo.1 - m, nx: n(lo.0, hi.0), ny: n(lo.1, hi.1), top: Vec::new(), wall: Vec::new() };
        s.wall = (0..s.nx * s.ny).map(|i| f.in_wall(s.center(i))).collect();
        s.top = (0..s.nx * s.ny).map(|i| if !s.wall[i] && inside(&outline, s.center(i)) { f.top_at(s.center(i)) } else { f64::NEG_INFINITY }).collect();
        s
    }

    pub fn center(&self, i: usize) -> P2 {
        (self.x0 + ((i % self.nx) as f64 + 0.5) * CELL, self.y0 + ((i / self.nx) as f64 + 0.5) * CELL)
    }

    pub fn cells(&self) -> usize {
        self.top.len()
    }

    pub fn top(&self, i: usize) -> f64 {
        self.top[i]
    }

    fn index(&self, p: P2) -> Option<usize> {
        let (x, y) = (((p.0 - self.x0) / CELL).floor(), ((p.1 - self.y0) / CELL).floor());
        (x >= 0.0 && y >= 0.0 && x < self.nx as f64 && y < self.ny as f64).then(|| y as usize * self.nx + x as usize)
    }

    /// What stands at `p` over the plane `z`.
    pub fn at(&self, p: P2, z: f64) -> Is {
        match self.index(p) {
            Some(i) if self.wall[i] => Is::Wall,
            Some(i) if self.top[i] > z + Z_EPS => Is::Stock,
            _ => Is::Open,
        }
    }

    /// Each run of cells whose centres a disc of radius `r` covers on its
    /// way from `a` to `b` (one run a row: the swept area is convex).
    pub fn swept(&self, a: P2, b: P2, r: f64, mut f: impl FnMut(std::ops::Range<usize>)) {
        let row = |y: f64| ((y - self.y0) / CELL - 0.5).clamp(-1.0, self.ny as f64);
        let (j0, j1) = (row(a.1.min(b.1) - r).ceil().max(0.0) as usize, row(a.1.max(b.1) + r).floor());
        if j1 < 0.0 {
            return;
        }
        let len = (b.0 - a.0).hypot(b.1 - a.1);
        let (ux, uy) = if len > 1e-12 { ((b.0 - a.0) / len, (b.1 - a.1) / len) } else { (1.0, 0.0) };
        for j in j0..=(j1 as usize).min(self.ny - 1) {
            let y = self.y0 + (j as f64 + 0.5) * CELL;
            let (mut lo, mut hi) = (f64::MAX, f64::MIN);
            for c in [a, b] {
                let h2 = r * r - (y - c.1) * (y - c.1);
                if h2 >= 0.0 {
                    (lo, hi) = (lo.min(c.0 - h2.sqrt()), hi.max(c.0 + h2.sqrt()));
                }
            }
            // The band between the two discs: 0 <= along <= len and
            // |across| <= r, each linear in x on this row.
            let (mut bl, mut bh) = (f64::MIN, f64::MAX);
            for (k, c, l, h) in [(ux, (y - a.1) * uy, 0.0, len), (-uy, (y - a.1) * ux, -r, r)] {
                if k.abs() < 1e-12 {
                    if c < l || c > h {
                        (bl, bh) = (1.0, 0.0);
                    }
                } else {
                    let (p, q) = (a.0 + (l - c) / k, a.0 + (h - c) / k);
                    (bl, bh) = (bl.max(p.min(q)), bh.min(p.max(q)));
                }
            }
            if bl <= bh {
                (lo, hi) = (lo.min(bl), hi.max(bh));
            }
            let i0 = ((lo - self.x0) / CELL - 0.5).ceil().max(0.0);
            let i1 = ((hi - self.x0) / CELL - 0.5).floor().min(self.nx as f64 - 1.0);
            if i0 <= i1 {
                f(j * self.nx + i0 as usize..j * self.nx + i1 as usize + 1);
            }
        }
    }

    /// Cut the stock under a disc of radius `r` from `a` to `b` down to `z`.
    pub fn cut(&mut self, a: P2, b: P2, r: f64, z: f64) {
        let mut runs = Vec::new();
        self.swept(a, b, r, |c| runs.push(c));
        for c in runs {
            for t in &mut self.top[c] {
                *t = t.min(z);
            }
        }
    }

    /// The stock over `z` that a disc of radius `r` meets from `a` to `b`,
    /// where it reaches furthest into the disc: where, how far it stands
    /// over `z`, and how far it reaches in from the rim.
    pub fn met(&self, a: P2, b: P2, r: f64, z: f64) -> Option<Met> {
        let mut best: Option<Met> = None;
        self.swept(a, b, r, |c| {
            for i in c {
                let over = self.top[i] - z;
                if over > Z_EPS {
                    let p = self.center(i);
                    let into = r - pt_seg(p, a, b);
                    if best.is_none_or(|w| into > w.into) {
                        best = Some(Met { p, over, into });
                    }
                }
            }
        });
        best
    }

    /// The cells a disc of radius `r` covers from a legal centre: one at
    /// `r` (and the stock to leave) or more from the part and, with `bend`, on a path that never
    /// turns tighter than that radius (the legal set opened by it).
    pub fn reach(&self, f: &Fixture, r: f64, bend: Option<f64>) -> Vec<bool> {
        let walls = f.walls();
        let off = r + f.leave;
        let legal: Vec<bool> = (0..self.cells())
            .map(|i| {
                let p = self.center(i);
                !self.wall[i] && walls.iter().flat_map(|l| edges(l)).all(|(a, b)| pt_seg(p, a, b) >= off)
            })
            .collect();
        let legal = match bend {
            Some(b) => {
                let not: Vec<bool> = legal.iter().map(|l| !l).collect();
                let deep: Vec<bool> = self.within(&not, b).iter().map(|n| !n).collect();
                self.within(&deep, b)
            }
            None => legal,
        };
        // Half a cell for the nearest legal centre being one of the grid.
        self.within(&legal, r + 0.5 * CELL)
    }

    /// The cells whose centre is within `r` of a cell centre of `set`.
    fn within(&self, set: &[bool], r: f64) -> Vec<bool> {
        let far = ((self.nx + self.ny) * (self.nx + self.ny)) as f64;
        let mut d: Vec<f64> = set.iter().map(|&s| if s { 0.0 } else { far }).collect();
        let mut line = Vec::new();
        for x in 0..self.nx {
            line.clear();
            line.extend((0..self.ny).map(|y| d[y * self.nx + x]));
            for (y, v) in lower_envelope(&line).into_iter().enumerate() {
                d[y * self.nx + x] = v;
            }
        }
        for row in d.chunks_mut(self.nx) {
            let v = lower_envelope(row);
            row.copy_from_slice(&v);
        }
        d.iter().map(|&v| v * CELL * CELL <= r * r + 1e-9).collect()
    }
}

/// One pass of the squared distance transform: `min over q of (p-q)^2 + f[q]`.
fn lower_envelope(f: &[f64]) -> Vec<f64> {
    let n = f.len();
    let meet = |q: usize, v: usize| ((f[q] + (q * q) as f64) - (f[v] + (v * v) as f64)) / (2.0 * (q as f64 - v as f64));
    let (mut v, mut z) = (vec![0usize], vec![f64::NEG_INFINITY]);
    for q in 1..n {
        let mut s = meet(q, v[v.len() - 1]);
        while v.len() > 1 && s <= z[z.len() - 1] {
            v.pop();
            z.pop();
            s = meet(q, v[v.len() - 1]);
        }
        v.push(q);
        z.push(s);
    }
    let mut k = 0;
    (0..n)
        .map(|p| {
            while k + 1 < v.len() && z[k + 1] < p as f64 {
                k += 1;
            }
            (p as f64 - v[k] as f64).powi(2) + f[v[k]]
        })
        .collect()
}
