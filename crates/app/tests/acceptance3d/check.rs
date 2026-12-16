//! The 3D Adaptive checker: judges a posted path against the part mesh and
//! the fixture's asks alone. It shares no code with the planner or the stock
//! simulation: its own part columns (ray hits of the mesh), its own sweep of
//! a flat cutter over a height grid, its own ideal reach (the grey opening
//! of the part's top by the cutter disc), and its own level schedule.
//! Provenance: our own acceptance laws; no vendor material consulted.

use camcraft_app::cl::{MoveKind, Toolpath};
use camcraft_app::geometry::{Mesh, Point3};

/// What a check judges.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Check {
    /// No move puts the cutter into the part.
    PartClear,
    /// No move puts the cutter under an overhang (part material that starts
    /// above the cutter's bottom in its column).
    Overhang,
    /// No rapid runs through standing stock.
    LinkClear,
    /// Where the cutter can reach, the stock left above the ideal reach is
    /// at most one fine step (one coarse step with fines off).
    Stair,
    /// The cutting levels come slab by slab: coarse, then fines upward.
    Order,
    /// Fine levels go down in air, never into stock.
    DescentInAir,
}

/// The heights and steps a fixture asks.
#[derive(Clone, Copy, Debug)]
pub struct Asked {
    pub top: f64,
    pub bottom: f64,
    pub coarse: f64,
    pub fine: f64,
    pub radial: f64,
    pub axial: f64,
    pub r: f64,
}

/// The checker's grid: the stock box in XY at `cell` mm.
pub struct Grid {
    pub x0: f64,
    pub y0: f64,
    pub cell: f64,
    pub nx: usize,
    pub ny: usize,
    /// Per column, the part's solid intervals (bottom, top), sorted.
    pub part: Vec<Vec<(f64, f64)>>,
    /// Per column, the stock top after the moves swept so far.
    pub stock: Vec<f64>,
}

pub const CELL: f64 = 0.25;
/// Slack for a cutter that rides the part tangentially (mm).
const TOUCH: f64 = 0.02;
const Z_TOL: f64 = 0.01;

impl Grid {
    pub fn new(part: &Mesh, stock: (f64, f64, f64), cell: f64) -> Grid {
        let (x0, y0) = (-0.5 * stock.0, -0.5 * stock.1);
        let nx = (stock.0 / cell).round() as usize;
        let ny = (stock.1 / cell).round() as usize;
        let mut hits: Vec<Vec<(f64, bool)>> = vec![Vec::new(); nx * ny];
        for t in part.facets.iter() {
            let (a, b, c) = (t.a, t.b, t.c);
            let nz = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            if nz.abs() < 1e-12 {
                continue; // vertical: no vertical ray crosses it
            }
            let lo_x = a.x.min(b.x).min(c.x);
            let hi_x = a.x.max(b.x).max(c.x);
            let lo_y = a.y.min(b.y).min(c.y);
            let hi_y = a.y.max(b.y).max(c.y);
            let ix0 = (((lo_x - x0) / cell).floor().max(0.0)) as usize;
            let ix1 = ((((hi_x - x0) / cell).ceil()) as usize).min(nx);
            let iy0 = (((lo_y - y0) / cell).floor().max(0.0)) as usize;
            let iy1 = ((((hi_y - y0) / cell).ceil()) as usize).min(ny);
            for iy in iy0..iy1 {
                for ix in ix0..ix1 {
                    let (qx, qy) = (x0 + (ix as f64 + 0.5) * cell, y0 + (iy as f64 + 0.5) * cell);
                    if let Some(z) = through(a, b, c, qx, qy) {
                        hits[iy * nx + ix].push((z, nz > 0.0));
                    }
                }
            }
        }
        let part = hits
            .into_iter()
            .map(|mut h| {
                h.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.cmp(&q.1)));
                // A ray down a shared edge meets both faces: one hit each.
                h.dedup_by(|p, q| (p.0 - q.0).abs() < 1e-7 && p.1 == q.1);
                // Down-facing hit opens material, up-facing closes it.
                let mut out = Vec::new();
                let mut open: Option<f64> = None;
                for (z, up) in h {
                    match (up, open) {
                        (false, None) => open = Some(z),
                        (true, Some(lo)) => {
                            out.push((lo, z));
                            open = None;
                        }
                        _ => {}
                    }
                }
                out
            })
            .collect();
        Grid { x0, y0, cell, nx, ny, part, stock: vec![stock.2; nx * ny] }
    }

    pub fn center(&self, k: usize) -> (f64, f64) {
        (self.x0 + ((k % self.nx) as f64 + 0.5) * self.cell, self.y0 + ((k / self.nx) as f64 + 0.5) * self.cell)
    }

    /// The part's top in a column, or `floor` where there is none.
    pub fn part_top(&self, k: usize, floor: f64) -> f64 {
        self.part[k].last().map_or(floor, |iv| iv.1.max(floor))
    }

    /// The columns whose centres lie within `r` of (x, y).
    fn disc(&self, x: f64, y: f64, r: f64, out: &mut Vec<usize>) {
        out.clear();
        let ix0 = (((x - r - self.x0) / self.cell).floor().max(0.0)) as usize;
        let iy0 = (((y - r - self.y0) / self.cell).floor().max(0.0)) as usize;
        let ix1 = ((((x + r - self.x0) / self.cell).ceil()).max(0.0) as usize).min(self.nx);
        let iy1 = ((((y + r - self.y0) / self.cell).ceil()).max(0.0) as usize).min(self.ny);
        for iy in iy0..iy1 {
            for ix in ix0..ix1 {
                let (cx, cy) = (self.x0 + (ix as f64 + 0.5) * self.cell, self.y0 + (iy as f64 + 0.5) * self.cell);
                if (cx - x).powi(2) + (cy - y).powi(2) <= r * r {
                    out.push(iy * self.nx + ix);
                }
            }
        }
    }
}

/// Z of the plane of triangle `abc` over (x, y) when (x, y) is inside it.
fn through(a: Point3, b: Point3, c: Point3, x: f64, y: f64) -> Option<f64> {
    let d = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
    let l1 = ((b.y - c.y) * (x - c.x) + (c.x - b.x) * (y - c.y)) / d;
    let l2 = ((c.y - a.y) * (x - c.x) + (a.x - c.x) * (y - c.y)) / d;
    let l3 = 1.0 - l1 - l2;
    let e = -1e-9;
    (l1 >= e && l2 >= e && l3 >= e).then(|| l1 * a.z + l2 * b.z + l3 * c.z)
}

/// The levels the fixture asks, in cut order, worked out here on their own:
/// coarse levels from Top Z down by the coarse step (Top Z never a level, the
/// last at Bottom Z), each followed by its fine levels upward.
pub fn levels(a: &Asked) -> Vec<(f64, bool)> {
    let mut coarse = Vec::new();
    let mut z = a.top - a.coarse;
    while z > a.bottom + 1e-9 {
        coarse.push(z);
        z -= a.coarse;
    }
    coarse.push(a.bottom);
    let mut out = Vec::new();
    let mut slab_top = a.top;
    for zk in coarse {
        out.push((zk, false));
        if a.fine > 0.0 && a.fine < a.coarse {
            let mut i = 1.0;
            while zk + i * a.fine < slab_top - 0.1 * a.fine {
                out.push((zk + i * a.fine, true));
                i += 1.0;
            }
        }
        slab_top = zk;
    }
    out
}

/// One fault a check found.
#[derive(Clone, Debug)]
pub struct Fault {
    pub check: Check,
    pub what: String,
}

/// Every fault of `path`, and the grid after the whole path (for the heat
/// map and the stair numbers).
pub fn judge(path: &Toolpath, part: &Mesh, stock: (f64, f64, f64), a: &Asked) -> (Vec<Fault>, Grid, Vec<f64>) {
    let mut g = Grid::new(part, stock, CELL);
    let mut faults: Vec<Fault> = Vec::new();
    let mut seen = std::collections::BTreeSet::new();
    let mut push = |faults: &mut Vec<Fault>, check: Check, what: String| {
        if seen.insert((check as u8, what.clone())) && faults.iter().filter(|f| f.check == check).count() < 5 {
            faults.push(Fault { check, what });
        }
    };
    let lv = levels(a);
    let fine_at = |z: f64| lv.iter().any(|(l, f)| *f && (l - z).abs() < 1e-3);
    let mut disc = Vec::new();
    let r_in = a.r - TOUCH;
    for m in &path.moves {
        let rapid = m.kind == MoveKind::Rapid;
        let down = m.to.z < m.from.z - 1e-6;
        for (p, q) in m.segments3(0.005) {
            let len = ((q.x - p.x).powi(2) + (q.y - p.y).powi(2) + (q.z - p.z).powi(2)).sqrt();
            let n = ((len / (0.5 * CELL)).ceil() as usize).max(1);
            for s in 0..=n {
                let t = s as f64 / n as f64;
                let (x, y, z) = (p.x + (q.x - p.x) * t, p.y + (q.y - p.y) * t, p.z + (q.z - p.z) * t);
                g.disc(x, y, r_in, &mut disc);
                for &k in &disc {
                    for &(lo, hi) in &g.part[k] {
                        if hi > z + Z_TOL {
                            let (cx, cy) = g.center(k);
                            if lo <= z + Z_TOL {
                                push(&mut faults, Check::PartClear, format!("the cutter at ({x:.2}, {y:.2}, {z:.3}) is in the part at ({cx:.2}, {cy:.2})"));
                            } else {
                                push(&mut faults, Check::Overhang, format!("the cutter at ({x:.2}, {y:.2}, {z:.3}) is under the part at ({cx:.2}, {cy:.2}), which starts at {lo:.3}"));
                            }
                        }
                    }
                    if rapid && g.stock[k] > z + Z_TOL {
                        let (cx, cy) = g.center(k);
                        push(&mut faults, Check::LinkClear, format!("a rapid at ({x:.2}, {y:.2}, {z:.3}) runs through stock standing to {:.3} at ({cx:.2}, {cy:.2})", g.stock[k]));
                    }
                    if !rapid && down && fine_at(m.to.z) && g.stock[k] > z + 0.05 {
                        push(&mut faults, Check::DescentInAir, format!("a descent to the fine level {:.3} enters stock at ({x:.2}, {y:.2}, {z:.3})", m.to.z));
                    }
                }
                if !rapid {
                    g.disc(x, y, a.r, &mut disc);
                    for &k in &disc {
                        if z < g.stock[k] {
                            g.stock[k] = z;
                        }
                    }
                }
            }
        }
    }
    // Order: the cutting levels as they come, consecutive repeats folded.
    let mut order: Vec<f64> = Vec::new();
    for m in path.moves.iter().filter(|m| m.kind == MoveKind::Feed && (m.from.z - m.to.z).abs() < 1e-9) {
        if let Some((l, _)) = lv.iter().find(|(l, _)| (l - m.to.z).abs() < 1e-3) {
            if order.last().is_none_or(|o| (o - l).abs() > 1e-9) {
                order.push(*l);
            }
        }
    }
    let mut at = 0usize;
    for z in &order {
        match lv.iter().skip(at).position(|(l, _)| (l - z).abs() < 1e-9) {
            Some(i) => at += i + 1,
            None => push(&mut faults, Check::Order, format!("the level {z:.3} comes out of order: {order:?}")),
        }
    }
    for (l, fine) in &lv {
        if !fine && !order.iter().any(|z| (z - l).abs() < 1e-9) {
            push(&mut faults, Check::Order, format!("the coarse level {l:.3} is never cut: {order:?}"));
        }
    }
    // Stair: the stock left above the ideal reach of the cutter.
    let reach = ideal_reach(&g, a);
    let step = if a.fine > 0.0 && a.fine < a.coarse { a.fine } else { a.coarse };
    let bound = step + 2.0 * CELL;
    let mut left = vec![0.0; g.stock.len()];
    let mut worst: Option<(f64, usize)> = None;
    for k in 0..g.stock.len() {
        let l = g.stock[k] - reach[k];
        left[k] = l;
        if worst.is_none_or(|(w, _)| l > w) {
            worst = Some((l, k));
        }
    }
    if let Some((w, k)) = worst
        && w > bound
    {
        let (cx, cy) = g.center(k);
        push(&mut faults, Check::Stair, format!("{w:.3} mm stands over the cutter's reach at ({cx:.2}, {cy:.2}), over the {bound:.3} mm bound"));
    }
    (faults, g, left)
}

/// How far off a wall the ideal cutter is held, past the radial allowance:
/// two cells, so a film the planner leaves on a wall (its rest film and the
/// grid's own half cell) does not read as a stair.
pub const WALL_TOL: f64 = 2.0 * CELL;

/// The lowest a flat cutter of radius `r` can bring its bottom over each
/// column without entering the part grown by the allowances: the grey
/// opening of the part's top (raised by the axial allowance, held the
/// radial allowance off) by the disc, floored at Bottom Z.
pub fn ideal_reach(g: &Grid, a: &Asked) -> Vec<f64> {
    let n = g.nx * g.ny;
    let top: Vec<f64> = (0..n).map(|k| if g.part[k].is_empty() { a.bottom } else { (g.part_top(k, a.bottom) + a.axial).max(a.bottom) }).collect();
    let offsets = |rad: f64| {
        let m = (rad / g.cell).ceil() as i64;
        let mut v = Vec::new();
        for dy in -m..=m {
            for dx in -m..=m {
                if ((dx * dx + dy * dy) as f64) * g.cell * g.cell <= rad * rad {
                    v.push((dx, dy));
                }
            }
        }
        v
    };
    let filter = |src: &[f64], rad: f64, max: bool| -> Vec<f64> {
        let off = offsets(rad);
        let mut out = vec![0.0; n];
        for iy in 0..g.ny as i64 {
            for ix in 0..g.nx as i64 {
                let mut acc = if max { f64::MIN } else { f64::MAX };
                for (dx, dy) in &off {
                    let (x, y) = (ix + dx, iy + dy);
                    if x < 0 || y < 0 || x >= g.nx as i64 || y >= g.ny as i64 {
                        // Past the stock box: open air at Bottom Z for the
                        // cutter's sit, no reach to give for its sweep.
                        if max {
                            acc = acc.max(a.bottom);
                        }
                        continue;
                    }
                    let v = src[(y as usize) * g.nx + x as usize];
                    acc = if max { acc.max(v) } else { acc.min(v) };
                }
                out[(iy as usize) * g.nx + ix as usize] = acc;
            }
        }
        out
    };
    // Where the cutter's centre can sit: the highest part under its disc
    // (held the radial allowance off), then every column it covers.
    let sit = filter(&top, a.r + a.radial + WALL_TOL, true);
    filter(&sit, a.r, false)
}
