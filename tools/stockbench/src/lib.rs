//! stockbench: one interface for "the stock and the load read on it", so
//! different stock models can be compared on the same recorded tool motion.
//!
//! THE MEASURE every model must return from `load` (the planner's own, from
//! steer/overlap.rs): the cutter is a disc of radius r at `c`, travelling
//! along the unit `u`; n = (-u.y, u.x) is its left. For a lateral offset
//! l in [-r, r] the point of the LEADING half-rim across from it is
//!     p(l) = c + sqrt(r^2 - l^2) * u + l * n.
//! load = (length of the set of l whose p(l) lies in standing stock) / (2 r).
//! Against a straight wall this is the radial depth of cut over D.
//! A model may err HIGH (conservative) but should say by how much; reading
//! LOW is the unsafe direction.
//!
//! `cut(a, b)` removes the capsule of radius r about the chord a -> b.
pub mod arcfront;
pub mod arcs;
pub mod dense;
pub mod eroded;
pub mod poly;
pub mod sdf;
pub mod sparse;
pub mod geo;

use geo::{Loop, Point2, Region};

pub trait Stock {
    fn name(&self) -> String;
    /// The measure above, as a fraction of D.
    fn load(&self, c: Point2, u: Point2) -> f64;
    /// The measure, allowed to stop once it passes `most` (the planner's early exit; what is told then is only
    /// over `most`). Models without one read in full.
    fn load_upto(&self, c: Point2, u: Point2, most: f64) -> f64 {
        let _ = most;
        self.load(c, u)
    }
    /// Remove the capsule of the tool radius about a -> b.
    fn cut(&mut self, a: Point2, b: Point2);
    /// The planner takes cuts back (a pass that fails, a step retried): a place to undo to.
    fn mark(&mut self) -> usize;
    fn undo(&mut self, mark: usize);
    /// Cuts so far are final (the undo history may be dropped).
    fn keep(&mut self);
    /// Is the capsule of radius `rad` about a -> b free of stock (links, leads)?
    fn clear(&self, a: Point2, b: Point2, rad: f64) -> bool;
    /// Stock area left (mm2).
    fn area(&self) -> f64;
    /// Bytes held now.
    fn bytes(&self) -> usize;
}

/// Build a model by name. `arg` is the model's one tuning number (0: its default).
/// ADD NEW MODELS HERE.
pub fn make(model: &str, stock: &Region, r: f64, arg: f64) -> Result<Box<dyn Stock>, String> {
    match model {
        "dense" => Ok(Box::new(dense::Dense::new(stock, r, if arg > 0.0 { arg } else { 500.0 })?)),
        "arcs" => Ok(Box::new(arcs::Arcs::new(stock, r, arg))),
        "eroded" => Ok(Box::new(eroded::Eroded::new(stock, r, if arg > 0.0 { arg } else { arcfront::EPS_READ }))),
        "arcfront" => Ok(Box::new(arcfront::ArcFront::new(stock, r, arg))),
        "poly" => Ok(Box::new(poly::Poly::new(stock, r, arg)?)),
        "sparse" => Ok(Box::new(sparse::Sparse::new(stock, r, if arg > 0.0 { arg } else { 500.0 })?)),
        "sdf" | "sdfc" => Ok(Box::new(sdf::Sdf::new(stock, r, if arg > 0.0 { arg } else { 100.0 }, model == "sdfc")?)),
        _ => Err(format!("no model {model}")),
    }
}

/// One station of a replay: read the load here, heading `u`, then cut from `prev` to `p`.
#[derive(Clone, Copy, Debug)]
pub struct Station {
    pub prev: Point2,
    pub p: Point2,
    pub u: Point2,
    /// The exact load here where the case knows it (synthetic cases), else NaN.
    pub exact: f64,
    /// A new walk begins at `prev` (nothing was cut on the way to it).
    pub first: bool,
}

pub struct Case {
    pub name: String,
    pub r: f64,
    pub stock: Region,
    pub stations: Vec<Station>,
}

/// Stations along `walks`, at most `pitch` mm apart, each chord split evenly.
pub fn stations(walks: &[Vec<Point2>], pitch: f64) -> Vec<Station> {
    let mut out = Vec::new();
    for w in walks {
        let mut first = true;
        for s in w.windows(2) {
            let (a, b) = (s[0], s[1]);
            let len = (b.x - a.x).hypot(b.y - a.y);
            if len <= 1e-12 {
                continue;
            }
            let u = Point2::new((b.x - a.x) / len, (b.y - a.y) / len);
            let n = (len / pitch).ceil().max(1.0) as usize;
            let mut prev = a;
            for k in 1..=n {
                let t = len * k as f64 / n as f64;
                let p = Point2::new(a.x + t * u.x, a.y + t * u.y);
                out.push(Station { prev, p, u, exact: f64::NAN, first });
                first = false;
                prev = p;
            }
        }
    }
    out
}

/// A recorded plan: cases/<name>.txt ("r R", "loop N" + N points, "walk N" + N points).
pub fn recorded(name: &str) -> Result<Case, String> {
    let path = format!("{}/cases/{name}.txt", env!("CARGO_MANIFEST_DIR"));
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{path}: {e}"))?;
    let mut lines = text.lines();
    let (mut r, mut loops, mut walks) = (5.0, Vec::new(), Vec::new());
    while let Some(l) = lines.next() {
        let mut it = l.split_whitespace();
        let (Some(k), Some(v)) = (it.next(), it.next()) else { continue };
        if k == "r" {
            r = v.parse().map_err(|_| "bad r")?;
            continue;
        }
        let n: usize = v.parse().map_err(|_| "bad count")?;
        let mut pts = Vec::with_capacity(n);
        for _ in 0..n {
            let mut q = lines.next().ok_or("short file")?.split_whitespace();
            let x: f64 = q.next().and_then(|v| v.parse().ok()).ok_or("bad x")?;
            let y: f64 = q.next().and_then(|v| v.parse().ok()).ok_or("bad y")?;
            pts.push(Point2::new(x, y));
        }
        if k == "loop" { loops.push(Loop(pts)) } else { walks.push(pts) }
    }
    Ok(Case { name: name.into(), r, stock: Region(loops), stations: stations(&walks, 0.1) })
}

/// Synthetic cases with an exact answer. All are rotated by `deg` so no model is
/// flattered by axis-aligned geometry. Tool D = `2 r`.
///
/// wall:<ae>:<deg>   a straight wall cut at radial depth `ae` mm (exact load = ae / D
///                   once the cutter is a diameter into the cut). A thin band along a
///                   wall is this case with a small `ae` (0.05, 0.3 mm).
/// film:<t>:<deg>    a film `t` mm thick standing square across the travel, met head-on
///                   (exact load from the closed form in `film_exact`).
/// plate:<D>:<W>     scale test: a tool of diameter D, one pass along the edge of a W x W mm plate.
pub fn synthetic(spec: &str, r: f64) -> Result<Case, String> {
    let f: Vec<&str> = spec.split(':').collect();
    let num = |i: usize| f.get(i).and_then(|v| v.parse::<f64>().ok()).ok_or_else(|| format!("bad case {spec}"));
    let (kind, a, deg) = (f[0], num(1)?, num(2)?);
    let d = 2.0 * r;
    let (stock, walk): (Region, Vec<Point2>) = match kind {
        // Travel +x, the stock on the right (y < 0), the cutter's lowest point at y = -ae.
        "wall" => (Region::rect(0.0, -3.0 * d, 8.0 * d, 0.0), vec![Point2::new(-2.0 * d, r - a), Point2::new(10.0 * d, r - a)]),
        // The film spans x in [3 d, 3 d + t], far wider than the tool.
        "film" => (Region::rect(3.0 * d, -2.0 * d, 3.0 * d + a, 2.0 * d), vec![Point2::new(0.0, 0.0), Point2::new(6.0 * d, 0.0)]),
        // plate:<D>:<W>: a tool of diameter D takes one pass at 0.1464 D along the edge of a W x W plate (not rotated).
        "plate" => (Region::rect(0.0, -deg, deg, 0.0), vec![Point2::new(-2.0 * a, 0.5 * a - 0.1464 * a), Point2::new(deg + 2.0 * a, 0.5 * a - 0.1464 * a)]),
        _ => return Err(format!("no case {spec}")),
    };
    if kind == "plate" {
        let mut st = stations(&[walk], 0.1);
        for s in &mut st {
            s.exact = if s.p.x > 1.5 * a && s.p.x < deg - 1.5 * a { 0.1464 } else { f64::NAN };
        }
        return Ok(Case { name: spec.into(), r: 0.5 * a, stock, stations: st });
    }
    let mut st = stations(&[walk], 0.1);
    for s in &mut st {
        s.exact = match kind {
            // Steady once the trailing disc has left the stock's end and before the far end.
            "wall" => if s.p.x > 1.5 * d && s.p.x < 6.5 * d { a / d } else { f64::NAN },
            _ => film_exact(3.0 * d - s.p.x, a, r),
        };
    }
    for s in &mut st {
        (s.prev, s.p, s.u) = (geo::rot(s.prev, deg), geo::rot(s.p, deg), geo::rot(s.u, deg));
    }
    Ok(Case { name: spec.into(), r, stock: stock.rotated(deg), stations: st })
}

/// The exact load on a film of thickness `t` whose near face is `dist` mm ahead of the
/// cutter's centre (negative: behind it), read BEFORE the cut at this station: the rim
/// point across from l is `sqrt(r^2 - l^2)` ahead, and lies in the film where that is in
/// [dist, dist + t].
pub fn film_exact(dist: f64, t: f64, r: f64) -> f64 {
    let half = |ahead: f64| if ahead <= 0.0 { r } else if ahead >= r { 0.0 } else { (r * r - ahead * ahead).sqrt() };
    // |l| <= half(dist) puts the rim point past the near face; |l| >= half(dist + t) keeps it before the far face.
    ((half(dist) - half(dist + t)).max(0.0) * 2.0) / (2.0 * r)
}

pub fn case(name: &str) -> Result<Case, String> {
    if name.contains(':') { synthetic(name, 5.0) } else { recorded(name) }
}

pub struct Run {
    pub loads: Vec<f64>,
    pub build_s: f64,
    pub load_s: f64,
    pub cut_s: f64,
    pub bytes_peak: usize,
    pub area_left: f64,
    pub model: String,
}

/// Replay a case on a model: at each station read, then cut. `keep()` at each new walk.
pub fn replay(model: &str, arg: f64, c: &Case) -> Result<Run, String> {
    use std::time::Instant;
    let t0 = Instant::now();
    let mut m = make(model, &c.stock, c.r, arg)?;
    let build_s = t0.elapsed().as_secs_f64();
    let (mut load_s, mut cut_s, mut peak) = (0.0, 0.0, m.bytes());
    let mut loads = Vec::with_capacity(c.stations.len());
    for (i, s) in c.stations.iter().enumerate() {
        if s.first {
            m.keep();
            let t = Instant::now();
            m.cut(s.prev, s.prev);
            cut_s += t.elapsed().as_secs_f64();
        }
        let t = Instant::now();
        let l = m.load(s.p, s.u);
        let t1 = Instant::now();
        m.cut(s.prev, s.p);
        let t2 = Instant::now();
        load_s += (t1 - t).as_secs_f64();
        cut_s += (t2 - t1).as_secs_f64();
        loads.push(l);
        if i % 512 == 0 {
            peak = peak.max(m.bytes());
        }
    }
    peak = peak.max(m.bytes());
    Ok(Run { loads, build_s, load_s, cut_s, bytes_peak: peak, area_left: m.area(), model: m.name() })
}

pub fn write_loads(path: &str, v: &[f64]) -> std::io::Result<()> {
    std::fs::write(path, v.iter().flat_map(|x| x.to_le_bytes()).collect::<Vec<u8>>())
}
pub fn read_loads(path: &str) -> std::io::Result<Vec<f64>> {
    Ok(std::fs::read(path)?.chunks_exact(8).map(|c| f64::from_le_bytes(c.try_into().unwrap_or([0; 8]))).collect())
}

/// Error statistics of `x` against the reference `rf` (NaN reference entries are skipped), in % of D.
pub fn stats(x: &[f64], rf: &[f64]) -> String {
    let mut e: Vec<f64> = x.iter().zip(rf).filter(|(_, r)| r.is_finite()).map(|(a, b)| 100.0 * (a - b)).collect();
    if e.is_empty() {
        return "no reference".into();
    }
    e.sort_by(f64::total_cmp);
    let n = e.len();
    let mean = e.iter().sum::<f64>() / n as f64;
    let rms = (e.iter().map(|v| v * v).sum::<f64>() / n as f64).sqrt();
    let q = |p: f64| e[((n - 1) as f64 * p) as usize];
    format!("n {n}  low-most {:+.3}  p1 {:+.3}  mean {:+.3}  p99 {:+.3}  high-most {:+.3}  rms {:.3}  (% of D; negative = read LOW)", e[0], q(0.01), mean, q(0.99), e[n - 1], rms)
}
