//! polytest: the extra checks behind RESULT.md for the `poly` model (not part of run_all).
//!   polytest check <case> <a.f64> <b.f64>   brute-force the stations where two load files differ most
//!   polytest film                            does a thin film between two passes survive, and how is it read
//!   polytest revisit                         read again on a pose whose rim lies on an already-cut boundary
//!   polytest undo <case>                     mark/undo as a planner would: shallow and past-commit
//!   polytest cusps                           a lattice of plunges leaving many tiny islands
use std::time::Instant;
use stockbench::geo::{Point2, Region};
use stockbench::*;
fn p(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}
fn d2(q: Point2, a: Point2, b: Point2) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let dd = dx * dx + dy * dy;
    let t = if dd > 0.0 { (((q.x - a.x) * dx + (q.y - a.y) * dy) / dd).clamp(0.0, 1.0) } else { 0.0 };
    (a.x + t * dx - q.x).powi(2) + (a.y + t * dy - q.y).powi(2)
}
/// The measure by brute force: 200001 rim points, each tested against the stock outline and every earlier chord.
fn brute(c: &Case, i: usize) -> f64 {
    let s = c.stations[i];
    let r = c.r;
    let mut chords = Vec::new();
    for t in &c.stations[..i] {
        if t.first {
            chords.push((t.prev, t.prev));
        }
        chords.push((t.prev, t.p));
    }
    if s.first {
        chords.push((s.prev, s.prev));
    }
    let near: Vec<_> = chords.into_iter().filter(|&(a, _)| (a.x - s.p.x).hypot(a.y - s.p.y) < 2.5 * r).collect();
    let n = 200001;
    let mut hit = 0;
    for k in 0..n {
        let l = -r + 2.0 * r * (k as f64 + 0.5) / n as f64;
        let f = (r * r - l * l).sqrt();
        let q = p(s.p.x + f * s.u.x - l * s.u.y, s.p.y + f * s.u.y + l * s.u.x);
        if c.stock.contains(q) && !near.iter().any(|&(a, b)| d2(q, a, b) <= r * r) {
            hit += 1;
        }
    }
    hit as f64 / n as f64
}
fn main() {
    let a: Vec<String> = std::env::args().collect();
    match a.get(1).map(|s| s.as_str()) {
        Some("check") => {
            let c = case(&a[2]).unwrap();
            let (x, y) = (read_loads(&a[3]).unwrap(), read_loads(&a[4]).unwrap());
            let mut ord: Vec<usize> = (0..x.len()).collect();
            if a.get(5).is_some() {
                ord.sort_by(|&i, &j| (x[j] - y[j]).total_cmp(&(x[i] - y[i])));
            } else {
                ord.sort_by(|&i, &j| (x[j] - y[j]).abs().total_cmp(&(x[i] - y[i]).abs()));
            }
            for &i in ord.iter().take(6) {
                println!("station {i}: {} {:.5}  {} {:.5}  brute force {:.5}  (fractions of D)", a[3], x[i], a[4], y[i], brute(&c, i));
            }
        }
        Some("film") => {
            // Two passes along x, their swept bands `w` apart: a film of thickness w is left between them.
            for w in [0.3, 0.05, 0.001, 0.00001] {
                for deg in [0.0, 17.0] {
                    let r = 5.0;
                    let stock = Region::rect(0.0, -20.0, 60.0, 20.0).rotated(deg);
                    let mut m = make("poly", &stock, r, 0.0).unwrap();
                    let q = |x: f64, y: f64| geo::rot(p(x, y), deg);
                    for (y, x0, x1) in [(-r, -10.0, 70.0), (r + w, -10.0, 70.0)] {
                        let n = 800;
                        for k in 0..n {
                            m.cut(q(x0 + (x1 - x0) * k as f64 / n as f64, y), q(x0 + (x1 - x0) * (k + 1) as f64 / n as f64, y));
                        }
                    }
                    m.keep();
                    let film = m.area() - 2.0 * 60.0 * (20.0 - 2.0 * r) + 60.0 * w;
                    // Head-on read: the cutter travelling +y at x = 30, its rim tip 0.5 w into the film.
                    let got = m.load(q(30.0, 0.5 * w - r), geo::rot(p(0.0, 1.0), deg));
                    let want = film_exact(r - 0.5 * w, w, r);
                    println!("film {w} mm at {deg} deg: film area {:.9} mm2 (exact {:.9});  head-on read {:.6} (exact {:.6}, error {:+.4} % of D);  clear(link along the film, rad 0.4 w) = {}, clear(across it) = {}",
                        film, 60.0 * w, got, want, 100.0 * (got - want), m.clear(q(5.0, 0.5 * w), q(55.0, 0.5 * w), 0.4 * w), m.clear(q(30.0, -2.0), q(30.0, 2.0), 0.4 * w));
                }
            }
        }
        Some("revisit") => {
            // Cut a curved pass into a block and keep it; then read at stations ON the path (true load 0:
            // the rim lies on or behind the swept boundary), heading along the path and turned by +-30 deg.
            let r = 5.0;
            let stock = Region::rect(-30.0, -30.0, 30.0, 30.0);
            let mut m = make("poly", &stock, r, 0.0).unwrap();
            let at = |k: usize| { let t = 0.01 * k as f64; p(12.0 * t.cos(), 12.0 * t.sin()) };
            for k in 0..300 {
                m.cut(at(k), at(k + 1));
            }
            let mut worst = [0.0f64; 2];
            for (j, pass) in ["pending (exact capsules)", "committed (polygons)"].iter().enumerate() {
                if j == 1 {
                    m.keep();
                }
                let mut n_bad = 0;
                for k in [300usize, 299, 290, 250, 200, 150] {
                    for turn in [-30.0f64, 0.0, 30.0] {
                        let t = 0.01 * k as f64;
                        let u = geo::rot(p(-t.sin(), t.cos()), turn);
                        // Only the last station's whole leading rim is behind the cut for every heading; earlier ones for all.
                        let l = m.load(at(k), u);
                        worst[j] = worst[j].max(l);
                        n_bad += (l > 1e-6) as usize;
                    }
                }
                println!("revisit, {pass}: worst read {:.4} % of D where the true load is 0 ({} of 18 poses read > 0)", 100.0 * worst[j], n_bad);
            }
        }
        Some("undo") => {
            let c = case(&a[2]).unwrap();
            let mut m = make("poly", &c.stock, c.r, 0.0).unwrap();
            let (mut shallow, mut deep, mut ns, mut nd, mut peak, mut bad) = (0.0, 0.0, 0, 0, 0usize, 0);
            let mut walk_mark = 0;
            let mut walk_from = 0;
            for (i, s) in c.stations.iter().enumerate() {
                if s.first {
                    m.keep();
                    walk_mark = m.mark();
                    walk_from = i;
                    m.cut(s.prev, s.prev);
                }
                let k = m.mark();
                let before = m.load(s.p, s.u);
                m.cut(s.prev, s.p);
                if i % 7 == 0 {
                    // A step taken back and retried.
                    let t = Instant::now();
                    m.undo(k);
                    shallow += t.elapsed().as_secs_f64();
                    ns += 1;
                    bad += ((m.load(s.p, s.u) - before).abs() > 1e-9) as usize;
                    m.cut(s.prev, s.p);
                }
                if i - walk_from == 400 || i - walk_from == 3000 {
                    // The pass so far fails: back to its start, then cut it again.
                    let t = Instant::now();
                    m.undo(walk_mark);
                    deep += t.elapsed().as_secs_f64();
                    nd += 1;
                    for (j, t) in c.stations[walk_from..=i].iter().enumerate() {
                        if j == 0 {
                            m.cut(t.prev, t.prev);
                        }
                        m.cut(t.prev, t.p);
                    }
                    // ... and half of it taken back (a re-commit of what stays).
                    let t = Instant::now();
                    m.undo(walk_mark + 1 + (i - walk_from) / 2);
                    deep += t.elapsed().as_secs_f64();
                    nd += 1;
                    for t in &c.stations[walk_from + (i - walk_from) / 2..=i] {
                        m.cut(t.prev, t.p);
                    }
                }
                peak = peak.max(m.bytes());
            }
            println!("undo on {}: {} one-step undos {:.3} us each ({} changed the re-read load);  {} undos past a commit {:.1} us each;  peak bytes with marks live {:.2} MB;  area left {:.3} mm2",
                c.name, ns, 1e6 * shallow / ns as f64, bad, nd, 1e6 * deep / nd.max(1) as f64, peak as f64 / 1048576.0, m.area());
        }
        Some("cusps") => {
            // Plunges on a square lattice of pitch g*D: for g just under 1/sqrt(2)... each lattice cell leaves a 4-cusp star.
            for g in [0.9, 0.72, 0.7075] {
                let r = 5.0;
                let stock = Region::rect(0.0, 0.0, 200.0, 200.0);
                let mut m = make("poly", &stock, r, 0.0).unwrap();
                let t = Instant::now();
                let (mut n, pitch) = (0, 2.0 * r * g);
                let mut y = 0.0;
                while y <= 200.0 {
                    let mut x = 0.0;
                    while x <= 200.0 {
                        m.cut(p(x, y), p(x, y));
                        n += 1;
                        x += pitch;
                    }
                    y += pitch;
                }
                m.keep();
                let cut_us = 1e6 * t.elapsed().as_secs_f64() / n as f64;
                let t = Instant::now();
                let mut sum = 0.0;
                for k in 0..20000 {
                    let (x, y) = (10.0 + 180.0 * ((k * 7919) % 20000) as f64 / 20000.0, 10.0 + 180.0 * ((k * 104729) % 20000) as f64 / 20000.0);
                    sum += m.load(p(x, y), geo::rot(p(1.0, 0.0), k as f64));
                }
                println!("cusps, pitch {g} D: {n} plunges, {:.1} us/cut;  area left {:.4} mm2;  {:.2} us/read (mean load {:.4});  {:.2} MB", cut_us, m.area(), 1e6 * t.elapsed().as_secs_f64() / 20000.0, sum / 20000.0, m.bytes() as f64 / 1048576.0);
            }
        }
        _ => eprintln!("polytest check|film|revisit|undo|cusps"),
    }
}
