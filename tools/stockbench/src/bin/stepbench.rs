//! stepbench <model> <arg> <case> [most]: per-STEP cost in the planner's read pattern.
//!
//! At each station the planner (steer/path.rs `choose`) tries about 9 candidate poses: the last turn, turns
//! stepped toward the stock with doubling widths, then a bisection. Each candidate is read three ways
//! (`load`: at its end along its own heading, at its end along the chord, at its start along the chord), each
//! with the early exit at `most` (the target, default 0.15 of D), and the step ends with one cut. This replays
//! a case that way: the candidates fan out from the station's start with the step 0.2 mm and a turn radius of
//! 0.4 r (as the planner's own), turned toward the side the station really turns, and reports the time per step
//! (reads and cut) beside the reads per step.
use stockbench::geo::Point2;
use stockbench::*;
use std::time::Instant;

fn turned(u: Point2, a: f64) -> Point2 {
    let (s, c) = a.sin_cos();
    Point2::new(u.x * c - u.y * s, u.x * s + u.y * c)
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    if a.len() < 4 {
        eprintln!("stepbench <model> <arg> <case> [most]");
        std::process::exit(2);
    }
    let arg: f64 = a[2].parse().unwrap_or(0.0);
    let most: f64 = a.get(4).and_then(|v| v.parse().ok()).unwrap_or(0.15);
    let c = case(&a[3]).unwrap();
    let mut m = make(&a[1], &c.stock, c.r, arg).unwrap();
    let (step, turn) = (0.2, 0.4 * c.r);
    // Turn fractions tried per step, relative to the last turn: the doubling search, then the bisection.
    const TRIES: [f64; 9] = [0.0, 0.0625, 0.1875, 0.4375, 0.9375, 0.6875, 0.5625, 0.5, 0.46875];
    let (mut t_reads, mut t_cuts, mut reads, mut over) = (0.0, 0.0, 0usize, 0usize);
    let mut sink = 0.0;
    let mut prev_u: Option<Point2> = None;
    for s in &c.stations {
        if s.first {
            m.keep();
            m.cut(s.prev, s.prev);
            prev_u = None;
        }
        let side = prev_u.map(|pu| if pu.x * s.u.y - pu.y * s.u.x >= 0.0 { 1.0 } else { -1.0 }).unwrap_or(1.0);
        let t = Instant::now();
        for f in TRIES {
            let da = side * f.min(1.0) * step / turn;
            let chord = step * if da.abs() > 1e-9 { (0.5 * da).sin() / (0.5 * da) } else { 1.0 };
            let mu = turned(s.u, 0.5 * da);
            let q = Point2::new(s.prev.x + chord * mu.x, s.prev.y + chord * mu.y);
            let qu = turned(s.u, da);
            let mut l = m.load_upto(q, qu, most);
            reads += 1;
            for (pp, uu) in [(q, mu), (s.prev, mu)] {
                if l > most {
                    break;
                }
                l = l.max(m.load_upto(pp, uu, most));
                reads += 1;
            }
            over += (l > most) as usize;
            sink += l;
        }
        let t1 = Instant::now();
        m.cut(s.prev, s.p);
        let t2 = Instant::now();
        t_reads += (t1 - t).as_secs_f64();
        t_cuts += (t2 - t1).as_secs_f64();
        prev_u = Some(s.u);
    }
    let n = c.stations.len() as f64;
    println!(
        "{} | case {} | steps {} | {:.1} reads/step ({:.0} % of candidates over {most}) | reads {:.2} us/step ({:.2} us/read) | cut {:.2} us/step | step {:.2} us | total {:.2} s (checksum {:.3})",
        m.name(), c.name, c.stations.len(), reads as f64 / n, 100.0 * over as f64 / (9.0 * n),
        1e6 * t_reads / n, 1e6 * t_reads / reads as f64, 1e6 * t_cuts / n, 1e6 * (t_reads + t_cuts) / n, t_reads + t_cuts, sink
    );
}
