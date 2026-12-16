//! arcfrontcheck <case> [planner] [fuzz] [inv] [eps_read=..]: the design's differential replay.
//!
//! Replays `arcfront` and the ERODED oracle (`eroded`: the capsule union with every capsule tested at r + EPS_READ
//! and the outline inset by EPS_READ, i.e. the load on the stock eroded by EPS_READ, which is what ArcFront's read
//! means) side by side and compares the load at every read. Fails (exit 1) on any difference over 1e-6 of D high
//! or 1e-7 low, printing the station so it can be replayed alone.
//!   planner: also read at the 8 planner-shaped poses of each station (the step candidates turned by +-1/8 .. 1 of
//!            the turn) and at the start of the step (the rim exactly on the last cut's end cap).
//!   fuzz:    at random stations mark, cut ahead on arcfront only, read, undo (the next reads must still agree);
//!            at a third of the walks, cut the whole walk on both models and undo it before replaying it.
//!   inv:     check the invariants after every cut (area, nothing inside the capsule just cut, piece ends paired).
//! Also reported, not failed: the eroded oracle against the TRUE one (`arcs 0`) at the stations, with the thickest
//! true film met by the rim where the two differ (it must not exceed EPS_READ: a thicker one would be a bug).
use stockbench::arcfront::{ArcFront, EPS_READ};
use stockbench::arcs::Arcs;
use stockbench::eroded::Eroded;
use stockbench::geo::Point2;
use stockbench::*;

const HIGH: f64 = 1e-6;
const LOW: f64 = 1e-7;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
}

fn turned(u: Point2, a: f64) -> Point2 {
    let (s, c) = a.sin_cos();
    Point2::new(u.x * c - u.y * s, u.x * s + u.y * c)
}

#[derive(Default)]
struct Tally {
    n: usize,
    hi: f64,
    his: usize,
    lo: f64,
    los: usize,
    bad: usize,
}
impl Tally {
    fn add(&mut self, i: usize, what: &str, fl: f64, ol: f64) {
        self.n += 1;
        let d = fl - ol;
        if d > self.hi {
            (self.hi, self.his) = (d, i);
        }
        if -d > self.lo {
            (self.lo, self.los) = (-d, i);
        }
        if d > HIGH || -d > LOW {
            self.bad += 1;
            if self.bad <= 12 {
                println!("  FAIL station {i} {what}: arcfront {fl:.12} oracle {ol:.12} diff {d:+.3e}");
            }
        }
    }
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let c = case(&a[1]).unwrap();
    let planner = a.iter().any(|x| x == "planner");
    let fuzz = a.iter().any(|x| x == "fuzz");
    let inv = a.iter().any(|x| x == "inv");
    let mut eps = EPS_READ;
    let mut f = ArcFront::new(&c.stock, c.r, 0.0);
    f.check = inv;
    if let Some(e) = a.iter().find_map(|x| x.strip_prefix("eps_read=")) {
        eps = e.parse().unwrap();
        f.set_eps_read(eps);
        println!("  EXPERIMENT: read threshold {e} mm instead of EPS_READ");
    }
    let mut o = Eroded::new(&c.stock, c.r, eps);
    let mut t = Arcs::new(&c.stock, c.r, 0.0);
    let mut rng = Rng(0x9e3779b97f4a7c15);
    let mut tal = Tally::default();
    let (mut exact_bad, mut ends_bad, mut fuzzed, mut walks_undone) = (0usize, 0usize, 0usize, 0usize);
    // Eroded vs true oracle.
    let (mut et_n, mut et_worst, mut et_thick) = (0usize, 0.0f64, 0.0f64);
    let st = &c.stations;
    let turn = 0.4 * c.r;
    let step = 0.2;
    for i in 0..st.len() {
        let s = st[i];
        if s.first {
            f.keep();
            o.keep();
            t.keep();
            if fuzz && rng.below(3) == 0 {
                let (mf, mo) = (f.mark(), o.mark());
                let area0 = f.area();
                f.cut(s.prev, s.prev);
                o.cut(s.prev, s.prev);
                let mut j = i;
                while j < st.len() && (j == i || !st[j].first) {
                    f.cut(st[j].prev, st[j].p);
                    o.cut(st[j].prev, st[j].p);
                    j += 1;
                }
                f.undo(mf);
                o.undo(mo);
                assert_eq!(f.area(), area0, "area after undo of a whole walk");
                walks_undone += 1;
            }
            f.cut(s.prev, s.prev);
            o.cut(s.prev, s.prev);
            t.cut(s.prev, s.prev);
        }
        let (fl, ol) = (f.load(s.p, s.u), o.load(s.p, s.u));
        tal.add(i, "", fl, ol);
        // Against the closed form (true measure) where erosion does not change the answer.
        if s.exact.is_finite() && (ol - s.exact).abs() <= HIGH && (fl - s.exact).abs() > HIGH {
            exact_bad += 1;
            if exact_bad <= 4 {
                println!("  station {i}: arcfront {fl:.9} exact {:.9} (eroded oracle {ol:.9})", s.exact);
            }
        }
        // Eroded vs true.
        let tl = t.load(s.p, s.u);
        if (tl - ol).abs() > 1e-7 {
            et_n += 1;
            et_worst = et_worst.max((tl - ol).abs());
            // The thickest true film on the rim where the eroded stock is air.
            let n = Point2::new(-s.u.y, s.u.x);
            for k in 0..20000 {
                let sv = -1.0 + 2.0 * (k as f64 + 0.5) / 20000.0;
                let fv = (1.0 - sv * sv).sqrt();
                let p = Point2::new(s.p.x + c.r * (fv * s.u.x + sv * n.x), s.p.y + c.r * (fv * s.u.y + sv * n.y));
                if !o.in_eroded(p) {
                    et_thick = et_thick.max(o.true_depth(p));
                }
            }
        }
        if planner {
            for tt in [-1.0, -0.5, -0.25, -0.125, 0.125, 0.25, 0.5, 1.0] {
                let da = tt * step / turn;
                let chord = step * (0.5 * da).sin() / (0.5 * da);
                let m = turned(s.u, 0.5 * da);
                let q = Point2::new(s.prev.x + chord * m.x, s.prev.y + chord * m.y);
                let qu = turned(s.u, da);
                tal.add(i, &format!("planner t={tt}"), f.load(q, qu), o.load(q, qu));
            }
            // The start of the step: the rim exactly on the last cut's end cap.
            tal.add(i, "at prev", f.load(s.prev, s.u), o.load(s.prev, s.u));
        }
        if fuzz && rng.below(150) == 0 {
            let m = f.mark();
            let area0 = f.area();
            let k = 1 + rng.below(60) as usize;
            for j in i..(i + k).min(st.len()) {
                if j > i && st[j].first {
                    break;
                }
                f.cut(st[j].prev, st[j].p);
                let _ = f.load(st[j].p, st[j].u);
            }
            f.undo(m);
            assert_eq!(f.area(), area0, "area after undo");
            fuzzed += 1;
            tal.add(i, "after undo", f.load(s.p, s.u), o.load(s.p, s.u));
        }
        f.cut(s.prev, s.p);
        o.cut(s.prev, s.p);
        t.cut(s.prev, s.p);
        if inv {
            ends_bad += f.invariants_near(s.prev, s.p, 1e-3).1;
        }
    }
    println!(
        "case {}: {} reads, worst HIGH {:.3e} of D (station {}), worst LOW {:.3e} of D (station {}), {} over tolerance; pieces {}{}{}",
        c.name, tal.n, tal.hi, tal.his, tal.lo, tal.los, tal.bad, f.live_pieces(),
        if fuzz { format!("; fuzz: {fuzzed} undos, {walks_undone} whole walks undone") } else { String::new() },
        if inv { format!("; unpaired piece ends near cuts: {ends_bad}") } else { String::new() }
    );
    println!("  eroded vs true oracle at the stations: {et_n} differ by > 1e-7 of D, worst {et_worst:.3e} of D, thickest true film read as air {et_thick:.3e} mm");
    let mut bad = tal.bad;
    if exact_bad > 0 {
        println!("  {exact_bad} stations differ from the exact answer by more than 1e-6 of D");
        bad += exact_bad;
    }
    if et_thick > eps * (1.0 + 1e-6) {
        println!("  BUG: the eroded oracle reads air on a film thicker than the read threshold");
        bad += 1;
    }
    if bad > 0 {
        std::process::exit(1);
    }
}
