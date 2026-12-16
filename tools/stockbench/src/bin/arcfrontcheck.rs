//! arcfrontcheck <case> [planner] [fuzz] [inv]: replay `arcfront` and the `arcs 0` oracle side by side and compare
//! the load at every station (the design's differential replay). Fails (exit 1) on any difference over 1e-6 of D
//! high or 1e-7 low, printing the station so it can be replayed alone.
//!   planner: also read at 8 planner-shaped poses per station (the step candidates, turned by +-1/8 .. 1 of the turn).
//!   fuzz:    at random stations mark, cut ahead on arcfront only, read, undo (and the next reads must still agree);
//!            at a third of the walks, cut the whole walk on both models and undo it before replaying it.
//!   inv:     check the invariants after every cut (area, nothing inside the capsule just cut, piece ends paired).
use stockbench::arcfront::ArcFront;
use stockbench::arcs::Arcs;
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

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let c = case(&a[1]).unwrap();
    let planner = a.iter().any(|x| x == "planner");
    let fuzz = a.iter().any(|x| x == "fuzz");
    let inv = a.iter().any(|x| x == "inv");
    let mut f = ArcFront::new(&c.stock, c.r, 0.0);
    f.check = inv;
    if let Some(e) = a.iter().find_map(|x| x.strip_prefix("eps_read=")) {
        f.set_eps_read(e.parse().unwrap());
        println!("  EXPERIMENT: read threshold {e} mm instead of EPS_READ");
    }
    let mut o = Arcs::new(&c.stock, c.r, 0.0);
    let mut rng = Rng(0x9e3779b97f4a7c15);
    let (mut hi, mut lo, mut his, mut los, mut n, mut bad) = (0.0f64, 0.0f64, 0usize, 0usize, 0usize, 0usize);
    let mut exact_bad = 0usize;
    let (mut nudge_low, mut nudge_high) = (0.0f64, 0.0f64);
    let (mut coincident, mut coincident_diff, mut coincident_low) = (0usize, 0usize, 0.0f64);
    let (mut ends_bad, mut fuzzed, mut walks_undone) = (0usize, 0usize, 0usize);
    let report = |i: usize, what: &str, fl: f64, ol: f64, hi: &mut f64, lo: &mut f64, his: &mut usize, los: &mut usize, n: &mut usize, bad: &mut usize| {
        *n += 1;
        let d = fl - ol;
        if d > *hi { *hi = d; *his = i; }
        if -d > *lo { *lo = -d; *los = i; }
        if d > HIGH || -d > LOW {
            *bad += 1;
            if *bad <= 12 {
                println!("  FAIL station {i} {what}: arcfront {fl:.12} oracle {ol:.12} diff {d:+.3e}");
            }
        }
    };
    let st = &c.stations;
    let turn = 0.4 * c.r;
    let step = 0.2;
    for i in 0..st.len() {
        let s = st[i];
        if s.first {
            f.keep();
            o.keep();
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
        }
        let (fl, ol) = (f.load(s.p, s.u), o.load(s.p, s.u));
        report(i, "", fl, ol, &mut hi, &mut lo, &mut his, &mut los, &mut n, &mut bad);
        if s.exact.is_finite() && (fl - s.exact).abs() > HIGH {
            exact_bad += 1;
            if exact_bad <= 4 { println!("  station {i}: arcfront {fl:.9} exact {:.9} (oracle {ol:.9})", s.exact); }
        }
        if planner {
            for t in [-1.0, -0.5, -0.25, -0.125, 0.125, 0.25, 0.5, 1.0] {
                let da = t * step / turn;
                let chord = step * (0.5 * da).sin() / (0.5 * da);
                let m = turned(s.u, 0.5 * da);
                let q = Point2::new(s.prev.x + chord * m.x, s.prev.y + chord * m.y);
                let qu = turned(s.u, da);
                let (fl, ol) = (f.load(q, qu), o.load(q, qu));
                report(i, &format!("planner t={t}"), fl, ol, &mut hi, &mut lo, &mut his, &mut los, &mut n, &mut bad);
            }
            // Where the planner reads the start of a step: the rim exactly on the last cut's end cap. There the
            // oracle is ill-conditioned (it covers the cap by an arc about the direction to a centre 0 to 1e-15 mm
            // away, so rounding decides which half of a coincident cap is "uncovered"); the true load of the part
            // of the rim on the cap is 0 (closed capsules). Tallied apart, not failed; see the named test
            // `rim_on_old_boundary_reads_zero`. The same pose nudged 10 nm ahead is well-conditioned and compared.
            let (fl, ol) = (f.load(s.prev, s.u), o.load(s.prev, s.u));
            coincident += 1;
            if (fl - ol).abs() > HIGH {
                coincident_diff += 1;
                coincident_low = coincident_low.max(ol - fl);
            }
            let q = Point2::new(s.prev.x + 1e-3 * s.u.x, s.prev.y + 1e-3 * s.u.y);
            let (fl, ol) = (f.load(q, s.u), o.load(q, s.u));
            report(i, "at prev + 1 um", fl, ol, &mut hi, &mut lo, &mut his, &mut los, &mut n, &mut bad);
            // 10 nm ahead: the rim is nearly concentric with the cap, so the stock between them is thinner than
            // EPS_READ along a long stretch of rim. Informational: shows the size of the EPS_READ exception there.
            let q = Point2::new(s.prev.x + 1e-5 * s.u.x, s.prev.y + 1e-5 * s.u.y);
            let (fl, ol) = (f.load(q, s.u), o.load(q, s.u));
            nudge_low = nudge_low.max(ol - fl);
            nudge_high = nudge_high.max(fl - ol);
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
            let (fl, ol) = (f.load(s.p, s.u), o.load(s.p, s.u));
            report(i, "after undo", fl, ol, &mut hi, &mut lo, &mut his, &mut los, &mut n, &mut bad);
        }
        f.cut(s.prev, s.p);
        o.cut(s.prev, s.p);
        if inv {
            ends_bad += f.invariants_near(s.prev, s.p, 1e-3).1;
        }
    }
    println!(
        "case {}: {} reads, worst HIGH {:.3e} of D (station {}), worst LOW {:.3e} of D (station {}), {} over tolerance; pieces {}{}{}",
        c.name, n, hi, his, lo, los, bad, f.live_pieces(),
        if fuzz { format!("; fuzz: {fuzzed} undos, {walks_undone} whole walks undone") } else { String::new() },
        if inv { format!("; unpaired piece ends near cuts: {ends_bad}") } else { String::new() }
    );
    if planner {
        println!("  rim exactly on the last cap (not failed): {coincident} reads, {coincident_diff} differ from the oracle by > 1e-6, oracle above arcfront by at most {coincident_low:.3e}");
        println!("  rim 10 nm ahead of the last cap (not failed): worst LOW {nudge_low:.3e}, worst HIGH {nudge_high:.3e} of D");
    }
    if exact_bad > 0 {
        println!("  {exact_bad} stations differ from the exact answer by more than 1e-6 of D");
        bad += exact_bad;
    }
    if bad > 0 {
        std::process::exit(1);
    }
}
