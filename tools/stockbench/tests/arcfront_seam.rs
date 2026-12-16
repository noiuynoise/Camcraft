//! What ArcFront adds for the planner's stock seam (`steer/stock.rs` on branch steer/stock-seam): cuts of any
//! radius, `load_upto` with its early exit and a cutter radius of its own, `at`, the cleared area per cut, and the
//! squares rasterised from the front; plus the advisor's drift test for repeated micron re-walks. Reads and point
//! tests are checked against the eroded oracle.
use stockbench::arcfront::{ArcFront, EPS_READ};
use stockbench::eroded::Eroded;
use stockbench::geo::{Point2, Region};
use stockbench::Stock;
use std::f64::consts::{PI, TAU};

const R: f64 = 5.0;

fn p(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}
fn dir(a: f64) -> Point2 {
    p(a.cos(), a.sin())
}
struct Rng(u64);
impl Rng {
    fn f(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}
fn check_read(f: &ArcFront, o: &Eroded, c: Point2, u: Point2, what: &str) {
    let (fl, ol) = (f.load(c, u), o.load(c, u));
    let d = fl - ol;
    assert!(d <= 1e-6 && d >= -1e-7, "{what}: at {c:?} {u:?}: arcfront {fl:.12} oracle {ol:.12} ({d:+.3e})");
}

/// A state with some history: a few walks and bores on a plate with a hole.
fn carved() -> (ArcFront, Eroded) {
    let region = Region(vec![
        stockbench::geo::Loop(vec![p(-40.0, -30.0), p(40.0, -30.0), p(40.0, 30.0), p(-40.0, 30.0)]),
        stockbench::geo::Loop(vec![p(-5.0, -5.0), p(-5.0, 4.0), p(6.0, 3.0)]),
    ]);
    let mut f = ArcFront::of(&region, R, 0.0);
    f.check = true;
    let mut o = Eroded::new(&region, R, EPS_READ);
    let mut rng = Rng(0x1234_5678_9abc_def1);
    for w in 0..6 {
        let mut q = p(-35.0 + 60.0 * rng.f(), -25.0 + 50.0 * rng.f());
        let mut h = TAU * rng.f();
        f.cut_rad(q, q, R);
        o.cut_rad(q, q, R);
        for _ in 0..120 {
            h += 0.08 * (rng.f() - 0.5) + if w % 2 == 0 { 0.01 } else { -0.01 };
            let n = p(q.x + 0.2 * h.cos(), q.y + 0.2 * h.sin());
            f.cut_rad(q, n, R);
            o.cut_rad(q, n, R);
            q = n;
        }
    }
    f.assert_sound();
    (f, o)
}

/// The advisor's drift test: 50 laps over the same path, each 2 to 5 microns off the last.
#[test]
fn rewalk_laps_do_not_drift() {
    let region = Region::rect(-60.0, -60.0, 60.0, 60.0);
    let mut f = ArcFront::of(&region, R, 0.0);
    f.check = true;
    let mut o = Eroded::new(&region, R, EPS_READ);
    let path = |dy: f64| -> Vec<Point2> { (0..=120).map(|k| { let x = -12.0 + 0.2 * k as f64; p(x, 0.5 * (0.25 * x).sin() + dy) }).collect() };
    // The first laps cut the envelope (offsets -3 and +5 microns); every later lap lies inside it, 2 to 5 microns
    // from the lap before, so the stock must not change any more.
    let mut rng = Rng(42);
    let mut offs = vec![0.0, 5e-6, -3e-6];
    while offs.len() < 50 {
        let last = *offs.last().unwrap();
        let next: f64 = -3e-6 + 8e-6 * rng.f();
        if (next - last).abs() >= 2e-6 && (next - last).abs() <= 5e-6 {
            offs.push(next);
        }
    }
    let (mut pieces, mut areas) = (Vec::new(), Vec::new());
    for lap in 0..50 {
        let mut w = path(offs[lap]);
        if lap % 2 == 1 {
            w.reverse();
        }
        f.keep();
        f.cut(w[0], w[0]);
        o.cut(w[0], w[0]);
        for s in w.windows(2) {
            f.cut(s[0], s[1]);
            o.cut(s[0], s[1]);
            let (inside, unpaired) = f.invariants_near(s[0], s[1], 1e-3);
            assert_eq!((inside, unpaired), (0, 0), "lap {lap}: invariants near {:?}", s[1]);
        }
        pieces.push(f.live_pieces());
        areas.push(f.area());
    }
    let settled = areas[3];
    for (lap, a) in areas.iter().enumerate().skip(3) {
        assert!((a - settled).abs() < 1e-9, "lap {lap}: area {a} drifted from {settled} ({:+.3e})", a - settled);
    }
    assert!((f.area() - f.area_full()).abs() < 1e-7);
    let (p10, pmax) = (pieces[10], *pieces[10..].iter().max().unwrap());
    assert!(pmax <= p10 + p10 / 20 + 8, "piece count grows: {p10} at lap 10, {pmax} at most after ({pieces:?})");
    println!("pieces per lap {pieces:?}");
    for k in 0..40 {
        let c = p(-14.0 + 0.7 * k as f64, 0.3);
        check_read(&f, &o, c, dir(0.4 * k as f64), "after 50 laps");
    }
    f.assert_sound();
}

/// Bores and capsules of a radius other than the model's r (the planner cuts r + rh for helix entries).
#[test]
fn cuts_of_any_radius() {
    let region = Region::rect(-50.0, -50.0, 50.0, 50.0);
    let mut f = ArcFront::of(&region, R, 0.0);
    f.check = true;
    let mut o = Eroded::new(&region, R, EPS_READ);
    let a0 = f.area();
    let cleared = f.cut_rad(p(0.0, 0.0), p(0.0, 0.0), 7.5);
    o.cut_rad(p(0.0, 0.0), p(0.0, 0.0), 7.5);
    assert!((cleared - PI * 7.5 * 7.5).abs() < 1e-9 && (a0 - f.area() - cleared).abs() < 1e-12);
    // A walk of r from inside the bore out, chained to the bore's centre (the bore is the larger disc).
    let mut q = p(0.0, 0.0);
    for k in 1..=80 {
        let n = p(0.2 * k as f64, 0.05 * k as f64);
        f.cut_rad(q, n, R);
        o.cut_rad(q, n, R);
        q = n;
    }
    // A smaller bore and a capsule of radius 3 crossing everything.
    f.cut_rad(p(-20.0, 10.0), p(-20.0, 10.0), 2.0);
    o.cut_rad(p(-20.0, 10.0), p(-20.0, 10.0), 2.0);
    f.cut_rad(p(-30.0, -20.0), p(25.0, 22.0), 3.0);
    o.cut_rad(p(-30.0, -20.0), p(25.0, 22.0), 3.0);
    let mut rng = Rng(77);
    for _ in 0..400 {
        let c = p(-45.0 + 90.0 * rng.f(), -45.0 + 90.0 * rng.f());
        let u = dir(TAU * rng.f());
        check_read(&f, &o, c, u, "radius mix");
        // A cutter of another radius reading the same stock.
        let (fl, ol) = (f.load_upto_r(c, u, 3.0, f64::INFINITY), o.load_r(c, u, 3.0));
        assert!(fl - ol <= 1e-6 && ol - fl <= 1e-7, "r = 3 read at {c:?}: {fl} vs {ol}");
    }
    f.assert_sound();
}

/// `load_upto`: the full load when it is at most `most`; over `most` (and at most the full load) when it is not.
#[test]
fn load_upto_early_exit() {
    let (f, _) = carved();
    let mut rng = Rng(5);
    let mut cut_short = 0;
    for _ in 0..3000 {
        let c = p(-40.0 + 80.0 * rng.f(), -30.0 + 60.0 * rng.f());
        let u = dir(TAU * rng.f());
        let full = f.load(c, u);
        for most in [0.0, 0.01, 0.1, 0.3, full - 1e-9, full, full + 1e-9, 1.0] {
            let v = f.load_upto(c, u, most);
            if full <= most {
                assert_eq!(v, full);
            } else {
                assert!(v > most && v <= full + 1e-12, "load_upto({most}) = {v}, full {full}");
                cut_short += (v < full) as usize;
            }
        }
    }
    assert!(cut_short > 100, "the early exit is taken ({cut_short} times)");
}

/// `at`: stock deeper than EPS_READ, the eroded oracle's point test.
#[test]
fn at_matches_the_eroded_oracle() {
    let (f, o) = carved();
    let mut rng = Rng(11);
    let mut n_in = 0;
    for _ in 0..20000 {
        let q = p(-45.0 + 90.0 * rng.f(), -35.0 + 70.0 * rng.f());
        let t = o.true_depth(q);
        if (t - EPS_READ).abs() < 1e-9 {
            continue;
        }
        assert_eq!(f.at(q), o.in_eroded(q), "at({q:?}), true depth {t:e}");
        n_in += f.at(q) as usize;
    }
    // And right at the eroded boundary: points EPS_READ / 2 and 2 EPS_READ inside a known wall.
    let region = Region::rect(0.0, 0.0, 10.0, 10.0);
    let g = ArcFront::of(&region, R, 0.0);
    assert!(!g.at(p(5.0, 0.5 * EPS_READ)) && g.at(p(5.0, 2.0 * EPS_READ)));
    assert!(n_in > 1000);
}

/// The area each cut clears is the area delta; they add up to the area removed, and match closed forms.
#[test]
fn cleared_area_per_cut() {
    let region = Region::rect(-30.0, -30.0, 30.0, 30.0);
    let mut f = ArcFront::of(&region, R, 0.0);
    let a0 = f.area();
    let mut sum = 0.0;
    let disc = f.cut_rad(p(0.0, 0.0), p(0.0, 0.0), R);
    assert!((disc - PI * R * R).abs() < 1e-9);
    sum += disc;
    // A straight chained step into fresh stock beside the disc clears exactly 2 r x len.
    let step = f.cut_rad(p(0.0, 0.0), p(0.2, 0.0), R);
    assert!((step - 2.0 * R * 0.2).abs() < 1e-9, "step cleared {step}");
    sum += step;
    // Re-cutting the same chord clears nothing.
    let none = f.cut_rad(p(0.0, 0.0), p(0.2, 0.0), R);
    assert!(none.abs() < 1e-9);
    sum += none;
    let mut rng = Rng(3);
    for _ in 0..300 {
        let a = p(-35.0 + 70.0 * rng.f(), -35.0 + 70.0 * rng.f());
        let b = p(a.x + 4.0 * (rng.f() - 0.5), a.y + 4.0 * (rng.f() - 0.5));
        let c = f.cut_rad(a, b, 1.0 + 5.0 * rng.f());
        assert!(c >= -1e-9, "a cut cannot add stock ({c})");
        sum += c;
    }
    assert!((a0 - f.area() - sum).abs() < 1e-8, "cleared areas sum to {sum}, area removed {}", a0 - f.area());
    assert!((f.area() - f.area_full()).abs() < 1e-8);
}

/// The 1 mm squares from the front: they sum to the area, agree with a fine lattice of the true point test, and an
/// outline lying on the squares' own edges counts exactly.
#[test]
fn squares_from_the_front() {
    // Outline edges on square edges: full squares inside, empty outside, exactly.
    let g = ArcFront::of(&Region::rect(0.0, 0.0, 10.0, 6.0), R, 0.0);
    let sq = g.square_areas(1.0, 1);
    assert_eq!((sq.sx, sq.sy), (12, 8));
    for j in 0..sq.sy {
        for i in 0..sq.sx {
            let want = if (1..=10).contains(&i) && (1..=6).contains(&j) { 1.0 } else { 0.0 };
            assert!((sq.areas[j * sq.sx + i] - want).abs() < 1e-12, "square ({i}, {j}) = {}", sq.areas[j * sq.sx + i]);
        }
    }
    // A carved state.
    let (f, o) = carved();
    let sq = f.square_areas(1.0, 1);
    let total: f64 = sq.areas.iter().sum();
    assert!((total - f.area()).abs() < 1e-7 * (1.0 + f.area()), "squares sum to {total}, area {}", f.area());
    let mut rng = Rng(9);
    let n = 100;
    for _ in 0..150 {
        let (i, j) = ((rng.f() * sq.sx as f64) as usize, (rng.f() * sq.sy as f64) as usize);
        let lo = p(sq.o.x + i as f64, sq.o.y + j as f64);
        let mut hits = 0;
        for a in 0..n {
            for b in 0..n {
                if o.true_depth(p(lo.x + (a as f64 + 0.5) / n as f64, lo.y + (b as f64 + 0.5) / n as f64)) > 0.0 {
                    hits += 1;
                }
            }
        }
        let est = hits as f64 / (n * n) as f64;
        let got = sq.areas[j * sq.sx + i];
        // The lattice errs by about a pitch along the front crossing the square.
        assert!((got - est).abs() < 0.03, "square ({i}, {j}): front {got}, lattice {est}");
        assert!((-1e-9..=1.0 + 1e-9).contains(&got));
    }
}
