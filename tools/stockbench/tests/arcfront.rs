//! ArcFront's named degenerate cases (design doc, "Cases that must have a named test"), plus random capsules and
//! `clear`. Every read is compared with the eroded oracle (`eroded`: the capsule union with capsules at
//! r + EPS_READ and the outline inset by EPS_READ), at 1e-6 of D high and 1e-7 of D low. In debug builds every cut
//! also checks ArcFront's invariants (incremental area = full Green's sum, nothing left inside the capsule just
//! cut); the tests below also check that piece ends pair up near each cut.
use stockbench::arcfront::{ArcFront, EPS_READ};
use stockbench::eroded::Eroded;
use stockbench::geo::{Loop, Point2, Region};
use stockbench::Stock;
use std::f64::consts::{PI, TAU};

const R: f64 = 5.0;

fn p(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}
fn dir(a: f64) -> Point2 {
    p(a.cos(), a.sin())
}

/// Both models side by side.
struct Pair {
    f: ArcFront,
    o: Eroded,
    reads: usize,
}
impl Pair {
    fn new(stock: &Region, r: f64) -> Pair {
        let mut f = ArcFront::of(stock, r, 0.0);
        f.check = true;
        Pair { f, o: Eroded::new(stock, r, EPS_READ), reads: 0 }
    }
    fn cut(&mut self, a: Point2, b: Point2) {
        self.f.cut(a, b);
        self.o.cut(a, b);
        let (inside, unpaired) = self.f.invariants_near(a, b, 1e-3);
        assert_eq!(inside, 0, "a live piece is left inside the capsule {a:?} -> {b:?}");
        assert_eq!(unpaired, 0, "unpaired piece ends near the capsule {a:?} -> {b:?}");
    }
    /// Compare the read at (c, u); returns arcfront's load.
    fn read(&mut self, c: Point2, u: Point2, what: &str) -> f64 {
        let (fl, ol) = (self.f.load(c, u), self.o.load(c, u));
        let d = fl - ol;
        assert!(d <= 1e-6 && d >= -1e-7, "{what}: read at {c:?} heading {u:?}: arcfront {fl:.12} oracle {ol:.12} ({d:+.3e})");
        self.reads += 1;
        fl
    }
    /// Reads around a pose: headings every 30 degrees, and offsets of 0.1 mm.
    fn read_around(&mut self, c: Point2, what: &str) {
        for k in 0..12 {
            let u = dir(k as f64 * TAU / 12.0);
            self.read(c, u, what);
            self.read(p(c.x + 0.1 * u.x, c.y + 0.1 * u.y), u, what);
        }
    }
}

fn walk(pair: &mut Pair, pts: &[Point2], read_each: bool, what: &str) {
    pair.cut(pts[0], pts[0]);
    for w in pts.windows(2) {
        if read_each {
            let d = p(w[1].x - w[0].x, w[1].y - w[0].y);
            let l = (d.x * d.x + d.y * d.y).sqrt();
            let u = p(d.x / l, d.y / l);
            pair.read(w[1], u, what);
            // Where the planner reads the start of a step: the rim exactly on the last cut's cap.
            pair.read(w[0], u, what);
        }
        pair.cut(w[0], w[1]);
    }
}

fn bulk() -> Region {
    Region::rect(-60.0, -60.0, 60.0, 60.0)
}

/// 1. Chained tangency: the sides of each chained cut touch the previous cap's circle at one point each.
#[test]
fn chained_tangency() {
    let mut m = Pair::new(&bulk(), R);
    // Straight, then a gentle curve, then a kink every few steps, all chained.
    let mut pts = vec![p(-40.0, 0.0)];
    let mut h: f64 = 0.0;
    for k in 0..300 {
        h += if k < 100 { 0.0 } else if k < 200 { 0.01 } else if k % 7 == 0 { 0.3 } else { -0.02 };
        let q = *pts.last().unwrap();
        pts.push(p(q.x + 0.2 * h.cos(), q.y + 0.2 * h.sin()));
    }
    walk(&mut m, &pts, true, "chained tangency");
    let end = *pts.last().unwrap();
    m.read_around(end, "chained tangency, around the end");
    assert!(m.f.live_pieces() > 0);
}

/// 2. Sharp turns: a full circle of 0.2 mm chords at a 0.5 mm turning radius with r = 5 mm.
#[test]
fn sharp_turns() {
    let mut m = Pair::new(&bulk(), R);
    let rho = 0.5;
    let n = (TAU * rho / 0.2).ceil() as usize;
    let mut pts = vec![p(-20.0, -rho)];
    for k in 0..=200 {
        pts.push(p(-20.0 + 0.2 * k as f64, -rho)); // a lead-in, straight
    }
    let c0 = *pts.last().unwrap();
    let cen = p(c0.x, c0.y + rho);
    for k in 1..=n {
        let a = -PI / 2.0 + TAU * k as f64 / n as f64;
        pts.push(p(cen.x + rho * a.cos(), cen.y + rho * a.sin()));
    }
    for k in 1..=30 {
        pts.push(p(c0.x + 0.2 * k as f64, c0.y)); // and on
    }
    walk(&mut m, &pts, true, "sharp turns");
    m.read_around(cen, "sharp turns, around the turn");
}

/// 3. Rim on an old boundary: a read at the end of an earlier cut has its rim exactly on the old cap. True load 0.
#[test]
fn rim_on_old_boundary_reads_zero() {
    let mut m = Pair::new(&bulk(), R);
    let pts: Vec<Point2> = (0..=60).map(|k| p(-10.0 + 0.1 * k as f64, 0.3)).collect();
    walk(&mut m, &pts, false, "rim on old boundary");
    let end = *pts.last().unwrap();
    // Ahead of the cap is stock, but the leading half-rim lies exactly on the cap: nothing deeper than EPS_READ.
    assert_eq!(m.read(end, p(1.0, 0.0), "rim on the cap"), 0.0);
    // At a rotated cut too (no axis-aligned luck).
    let mut m2 = Pair::new(&bulk().rotated(17.0), R);
    let u = dir(17f64.to_radians());
    let pts2: Vec<Point2> = (0..=60).map(|k| p(-10.0 * u.x + 0.1 * k as f64 * u.x, -10.0 * u.y + 0.1 * k as f64 * u.y)).collect();
    walk(&mut m2, &pts2, false, "rim on old boundary, rotated");
    let end2 = *pts2.last().unwrap();
    assert_eq!(m2.read(end2, u, "rim on the cap, rotated"), 0.0);
    // Turned headings: part of the rim leaves the cap and meets real stock.
    for k in -6..=6 {
        m2.read(end2, dir(17f64.to_radians() + 0.25 * k as f64), "rim partly on the cap");
    }
}

/// 4. Re-walked path: cutting again along a path 0 to 5 microns from one already cut.
#[test]
fn re_walked_path() {
    for off in [0.0, 1e-8, 1e-7, 1e-6, 2e-6, 5e-6] {
        let mut m = Pair::new(&bulk(), R);
        let path = |dy: f64| -> Vec<Point2> {
            (0..=150).map(|k| { let x = -15.0 + 0.2 * k as f64; p(x, 0.4 * (0.3 * x).sin() + dy) }).collect()
        };
        walk(&mut m, &path(0.0), false, "first walk");
        let what = format!("re-walk at {off:e} mm");
        walk(&mut m, &path(off), true, &what);
        // And once more back along it, offset the other way.
        let mut back = path(-off);
        back.reverse();
        walk(&mut m, &back, true, &what);
    }
}

/// 5. Zero-length chord: cut(a, a) is a disc, two half arcs.
#[test]
fn zero_length_chord() {
    let mut m = Pair::new(&bulk(), R);
    let a0 = m.f.area();
    m.cut(p(1.0, 2.0), p(1.0, 2.0));
    assert_eq!(m.f.live_pieces(), 4 * ((120.0f64 / (8.0 * R)).ceil() as usize) + 2, "outline pieces plus two half arcs");
    assert!((a0 - m.f.area() - PI * R * R).abs() < 1e-9, "area removed {} vs pi r^2", a0 - m.f.area());
    m.read_around(p(1.0, 2.0), "around the disc");
    // A second, chained zero-length cut changes nothing; an unchained one beside it unites the discs.
    m.cut(p(1.0, 2.0), p(1.0, 2.0));
    m.cut(p(3.0, 2.0), p(3.0, 2.0));
    m.read_around(p(2.0, 2.0), "two discs");
}

/// 6. Film ends: a film 0.05 mm thick met head-on and along its length (the far face tangent at one station).
#[test]
fn film_ends() {
    for deg in [0.0, 17.0] {
        let film = Region::rect(30.0, -20.0, 30.05, 20.0).rotated(deg);
        let rot = |q: Point2| stockbench::geo::rot(q, deg);
        // Head-on.
        let mut m = Pair::new(&film, R);
        let pts: Vec<Point2> = (0..=600).map(|k| rot(p(0.1 * k as f64, 0.0))).collect();
        walk(&mut m, &pts, true, "film head-on");
        // Along its length, the rim grazing the film's face.
        let mut m = Pair::new(&film, R);
        let pts: Vec<Point2> = (0..=400).map(|k| rot(p(30.0 - R + 0.02, -25.0 + 0.125 * k as f64))).collect();
        walk(&mut m, &pts, true, "film along");
    }
}

/// 7. Topology changes: split an island in two, remove an island whole, open a hole in bulk.
#[test]
fn topology_changes() {
    // A strip 4 mm wide: one cut across it splits it.
    let strip = Region::rect(-30.0, -2.0, 30.0, 2.0);
    let mut m = Pair::new(&strip, R);
    m.cut(p(0.0, -10.0), p(0.0, 10.0));
    // Area left: the strip minus a 10 mm band across it (the caps are far outside).
    assert!((m.f.area() - (60.0 - 10.0) * 4.0).abs() < 1e-9, "area {}", m.f.area());
    for x in [-20.0, -6.0, 6.0, 20.0] {
        m.read_around(p(x, 0.0), "split strip");
    }
    // A 2 mm square inside one disc: every piece killed, nothing added.
    let sq = Region::rect(-1.0, -1.0, 1.0, 1.0);
    let mut m = Pair::new(&sq, R);
    m.cut(p(0.3, 0.2), p(0.3, 0.2));
    assert_eq!(m.f.live_pieces(), 0);
    assert!(m.f.area().abs() < 1e-12);
    m.read_around(p(0.0, 0.0), "removed island");
    // A hole in bulk, far from any boundary: all candidates added.
    let mut m = Pair::new(&bulk(), R);
    let a0 = m.f.area();
    m.cut(p(-3.0, 1.0), p(4.0, -2.0));
    let len = (7.0f64 * 7.0 + 3.0 * 3.0).sqrt();
    assert!((a0 - m.f.area() - (PI * R * R + 2.0 * R * len)).abs() < 1e-9, "hole area");
    m.read_around(p(0.0, 0.0), "hole");
    m.read_around(p(4.0, -2.0), "hole end");
    // Undo restores the plate exactly, and reads agree again with a fresh oracle.
    let mk = m.f.mark();
    m.f.cut(p(10.0, 10.0), p(20.0, 10.0));
    m.f.undo(mk);
    m.read_around(p(15.0, 10.0), "after undo");
}

/// 8. Outline vertices: the rim or a candidate passing exactly through an outline corner, including a reflex one.
#[test]
fn outline_vertices() {
    // An L: reflex corner at (0, 0).
    let l = Region(vec![Loop(vec![p(-30.0, -30.0), p(30.0, -30.0), p(30.0, 0.0), p(0.0, 0.0), p(0.0, 30.0), p(-30.0, 30.0)])]);
    let mut m = Pair::new(&l, R);
    // Rims through the reflex corner and the convex corner (30, 0), at several headings.
    for (cx, cy) in [(-R, 0.0), (0.0, -R), (R * 0.6, -R * 0.8), (30.0 - R, 0.0), (30.0, -R), (-3.0, 4.0)] {
        m.read_around(p(cx, cy), "rim through a corner");
    }
    // Cuts whose sides and caps pass exactly through corners.
    m.cut(p(-20.0, R), p(-1.0, R)); // the right side line y = 0 ends near the reflex corner
    m.cut(p(R, 20.0), p(R, 5.0)); // the left side x = 0... passes through the reflex corner
    m.cut(p(30.0, R), p(30.0, R)); // a disc through the convex corner (30, 0)
    for (cx, cy) in [(0.0, 0.0), (-R, 0.0), (0.0, -R), (2.0, -2.0), (30.0 - R, -1.0), (25.0, -5.0)] {
        m.read_around(p(cx, cy), "after cuts through corners");
    }
}

/// Random capsules on an irregular outline with a hole, read at random poses.
#[test]
fn random_capsules() {
    let outer = Loop(vec![p(-40.0, -35.0), p(38.0, -30.0), p(45.0, 10.0), p(10.0, 5.0), p(20.0, 40.0), p(-35.0, 30.0)]);
    let hole = Loop(vec![p(-10.0, -10.0), p(-10.0, 0.0), p(0.0, 2.0), p(3.0, -12.0)]);
    let region = Region(vec![outer, hole]);
    let mut rng = 0x2545f4914f6cdd1du64;
    let mut rnd = || {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        (rng >> 11) as f64 / (1u64 << 53) as f64
    };
    let r = 2.0;
    let mut m = Pair::new(&region, r);
    for k in 0..800 {
        let a = p(-45.0 + 90.0 * rnd(), -40.0 + 80.0 * rnd());
        let (h, l) = (TAU * rnd(), if k % 5 == 0 { 0.0 } else { 6.0 * rnd() });
        let b = p(a.x + l * h.cos(), a.y + l * h.sin());
        m.cut(a, b);
        for _ in 0..3 {
            let c = p(-45.0 + 90.0 * rnd(), -40.0 + 80.0 * rnd());
            m.read(c, dir(TAU * rnd()), "random capsules");
        }
        // A read at the end of the cut just made, turned at random.
        m.read(b, dir(TAU * rnd()), "random capsules, at a cut end");
    }
    assert!((m.f.area() - m.f.area_full()).abs() < 1e-6);
}

/// `clear` against a brute-force check on the oracle's point test, at three radii.
#[test]
fn clear_matches_brute_force() {
    let mut m = Pair::new(&Region::rect(-30.0, -30.0, 30.0, 30.0), R);
    let mut rng = 0x9e3779b97f4a7c15u64;
    let mut rnd = || {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        (rng >> 11) as f64 / (1u64 << 53) as f64
    };
    // Carve a few lanes so the stock has pockets, films and islands.
    for k in 0..5 {
        let y = -28.0 + 12.3 * k as f64;
        m.cut(p(-35.0, y), p(35.0, y + 0.3 * (k % 3) as f64));
    }
    m.cut(p(-5.0, -20.0), p(5.0, 25.0));
    let (mut clears, mut blocked) = (0, 0);
    for rad in [0.5, 2.0, R] {
        for _ in 0..150 {
            let a = p(-30.0 + 60.0 * rnd(), -30.0 + 60.0 * rnd());
            let h = TAU * rnd();
            let b = p(a.x + 8.0 * rnd() * h.cos(), a.y + 8.0 * rnd() * h.sin());
            let got = m.f.clear(a, b, rad);
            // Brute force over a lattice of the capsule (and a hair beyond, for the converse).
            let pitch = 0.02;
            let d = p(b.x - a.x, b.y - a.y);
            let len = (d.x * d.x + d.y * d.y).sqrt();
            let e = if len > 0.0 { p(d.x / len, d.y / len) } else { p(1.0, 0.0) };
            let n = p(-e.y, e.x);
            let (mut deep, mut near) = (false, false);
            let (ni, nj) = (((len + 2.0 * rad + 0.1) / pitch) as i64, ((2.0 * rad + 0.1) / pitch) as i64);
            for i in 0..=ni {
                for j in 0..=nj {
                    let (x, y) = (-rad - 0.05 + i as f64 * pitch, -rad - 0.05 + j as f64 * pitch);
                    let q = p(a.x + x * e.x + y * n.x, a.y + x * e.y + y * n.y);
                    let t = x.clamp(0.0, len);
                    let dist = (x - t).hypot(y);
                    let depth = m.o.true_depth(q);
                    if dist < rad - 1e-6 && depth > EPS_READ {
                        deep = true;
                    }
                    if dist < rad + pitch && depth > -pitch {
                        near = true;
                    }
                }
            }
            if got {
                assert!(!deep, "clear({a:?}, {b:?}, {rad}) says clear but the oracle has stock inside");
                clears += 1;
            } else {
                assert!(near, "clear({a:?}, {b:?}, {rad}) says blocked but the oracle finds no stock near");
                blocked += 1;
            }
        }
    }
    assert!(clears > 20 && blocked > 20, "both outcomes exercised ({clears} clear, {blocked} blocked)");
}

/// The first 500 chords of the planner's ACC-2 plan at a 2 mm minimum radius, as the exact replay cuts them
/// (0.1 mm steps, with 0.2-0.4 um chords where the walk's points nearly repeat). Two faults were found here and
/// fixed: an old end cap left standing within EPS_CUT where the next side runs off it at a tangent, and the
/// crossing of two near-parallel sides solved microns apart from each side. Every piece end must pair up.
#[test]
fn near_parallel_chords_of_a_plan() {
    let sq = Loop(vec![p(44.0, 44.0), p(-44.0, 44.0), p(-44.0, -44.0), p(44.0, -44.0)]);
    let h = [(30.0, 0.0), (18.0, 26.0), (-10.0, 30.0), (-30.0, 12.0), (-28.0, -16.0), (-6.0, -30.0), (20.0, -24.0)];
    let stock = Region(vec![sq, Loop(h.iter().map(|&(x, y)| p(x, y)).collect())]);
    let mut m = Pair::new(&stock, 5.0);
    let txt = include_str!("data/acc2_r2_chords.txt");
    for (k, line) in txt.lines().enumerate() {
        let v: Vec<f64> = line.split_whitespace().filter_map(|t| t.parse().ok()).collect();
        m.cut(p(v[0], v[1]), p(v[2], v[3]));
        if k % 25 == 0 {
            m.read_around(p(v[2], v[3]), "plan chords");
        }
    }
    m.f.assert_sound();
}
