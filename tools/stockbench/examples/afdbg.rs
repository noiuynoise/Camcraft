use stockbench::arcfront::ArcFront;
use stockbench::*;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let c = case(&a[1]).unwrap();
    let stop: usize = a[2].parse().unwrap();
    let mut f = ArcFront::new(&c.stock, c.r, 0.0);
    if let Ok(e) = std::env::var("EPS_READ") { f.set_eps_read(e.parse().unwrap()); }
    for (i, s) in c.stations.iter().enumerate() {
        if s.first { f.keep(); f.cut(s.prev, s.prev); }
        if i == stop {
            println!("station {i}: p {:?} u {:?} load {}", s.p, s.u, f.load(s.p, s.u));
            let t0 = s.u.y.atan2(s.u.x) - std::f64::consts::FRAC_PI_2;
            for (l0, l1, d) in f.explain(s.p, s.u) {
                println!("  [{l0:.9}, {l1:.9}] depth {d:.3e}");
                let m = 0.5 * (l0 + l1) + t0;
                let q = geo::Point2::new(s.p.x + c.r * m.cos(), s.p.y + c.r * m.sin());
                for p in f.pieces() { let d = p.geom_dist(q); if d < 1e-3 { println!("      near {d:.3e}: {:?} stock_left {}", p.geom, p.stock_left); } }
            }
            if a.len() > 3 { for p in f.pieces() { println!("  {:?} stock_left {}", p.geom, p.stock_left); } }
            // walk history near
            for (j, t) in c.stations.iter().enumerate().take(i) { if (t.p.x - s.p.x).hypot(t.p.y - s.p.y) < 1.0 { println!("    earlier station {j}: {:?} first {}", t.p, t.first); } }
            return;
        }
        f.cut(s.prev, s.p);
    }
}
