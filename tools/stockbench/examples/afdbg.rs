use stockbench::arcfront::ArcFront;
use stockbench::*;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let c = case(&a[1]).unwrap();
    let stop: usize = a[2].parse().unwrap();
    let mut f = ArcFront::new(&c.stock, c.r, 0.0);
    for (i, s) in c.stations.iter().enumerate() {
        if s.first { f.keep(); f.cut(s.prev, s.prev); }
        if i == stop {
            println!("station {i}: p {:?} u {:?} load {}", s.p, s.u, f.load(s.p, s.u));
            for (l0, l1, d) in f.explain(s.p, s.u) { println!("  [{l0:.9}, {l1:.9}] depth {d:.3e}"); }
            for p in f.pieces() { println!("  {:?} stock_left {}", p.geom, p.stock_left); }
            return;
        }
        f.cut(s.prev, s.p);
    }
}
