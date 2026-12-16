//! Time undo of a whole walk (the planner's "undo a whole pass") on a recorded plan.
use stockbench::arcfront::ArcFront;
use stockbench::*;
use std::time::Instant;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let c = case(&a[1]).unwrap();
    let mut f = ArcFront::new(&c.stock, c.r, 0.0);
    let st = &c.stations;
    let (mut worst, mut worst_n, mut total, mut walks) = (0.0f64, 0usize, 0.0f64, 0usize);
    let mut i = 0;
    while i < st.len() {
        let mut j = i + 1;
        while j < st.len() && !st[j].first { j += 1; }
        f.keep();
        let m = f.mark();
        f.cut(st[i].prev, st[i].prev);
        for s in &st[i..j] { f.cut(s.prev, s.p); }
        let t = Instant::now();
        f.undo(m);
        let dt = t.elapsed().as_secs_f64();
        if dt > worst { worst = dt; worst_n = j - i; }
        total += dt;
        walks += 1;
        // Cut it again for real, so the next walk sees the right stock.
        f.cut(st[i].prev, st[i].prev);
        for s in &st[i..j] { f.cut(s.prev, s.p); }
        i = j;
    }
    println!("case {}: {walks} walks; undo of a whole walk: worst {:.3} ms ({worst_n} steps), mean {:.3} ms", c.name, 1e3 * worst, 1e3 * total / walks as f64);
}
