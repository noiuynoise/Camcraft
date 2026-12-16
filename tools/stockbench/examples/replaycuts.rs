//! replaycuts <cuts.txt> <r> [hept]: replay chords (x0 y0 x1 y1 per line) on the ACC-2 remove region with the
//! invariant check on; print the first faults and the unpaired ends near them.
use stockbench::arcfront::ArcFront;
use stockbench::geo::{Loop, Point2, Region};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let r: f64 = a[2].parse().unwrap();
    let sq = Loop(vec![Point2::new(44.0, 44.0), Point2::new(-44.0, 44.0), Point2::new(-44.0, -44.0), Point2::new(44.0, -44.0)]);
    let h = [(30.0, 0.0), (18.0, 26.0), (-10.0, 30.0), (-30.0, 12.0), (-28.0, -16.0), (-6.0, -30.0), (20.0, -24.0)];
    let hept = Loop(h.iter().map(|&(x, y)| Point2::new(x, y)).collect());
    let reg = Region(vec![sq, hept]);
    let mut f = ArcFront::of(&reg, r, 0.0);
    f.check = true;
    let txt = std::fs::read_to_string(&a[1]).unwrap();
    let mut shown = 0;
    let stop: usize = a.get(3).map(|v| v.parse().unwrap()).unwrap_or(usize::MAX);
    for (k, line) in txt.lines().enumerate() {
        if k >= stop { break; }
        let v: Vec<f64> = line.split_whitespace().map(|t| t.parse().unwrap()).collect();
        let (p, q) = (Point2::new(v[0], v[1]), Point2::new(v[2], v[3]));
        f.cut_rad(p, q, r);
        if let Some(e) = f.fault.take() {
            println!("cut {} {:?} -> {:?}: {e}", k + 1, p, q);
            for (pt, g, st) in f.unpaired_near(p, q, 1e-3) {
                println!("   end {:?} of {:?} stock_left {st}", pt, g);
            }
            shown += 1;
            if shown >= 3 { break; }
        }
    }
    println!("area {}", stockbench::Stock::area(&f));
}
