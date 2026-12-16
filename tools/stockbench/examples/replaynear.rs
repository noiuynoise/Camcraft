//! replaynear <cuts.txt> <r> <k>: replay to cut k-1, print the pieces near cut k's right side before and after it.
use stockbench::arcfront::ArcFront;
use stockbench::geo::{Loop, Point2, Region};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let r: f64 = a[2].parse().unwrap();
    let kk: usize = a[3].parse().unwrap();
    let sq = Loop(vec![Point2::new(44.0, 44.0), Point2::new(-44.0, 44.0), Point2::new(-44.0, -44.0), Point2::new(44.0, -44.0)]);
    let h = [(30.0, 0.0), (18.0, 26.0), (-10.0, 30.0), (-30.0, 12.0), (-28.0, -16.0), (-6.0, -30.0), (20.0, -24.0)];
    let reg = Region(vec![sq, Loop(h.iter().map(|&(x, y)| Point2::new(x, y)).collect())]);
    let mut f = ArcFront::of(&reg, r, 0.0);
    let txt = std::fs::read_to_string(&a[1]).unwrap();
    let cuts: Vec<(Point2, Point2)> = txt.lines().map(|l| { let v: Vec<f64> = l.split_whitespace().map(|t| t.parse().unwrap()).collect(); (Point2::new(v[0], v[1]), Point2::new(v[2], v[3])) }).collect();
    for &(p, q) in &cuts[..kk - 1] { f.cut_rad(p, q, r); }
    let (p, q) = cuts[kk - 1];
    let l = ((q.x - p.x).hypot(q.y - p.y)).max(1e-300);
    let (ex, ey) = ((q.x - p.x) / l, (q.y - p.y) / l);
    let s = Point2::new(p.x + ey * r, p.y - ex * r);
    println!("prev cut {:?} -> {:?}", cuts[kk - 2].0, cuts[kk - 2].1);
    println!("cut {:?} -> {:?} len {l:e}; right start {:?}", p, q, s);
    let show = |f: &ArcFront| for pc in f.pieces() { if pc.geom_dist(s) < 1e-3 { println!("   {:?} left {}", pc.geom, pc.stock_left); } };
    show(&f);
    f.cut_rad(p, q, r);
    println!("after:");
    show(&f);
}
