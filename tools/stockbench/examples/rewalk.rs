use stockbench::arcfront::ArcFront;
use stockbench::geo::{Point2, Region};
use stockbench::Stock;
fn main() {
    let p = |x: f64, y: f64| Point2::new(x, y);
    for off in [0.0, 1e-8, 1e-7, 1e-6, 2e-6, 5e-6] {
        let mut f = ArcFront::new(&Region::rect(-60.0, -60.0, 60.0, 60.0), 5.0, 0.0);
        f.check = true;
        let path = |dy: f64| -> Vec<Point2> { (0..=150).map(|k| { let x = -15.0 + 0.2 * k as f64; p(x, 0.4 * (0.3 * x).sin() + dy) }).collect() };
        let mut walks = vec![path(0.0), path(off)];
        let mut back = path(-off); back.reverse(); walks.push(back);
        for (wi, w) in walks.iter().enumerate() {
            let mut cuts = vec![(w[0], w[0])];
            cuts.extend(w.windows(2).map(|s| (s[0], s[1])));
            for (k, &(a, b)) in cuts.iter().enumerate() {
                f.cut(a, b);
                let u = f.unpaired_near(a, b, 1e-3);
                if !u.is_empty() {
                    println!("off {off:e} walk {wi} cut {k} {a:?}->{b:?}: {} unpaired", u.len());
                    for x in u { println!("   {:?} {:?} stock_left {}", x.0, x.1, x.2); }
                    return;
                }
            }
        }
        println!("off {off:e} ok, pieces {}", f.live_pieces());
    }
}
