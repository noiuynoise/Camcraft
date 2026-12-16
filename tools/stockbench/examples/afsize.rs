use stockbench::arcfront::ArcFront;
use stockbench::*;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let c = case(&a[1]).unwrap();
    let mut f = ArcFront::new(&c.stock, c.r, a.get(2).map(|v| v.parse().unwrap()).unwrap_or(0.0));
    let mut worst = (0, (0, 0, 0, 0, 0));
    for (i, s) in c.stations.iter().enumerate() {
        if s.first { f.keep(); f.cut(s.prev, s.prev); }
        f.load(s.p, s.u);
        f.cut(s.prev, s.p);
        let b = f.bytes();
        if b > worst.0 { worst = (b, f.sizes()); }
        if i % 5000 == 0 { println!("{i}: bytes {b} sizes {:?} live {}", f.sizes(), f.live_pieces()); }
    }
    println!("peak {} sizes {:?}; size_of Piece {} Edit {}", worst.0, worst.1, std::mem::size_of::<stockbench::arcfront::Piece>(), 40);
}
