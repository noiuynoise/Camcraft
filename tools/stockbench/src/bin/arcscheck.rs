//! arcscheck <arg> <case> [ref.f64]: replay `arcs`, print max |error| vs exact, the chords seen per read, and
//! compare against a brute-force sampled measure (20000 samples of l, every chord) at the stations that differ
//! most from the reference (or at every 97th station).
use stockbench::*;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let arg: f64 = a[1].parse().unwrap();
    let c = case(&a[2]).unwrap();
    let rf = a.get(3).map(|p| read_loads(p).unwrap());
    let mut m = arcs::Arcs::new(&c.stock, c.r, arg);
    let (mut worst, mut wi, mut maxbf, mut nbf) = (0.0f64, 0, 0.0f64, 0);
    let mut rows = Vec::new();
    for (i, s) in c.stations.iter().enumerate() {
        if s.first { m.keep(); m.cut(s.prev, s.prev); }
        let l = m.load(s.p, s.u);
        if s.exact.is_finite() && (l - s.exact).abs() > worst { worst = (l - s.exact).abs(); wi = i; }
        let d = rf.as_ref().map(|r| l - r[i]).unwrap_or(0.0);
        if d.abs() > 0.0008 || d > 0.0002 || i % 97 == 0 {
            let bf = m.load_sampled(s.p, s.u, 20000);
            nbf += 1;
            maxbf = maxbf.max((l - bf).abs());
            rows.push((d, i, l, bf));
        }
        m.cut(s.prev, s.p);
    }
    println!("case {} arg {arg}: max |load - exact| = {:.3e} of D at station {wi}; chords seen per read {:.0}; live chords at end {} (dropped {})",
        c.name, worst, m.seen.get() as f64 / c.stations.len() as f64, m.live(), m.dropped);
    println!("  brute force at {nbf} stations: max |analytic - sampled(20000)| = {:.2e} of D (sampling resolution 5e-5)", maxbf);
    rows.sort_by(|x, y| x.0.total_cmp(&y.0));
    for (d, i, l, bf) in rows.iter().take(4).chain(rows.iter().rev().take(4)) {
        println!("  station {i}: arcs {l:.6}  sampled {bf:.6}  arcs - ref {:+.4} % of D", 100.0 * d);
    }
}
