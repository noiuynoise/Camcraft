//! bench <model> <arg> <case> [ref-loads-file]
//!   case: s | acc-2 | t | q (recorded plans) or wall:<ae>:<deg> | film:<t>:<deg>
//! Writes out/<model>-<arg>-<case>.f64 and prints one line.
use stockbench::*;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    if a.len() < 4 {
        eprintln!("bench <model> <arg> <case> [ref.f64]");
        std::process::exit(2);
    }
    let arg: f64 = a[2].parse().unwrap_or(0.0);
    let c = match case(&a[3]) { Ok(c) => c, Err(e) => { eprintln!("{e}"); std::process::exit(1) } };
    let run = match replay(&a[1], arg, &c) { Ok(r) => r, Err(e) => { println!("{} {} {}: REFUSED: {e}", a[1], a[2], a[3]); return } };
    let out = format!("{}/out/{}-{}-{}.f64", env!("CARGO_MANIFEST_DIR"), a[1], a[2], a[3].replace(':', "_"));
    let _ = write_loads(&out, &run.loads);
    let n = c.stations.len() as f64;
    println!(
        "{} | case {} | stations {} | build {:.3} s | load {:.2} us/read | cut {:.2} us/cut | total {:.2} s | peak {:.2} MB | area left {:.3} mm2",
        run.model, c.name, c.stations.len(), run.build_s, 1e6 * run.load_s / n, 1e6 * run.cut_s / n, run.build_s + run.load_s + run.cut_s, run.bytes_peak as f64 / 1048576.0, run.area_left
    );
    let exact: Vec<f64> = c.stations.iter().map(|s| s.exact).collect();
    if exact.iter().any(|v| v.is_finite()) {
        println!("   vs exact: {}", stats(&run.loads, &exact));
    }
    if let Some(rf) = a.get(4) {
        match read_loads(rf) {
            Ok(r) if r.len() == run.loads.len() => println!("   vs {rf}: {}", stats(&run.loads, &r)),
            Ok(r) => println!("   reference has {} loads, this run {}", r.len(), run.loads.len()),
            Err(e) => println!("   {rf}: {e}"),
        }
    }
}
