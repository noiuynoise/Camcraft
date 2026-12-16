//! TEMPORARY (manager baseline, never committed): full Steered moves and the
//! posted NC of the viewer shapes, to diff before/after the op split.
mod acceptance;
mod viewer_case;

use acceptance::fixture::{Asks, acc2};
use acceptance::geom::rect;
use viewer_case::{Poly, Shape, base, generate, world_for};

fn shapes(r: Option<f64>, asks: Asks) -> Vec<Shape> {
    let b = |f, r| { let mut f = base(f, r); f.asks = Asks { min_radius: r, ..asks }; f };
    let hept = acc2();
    let hept_wall = hept.part.wall.clone();
    let acc = Shape { id: "ACC-2", name: "", stock: rect(-44.0, -44.0, 44.0, 44.0), keep: vec![hept_wall], stock_mesh: None, fixture: b(hept, r) };
    let boss = rect(-15.0, -22.0, 15.0, 0.0);
    let mut sf = acc2();
    sf.part.wall = boss.clone();
    sf.stock = ((-35.0, -35.0), (35.0, 35.0));
    let u: Poly = vec![(-35.0, -35.0), (35.0, -35.0), (35.0, 35.0), (12.0, 35.0), (12.0, 12.0), (-12.0, 12.0), (-12.0, 35.0), (-35.0, 35.0)];
    let s = Shape { id: "S", name: "", fixture: b(sf, r), stock_mesh: Some(u.clone()), stock: u, keep: vec![boss] };
    let diamond: Poly = vec![(35.0, 0.0), (15.0, 20.0), (-5.0, 0.0), (15.0, -20.0)];
    let mut tf = acc2();
    tf.part.wall = diamond.clone();
    tf.stock = ((-35.0, -35.0), (35.0, 35.0));
    let t = Shape { id: "T", name: "", fixture: b(tf, r), stock_mesh: None, stock: rect(-35.0, -35.0, 35.0, 35.0), keep: vec![diamond] };
    let mut qf = acc2();
    qf.part.wall = rect(-90.0, -30.0, 90.0, 30.0);
    qf.part.hole = Some(rect(-80.0, -7.0, 80.0, 7.0));
    qf.picks = vec![acceptance::fixture::LoopPick { at: acceptance::fixture::Loop::Hole, side: acceptance::fixture::MachiningSide::Inside }];
    qf.helix_radius = 1.0;
    qf.stock = ((-60.0, -25.0), (60.0, 25.0));
    let q = Shape { id: "Q", name: "", fixture: b(qf, r), stock_mesh: None, stock: rect(-60.0, -25.0, 60.0, 25.0), keep: vec![] };
    vec![acc, s, t, q]
}

#[test]
#[ignore = "baseline dump"]
fn zz_baseline_dump() {
    let out = std::env::var("BASE_OUT").expect("BASE_OUT");
    let none = Asks::default();
    let all = Asks { lead_in: Some(1.8), link_feed: Some(3000.0), ..none };
    for (tag, r, asks) in [("r0", None, none), ("r2", Some(2.0), none), ("r2-leads-feed", Some(2.0), all)] {
        for s in shapes(r, asks) {
            let mut txt = String::new();
            match generate(&s) {
                Ok((p, w)) => {
                    txt += &format!("notes {:?}\nwarnings {:?}\n", p.notes, w);
                    for (i, m) in p.moves.iter().enumerate() {
                        txt += &format!("{i} {:?} {:?}\n", p.role_of(i), m);
                    }
                }
                Err(e) => txt += &format!("REFUSED {e}\n"),
            }
            // posted NC: regenerate in a fresh world and post the setup.
            let (world, mut h) = world_for(&s);
            if let Ok(l) = acceptance::lower::lower(&world, &s.fixture) {
                use camcraft_app::commands::*;
                if let Ok(c) = CreateOperation::new(&world, acceptance::lower::OP, acceptance::lower::tool_name(&s.fixture), l.src, l.params.clone()) { h.execute(&world, c); }
                if let Ok(c) = EditOperationParams::with_area(&world, acceptance::lower::OP, l.params, l.area) { h.execute(&world, c); }
                if let Ok(c) = GenerateOperation::new(&world, acceptance::lower::OP) { h.execute(&world, c); }
                match camcraft_app::posting::post_setup_unwritten(&world) {
                    Ok(p) => txt += &format!("=== NC\n{}\n", p.program),
                    Err(e) => txt += &format!("=== NC REFUSED {e}\n"),
                }
            }
            std::fs::write(format!("{out}/{tag}-{}.txt", s.id.to_lowercase()), txt).expect("write");
        }
    }
}
