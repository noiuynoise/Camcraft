//! Dump of the app-path Steered plans of ACC-2, S, T and Q as viewer case
//! JSON (`docs/handoff/adaptive-2d/tools/viewer/build.py`), to set beside the
//! planner-test dumps. `#[ignore]`: it writes files.
//!
//! Run in release (the name filter is needed: the acceptance module's own
//! tests are compiled in too):
//!   VIEWER_OUT=/workspace/viewer-data cargo test --release --locked -p
//!   camcraft-app --test steered_viewer_dump -- --ignored --nocapture dump
//! `VIEWER_OUT` is the PARENT dir: the files go to `$VIEWER_OUT/app-r0/` (no
//! minimum radius) and `$VIEWER_OUT/app-r2/` (2 mm), one `<id>.json` each
//! (`acc-2`, `s`, `t`, `q`) holding `{"cases": [case], "tool_r": 5}`.
//!
//! What a case holds, and where it comes from:
//! - walks: each run of `MoveRole::Cut` moves is one walk; every segment is
//!   marked cut. `loads` are NOT read: they are 0 for each segment (the app
//!   path keeps no per-move load), so the viewer's load colouring is flat.
//! - links: the moves between two walks (FloorLink, AwayLink, Descent,
//!   rapids, leads) as 3D legs `[x0,y0,z0,x1,y1,z1,len]`, filed before the
//!   next walk. Moves after the last walk (the retract) are not drawn.
//! - stats: `cut_len` and `link_len` are summed from the toolpath (3D chord;
//!   link = every non-Cut move between walks); `air_len` is 0 (the walks are
//!   Cut moves only). `worst`, `limit` and `rest_pct` are read from the plan
//!   notes only when a note carries "worst load X (limit Y)" or "rest P %",
//!   else 0. The path's own notes and warnings go in `notes`.
//! - stock / keep: the synthetic polygons of the shapes (keep = the part
//!   inside the stock), not read back from the world.
//! - a refused case is `{"refused": text}` with the same stock/keep.
//!
//! One Z level: top 5, bottom 0, step 5. Tool d 10 (EM-1000-4FL).
//! Gate map: covers app::operation (generate, Steered arm),
//! motion::machining2d (adaptive_steered), sim::verify (warning).
//! Provenance: our own synthetic fixtures; no user part, no vendor material.

mod acceptance;

mod viewer_case;

use acceptance::fixture::{Asks, acc2};
use acceptance::geom::rect;
use acceptance::run::Outcome;
use serde_json::json;
use viewer_case::{Poly, Shape, base, case, generate};

#[allow(dead_code, unused_imports)]
use acceptance::check::Check::{self, *};

#[allow(dead_code)]
const CLEARS: &[Check] = &[PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const LOAD: &[Check] = CLEARS;
#[allow(dead_code)]
const AIR: &[Check] = CLEARS;
#[allow(dead_code)]
const POSTS: &[Check] = CLEARS;
#[allow(dead_code)]
const LINKS: &[Check] = &[LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const LEADS: &[Check] = &[LeadIn, LeadOut, LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const RADIUS: &[Check] = &[MinRadius, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const FEEDS: &[Check] = &[Feeds, LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const NONE: Asks = Asks { lead_in: None, lead_out: None, rise_in: None, rise_out: None, min_radius: None, link_feed: None };
#[allow(dead_code)]
const ARCS: Asks = Asks { lead_in: Some(3.0), lead_out: Some(3.0), rise_in: Some(1.0), rise_out: Some(1.0), ..NONE };
#[allow(dead_code)]
const BOTH: Asks = Asks { min_radius: Some(2.0), lead_in: Some(1.8), lead_out: Some(1.8), ..ARCS };
#[allow(dead_code)]
const FAST: Asks = Asks { link_feed: Some(3000.0), ..NONE };
#[allow(dead_code)]
const ALL: Asks = Asks { link_feed: FAST.link_feed, ..BOTH };

fn shapes(r: Option<f64>) -> Vec<Shape> {
    let hept = acc2();
    let hept_wall = hept.part.wall.clone();
    let acc = Shape { id: "ACC-2", name: "Seven-sided part in a square block", stock: rect(-44.0, -44.0, 44.0, 44.0), keep: vec![hept_wall], stock_mesh: None, fixture: base(hept, r) };

    let boss = rect(-15.0, -22.0, 15.0, 0.0);
    let mut sf = acc2();
    sf.part.wall = boss.clone();
    sf.stock = ((-35.0, -35.0), (35.0, 35.0));
    let u: Poly = vec![(-35.0, -35.0), (35.0, -35.0), (35.0, 35.0), (12.0, 35.0), (12.0, 12.0), (-12.0, 12.0), (-12.0, 35.0), (-35.0, 35.0)];
    let s = Shape { id: "S", name: "concave (U) stock round a boss", fixture: base(sf, r), stock_mesh: Some(u.clone()), stock: u, keep: vec![boss] };

    let diamond: Poly = vec![(35.0, 0.0), (15.0, 20.0), (-5.0, 0.0), (15.0, -20.0)];
    let mut tf = acc2();
    tf.part.wall = diamond.clone();
    tf.stock = ((-35.0, -35.0), (35.0, 35.0));
    let t = Shape { id: "T", name: "diamond touching +X stock edge at a point", fixture: base(tf, r), stock_mesh: None, stock: rect(-35.0, -35.0, 35.0, 35.0), keep: vec![diamond] };

    // Q: a slab larger than the stock with a through channel (14 wide) that
    // runs past both stock ends; the channel (the hole, Inside) is machined.
    let mut qf = acc2();
    qf.part.wall = rect(-90.0, -30.0, 90.0, 30.0);
    qf.part.hole = Some(rect(-80.0, -7.0, 80.0, 7.0)); // ends 20 mm past the stock, so a start clears it
    qf.picks = vec![acceptance::fixture::LoopPick { at: acceptance::fixture::Loop::Hole, side: acceptance::fixture::MachiningSide::Inside }];
    qf.helix_radius = 1.0;
    qf.stock = ((-60.0, -25.0), (60.0, 25.0));
    let q = Shape {
        id: "Q",
        name: "long 14 wide channel, open at both ends",
        fixture: base(qf, r),
        stock_mesh: None,
        stock: rect(-60.0, -25.0, 60.0, 25.0),
        keep: vec![rect(-60.0, -25.0, 60.0, -7.0), rect(-60.0, 7.0, 60.0, 25.0)],
    };
    vec![acc, s, t, q]
}

#[test]
#[ignore = "writes the viewer dumps under $VIEWER_OUT"]
fn dump_app_steered_plans() {
    let Ok(out) = std::env::var("VIEWER_OUT") else { panic!("set VIEWER_OUT to the parent dir of app-r0 and app-r2") };
    for (dir, r) in [("app-r0", None), ("app-r2", Some(2.0))] {
        let d = std::path::Path::new(&out).join(dir);
        std::fs::create_dir_all(&d).expect("out dir");
        for s in shapes(r) {
            let res = generate(&s);
            let c = case(&s, &res);
            match &res {
                Ok((p, _)) => println!("{dir} {}: moves {}, cut {:.1} mm, link {:.1} mm, walks {}", s.id, p.moves.len(), c["stats"]["cut_len"].as_f64().unwrap_or(0.0), c["stats"]["link_len"].as_f64().unwrap_or(0.0), c["walks"].as_array().map_or(0, Vec::len)),
                Err(e) => println!("{dir} {}: REFUSED {e}", s.id),
            }
            let doc = json!({"cases": [c], "tool_r": 5.0});
            let name = format!("{}.json", s.id.to_lowercase());
            std::fs::write(d.join(name), serde_json::to_string(&doc).expect("json")).expect("write");
        }
    }
}

/// The count in a "N <what> leads do not fit" note, 0 when there is none.
fn misfit_count(p: &camcraft_app::cl::Toolpath, what: &str) -> usize {
    let key = format!(" {what} leads do not fit");
    p.notes.iter().filter(|n| n.contains(&key)).filter_map(|n| n.split("adaptive (steered): ").nth(1)?.split_whitespace().next()?.parse::<usize>().ok()).sum()
}

/// Prints, per shape and minimum radius, the XY arcs posted (runs of `Lead`
/// moves) against the XY and vertical misfits of the notes.
#[test]
#[ignore = "slow: generates the four shapes twice; prints the XY fit table"]
fn xy_lead_fit_table() {
    use camcraft_app::cl::MoveRole;
    for (label, r) in [("r=None", None), ("r=2", Some(2.0))] {
        for s in shapes(r) {
            match generate(&s) {
                Ok((p, _)) => {
                    let idx: Vec<usize> = (0..p.moves.len()).filter(|&i| p.role_of(i) == Some(MoveRole::Lead)).collect();
                    let runs = idx.iter().enumerate().filter(|&(k, &i)| k == 0 || idx[k - 1] + 1 != i).count();
                    eprintln!("XYFIT {label} {}: xy arcs {runs}, xy misfits {}, vertical misfits {}", s.id, misfit_count(&p, "XY"), misfit_count(&p, "vertical"));
                }
                Err(e) => eprintln!("XYFIT {label} {}: REFUSED {e}", s.id),
            }
        }
    }
}

// `Outcome` is part of the acceptance module's surface; keep the import used.
#[allow(dead_code)]
fn _outcome(_: Outcome) {}
