//! 3D Adaptive acceptance (phase 4 of the 3D adaptive design): each fixture
//! 3D-1 to 3D-5 is a synthetic part and its stock; `run` makes it a real
//! operation, the real Generate command and the post run, and one checker
//! that shares no code with the planner judges the posted path, check by
//! check (part clear, overhang, links, stair, order, descents in air).
//!
//! - A pin is one fixture and its theme; every pin holds every check too. A
//!   pin that fails today is ignored with the reason. No pin is loosened to
//!   pass.
//! - The checker's own tests plant each defect in a good hand-built path
//!   (`acceptance3d::check_tests`).
//! - `dump_pictures` writes the leftover-stock heat map of every fixture and
//!   the fine-stepdown comparison for `tools/adaptive3d-plots/render_phase4.py`.
//!
//! Run the pins in release: `cargo test --release -p camcraft-app --test
//! adaptive3d_acceptance -- --include-ignored --nocapture`.
//!
//! Gate map: covers app::operation (adaptive3d_op, generate), app::posting,
//! motion::machining3d::adaptive3d, motion::machining2d (adaptive_steered).
//! Provenance: our own acceptance laws and synthetic parts; no user part and
//! no vendor material consulted.

mod acceptance3d;

use acceptance3d::check::{judge, levels, Asked, Check, Fault};
use acceptance3d::fixture::{self, Fixture};
use acceptance3d::run::{run, Outcome, R};
use camcraft_app::cl::MoveKind;
use serde_json::{json, Value};

fn asked(f: &Fixture) -> Asked {
    Asked { top: f.top, bottom: f.bottom, coarse: f.coarse, fine: f.fine, radial: f.radial, axial: f.axial, r: R }
}

/// Generate, post and judge `f`: the outcome, every fault, the leftover grid.
fn judged(f: &Fixture) -> (Outcome, Vec<Fault>, acceptance3d::check::Grid, Vec<f64>) {
    let out = match run(f) {
        Ok(o) => o,
        Err(e) => panic!("{}: the product refused: {e}", f.id),
    };
    let (faults, grid, left) = judge(&out.path, &f.part, f.stock, &asked(f));
    println!("{} ({}): {} moves in {:.1} s", f.id, f.theme, out.path.moves.len(), out.seconds);
    for n in &out.path.notes {
        println!("  note: {n}");
    }
    for (blocks, w) in &out.warnings {
        println!("  warning ({}): {w}", if *blocks { "blocks" } else { "advisory" });
    }
    for x in &faults {
        println!("  FAULT {:?}: {}", x.check, x.what);
    }
    (out, faults, grid, left)
}

/// Every check holds, nothing blocks the post, and the post writes.
fn holds(f: &Fixture) -> Outcome {
    holds_but(f, &[])
}

/// As [`holds`], with the checks in `known` (a recorded gap) left to their
/// own pin.
fn holds_but(f: &Fixture, known: &[Check]) -> Outcome {
    let (out, faults, _, _) = judged(f);
    let blocking: Vec<&String> = out.warnings.iter().filter(|w| w.0).map(|w| &w.1).collect();
    assert!(blocking.is_empty(), "{}: blocking warnings {blocking:?}", f.id);
    assert!(out.post.is_ok(), "{}: the post refused: {:?}", f.id, out.post);
    let names: Vec<Check> = faults.iter().map(|x| x.check).filter(|c| !known.contains(c)).collect();
    assert!(names.is_empty(), "{}: faults {names:?}", f.id);
    out
}

/// The distinct Z of the planar cutting moves.
fn cut_levels(out: &Outcome) -> Vec<f64> {
    let mut zs: Vec<f64> = out.path.moves.iter().filter(|m| m.kind == MoveKind::Feed && (m.from.z - m.to.z).abs() < 1e-9).map(|m| (m.to.z * 1e4).round() / 1e4).collect();
    zs.sort_by(f64::total_cmp);
    zs.dedup();
    zs
}

#[test]
#[ignore = "heavy lane (release): 3D Adaptive acceptance"]
fn acc3d_1_ramp_holds_the_stair_and_the_order() {
    let f = fixture::ramp();
    let out = holds(&f);
    let fines = levels(&asked(&f)).into_iter().filter(|l| l.1).filter(|l| cut_levels(&out).iter().any(|z| (z - l.0).abs() < 1e-3)).count();
    assert!(fines > 0, "fine levels climb the ramp");
}

#[test]
#[ignore = "heavy lane (release): 3D Adaptive acceptance"]
fn acc3d_2_dome_holds_the_stair_on_a_curved_slope() {
    holds(&fixture::dome());
}

#[test]
#[ignore = "heavy lane (release): 3D Adaptive acceptance"]
fn acc3d_3_mushroom_is_never_undercut() {
    holds(&fixture::mushroom());
}

#[test]
#[ignore = "heavy lane (release): 3D Adaptive acceptance"]
fn acc3d_4_cavity_helixes_in_and_fines_enter_from_air() {
    let f = fixture::cavity();
    // The stair is pinned on its own below: a known gap.
    let out = holds_but(&f, &[Check::Stair]);
    let lv = levels(&asked(&f));
    let coarse: Vec<f64> = lv.iter().filter(|l| !l.1).map(|l| l.0).collect();
    // A helix: an arc that falls, ending on a coarse level.
    let helix = out.path.moves.iter().any(|m| m.arc.is_some() && m.to.z < m.from.z - 1e-6 && coarse.iter().any(|z| (m.to.z - z).abs() < 0.5 * f.coarse));
    assert!(helix, "a coarse level of the closed cavity enters by a helix");
}

/// The strict stair on 3D-4. Known gap: a thin fine band along the foot of
/// the cavity wall stops short in the steered planner (no start left), and
/// 2.5 mm stands at one spot against a 1.75 mm bound. The exact arc stock
/// model is the planned fix; see docs/decisions/adaptive3d-acceptance.md.
#[test]
#[ignore = "known 3D adaptive gap: thin fine bands stop short in the steered planner, see docs/decisions/adaptive3d-acceptance.md"]
fn acc3d_4_cavity_holds_the_stair() {
    holds(&fixture::cavity());
}

#[test]
#[ignore = "heavy lane (release): 3D Adaptive acceptance"]
fn acc3d_5_block_posts_no_fine_passes() {
    let f = fixture::block();
    let out = holds(&f);
    let fine: Vec<f64> = levels(&asked(&f)).into_iter().filter(|l| l.1).map(|l| l.0).collect();
    let cut = cut_levels(&out);
    assert!(!cut.iter().any(|z| fine.iter().any(|l| (l - z).abs() < 1e-3)), "no fine level is cut: {cut:?}");
}

fn grid_json(g: &acceptance3d::check::Grid, left: &[f64]) -> Value {
    let rows: Vec<Vec<f64>> = (0..g.ny).map(|iy| (0..g.nx).map(|ix| (left[iy * g.nx + ix] * 1000.0).round() / 1000.0).collect()).collect();
    json!({"x0": g.x0, "y0": g.y0, "cell": g.cell, "nx": g.nx, "ny": g.ny, "left": rows})
}

/// Cut time at the programmed feeds, rapids at 5 m/min (minutes).
fn cut_minutes(out: &Outcome) -> f64 {
    out.path
        .moves
        .iter()
        .map(|m| {
            let len = m.segments3(0.01).iter().map(|(a, b)| ((b.x - a.x).powi(2) + (b.y - a.y).powi(2) + (b.z - a.z).powi(2)).sqrt()).sum::<f64>();
            len / m.feed.unwrap_or(5000.0).max(1.0)
        })
        .sum()
}

fn case_json(f: &Fixture) -> Value {
    let (out, faults, grid, left) = judged(f);
    let fine_off = !(f.fine > 0.0 && f.fine < f.coarse);
    let worst = left.iter().copied().fold(0.0_f64, f64::max);
    let mean = left.iter().map(|l| l.max(0.0)).sum::<f64>() / left.len().max(1) as f64;
    json!({
        "id": f.id, "theme": f.theme, "fine": f.fine, "coarse": f.coarse, "fine_off": fine_off,
        "seconds": out.seconds, "moves": out.path.moves.len(), "minutes": cut_minutes(&out),
        "worst_left": worst, "mean_left": mean,
        "faults": faults.iter().map(|x| format!("{:?}: {}", x.check, x.what)).collect::<Vec<_>>(),
        "post": out.post.err(), "grid": grid_json(&grid, &left),
    })
}

#[test]
#[ignore = "heavy: picture data; set ADAPTIVE3D_ACC_JSON"]
fn dump_pictures() {
    let Ok(path) = std::env::var("ADAPTIVE3D_ACC_JSON") else { return };
    let heat: Vec<Value> = fixture::all().iter().map(case_json).collect();
    let dome = fixture::dome();
    let tuning: Vec<Value> = [0.0, 1.25, 2.5, 5.0].iter().map(|f| case_json(&dome.with_fine(*f))).collect();
    if let Err(e) = std::fs::write(&path, json!({"heat": heat, "tuning": tuning}).to_string()) {
        panic!("{path}: {e}");
    }
}
