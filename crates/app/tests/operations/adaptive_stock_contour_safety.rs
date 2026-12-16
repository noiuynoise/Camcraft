//! A picked stock contour is trusted for the stock (plan DA) and for nothing
//! else: with a WRONG contour the part gouge law still blocks the post and the
//! shank and holder laws and the fixtures still name their hits (a simulated
//! collision is advisory: one finding per operation), and the common case (a roughing's
//! outline picked inside a big setup stock, entered and linked in the air the
//! user declared) posts without a stock verdict against the setup stock.
//! Provenance: our own fixtures; no vendor material consulted.
//!
//! Gate map: covers app::operation (job, stock_contour_prism), app::posting
//! (verification_gate, post_setup_unwritten), app::posting_sim, sim::verify.

use super::adaptive_stock_contour::{CONTOUR, H, Job, job, job_with, op_of};
use crate::common::solid_part::P2;

use camcraft_app::cl::{MoveKind, Toolpath as ClPath};
use camcraft_app::commands::{GenerateOperation, ImportModel, TagFixture};
use camcraft_app::geometry::Mesh;
use camcraft_app::model;
use camcraft_app::operation::StockSide;
use camcraft_app::posting;
use camcraft_app::schema::Toolpath;
use camcraft_app::verify::Warning;
use flecs_ecs::prelude::*;

/// A contour that is wrong for this part: it stands 10 mm off the part's north side.
const WRONG: &[P2] = &[(-22.0, -22.0), (22.0, -22.0), (22.0, 30.0), (-22.0, 30.0)];

fn picked(j: &mut Job, contour: &[P2]) {
    let _ = contour;
    j.pick("stock", StockSide::Left).expect("picks");
    j.h.execute(&j.world, GenerateOperation::new(&j.world, "A1").expect("generate"));
}

fn cached(world: &World) -> Toolpath {
    let e = model::find_by_name(world, "A1").expect("op");
    model::toolpath_of(world, &e).expect("cached path")
}

fn blocking(world: &World) -> Vec<String> {
    posting::verification_gate(world)
}

/// The cached path with its first level of cuts drawn in toward the part's
/// middle, so they cut into the part. The stamp and the cached warnings stay.
fn cut_into_part(world: &World) -> usize {
    let tp = cached(world);
    let mut path: ClPath = tp.path.clone();
    let level = path.moves.iter().filter(|m| m.kind != MoveKind::Rapid && m.from.z == m.to.z && m.to.z < H - 0.01).map(|m| m.to.z).fold(f64::MIN, f64::max);
    let mut moved = 0;
    for m in &mut path.moves {
        if m.kind != MoveKind::Rapid && m.from.z == m.to.z && (m.to.z - level).abs() < 1e-9 {
            for p in [&mut m.from, &mut m.to] {
                p.x *= 0.4;
                p.y *= 0.4;
            }
            m.arc = None;
            moved += 1;
        }
    }
    let e = model::find_by_name(world, "A1").expect("op");
    e.entity_view(world).set(Toolpath::new(path, tp.warnings.clone()));
    moved
}

/// The clean case first: the same job posts clean, so each block below is the
/// tampering's doing and not the setup's.
#[test]
fn a_wrong_contour_still_blocks_a_cut_into_the_part() {
    let mut j = job(&[("stock", true, WRONG)]);
    picked(&mut j, WRONG);
    let clean = blocking(&j.world);
    assert!(clean.iter().all(|p| !p.contains("gouge")), "untouched path: {clean:?}");
    let moved = cut_into_part(&j.world);
    assert!(moved > 0, "a level of cuts was moved");
    let problems = blocking(&j.world);
    assert!(problems.iter().any(|p| p.starts_with("gouge: program cuts below the model")), "the part gouge law blocks the post: {problems:?}");
    let dir = std::env::temp_dir().join(format!("camcraft-stock-contour-gouge-{}.nc", std::process::id()));
    let err = posting::post_setup(&j.world, &dir).expect_err("blocked");
    assert!(err.contains("post blocked") && err.contains("gouge"), "{err}");
    assert!(!dir.exists(), "nothing written");
}

/// A fixture planted in the band after the plan is named, picked contour or not.
#[test]
fn a_wrong_contour_still_names_a_fixture_in_the_way() {
    use crate::common::solid_part::{plate, rect};
    let mut j = job(&[("stock", true, CONTOUR)]);
    picked(&mut j, CONTOUR);
    assert!(blocking(&j.world).iter().all(|p| !p.contains("fixture")), "no fixture yet");
    let mut tris = Vec::new();
    plate(&rect(23.0, -6.0, 36.0, 6.0), None, -1.0, H - 1.0, &mut tris);
    j.h.execute(&j.world, ImportModel::from_mesh("jaw", Mesh::from_facets(tris)));
    j.h.execute(&j.world, TagFixture::new(&j.world, "jaw", None).expect("tagged"));
    let report = posting::verification_report(&j.world);
    assert!(
        report.warnings.iter().any(|w| w.kind == posting::FIXTURE_COLLISIONS && w.op == "A1" && w.message.contains("strikes a fixture")),
        "{report:?}"
    );
    assert!(report.problems.iter().all(|p| !p.contains("strikes a fixture")), "advisory, it holds nothing: {report:?}");
}

/// A short flute under a wide shank, and one under a wide holder, in the
/// band beside a tall part: the shank or holder meets the part and is named.
fn deep_band(grind: impl Fn(&mut camcraft_app::tools::Tool)) -> Result<Vec<Warning>, String> {
    let mut j = job_with(&[("stock", true, CONTOUR)], 20.0, grind);
    j.pick("stock", StockSide::Left)?;
    let (_, warnings) = j.generate()?;
    let _ = op_of(&j.world);
    Ok(warnings)
}

#[test]
fn a_wrong_contour_still_names_a_shank_in_the_part() {
    let out = deep_band(|t| {
        t.flute_len = 3.0;
        t.shank_d = 16.0;
        t.shank_len = 60.0;
    });
    match out {
        Ok(w) => assert!(w.iter().any(|w| matches!(w, Warning::ShankHit { part: true, .. }) && !w.blocks_post()), "{:?}", w.first()),
        Err(why) => assert!(why.contains("shank"), "refused by name: {why}"),
    }
}

#[test]
fn a_wrong_contour_still_names_a_holder_in_the_part() {
    let out = deep_band(|t| {
        t.flute_len = 3.0;
        t.shank_d = t.diameter;
        t.shank_len = 1.0;
        t.holder_d = 30.0;
        t.holder_len = 40.0;
    });
    match out {
        // The one finding names the stack: a holder meeting the part reads as ShankHit too.
        Ok(w) => assert!(w.iter().any(|w| matches!(w, Warning::ShankHit { part: true, .. } | Warning::HolderHit { part: true, .. }) && !w.blocks_post() && w.to_string().contains("holder")), "{:?}", w.first()),
        Err(why) => assert!(why.contains("holder"), "refused by name: {why}"),
    }
}

/// The main use: a big setup stock, no earlier operation, the roughing's
/// outline 2 mm round the part picked, the tool entering and linking in the
/// air that was declared. Nothing about the setup stock blocks or warns.
#[test]
fn the_main_use_posts_with_no_stock_verdict_against_the_setup_stock() {
    let mut j = job(&[("stock", true, CONTOUR)]);
    picked(&mut j, CONTOUR);
    let tp = cached(&j.world);
    let bad: Vec<_> = tp.warnings.iter().filter(|w| w.blocks_post()).collect();
    assert!(bad.is_empty(), "generator verdict: {bad:?}");
    let gate = blocking(&j.world);
    assert!(gate.is_empty(), "post gate: {gate:?}");
    let posted = posting::post_setup_unwritten(&j.world);
    assert!(posted.is_ok(), "the program posts: {:?}", posted.err());
}

/// A contour wholly inside the part is refused by name with no loop set to
/// Outside, too (loops Inside, or none at all).
#[test]
fn a_contour_wholly_inside_the_part_is_refused_without_an_outside_loop() {
    use camcraft_app::commands::SetOperationGeometry;
    use camcraft_app::operation::{LoopSide, LoopSideRow, SrcRef};
    let inside: &[P2] = &[(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)];
    let mut j = job(&[("in", true, inside)]);
    let op = op_of(&j.world);
    let SrcRef::Selection(picks) = op.src.clone() else { panic!("a selection") };
    let rows = picks.iter().map(|pick| LoopSideRow { pick: pick.clone(), side: LoopSide::Inside }).collect();
    j.h.execute(&j.world, SetOperationGeometry::with_loop_sides(&j.world, "A1", picks, rows).expect("sides"));
    j.pick("in", StockSide::Left).expect("picks");
    let why = j.generate().expect_err("refused");
    assert!(why.contains("wholly inside the part") && why.contains("nothing of the stock stands outside"), "{why}");
}
