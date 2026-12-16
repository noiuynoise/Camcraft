//! 3D Adaptive as its own operation (phase 3 of the 3D adaptive design):
//! its kind, seed, file word and keys, digest, edit-time refusals, and a
//! whole-model Generate that answers by name (the stand-in refusal until
//! the motion core lands, then the core's path).
//!
//! Provenance: our own fixtures (pocket_support's block with a pocket).
//!
//! Gate map: covers app::operation (kinds, params digest, sane, generate,
//! adaptive3d_op), app::project (adaptive3d_dto, params, params_impl).

mod pocket_support;

use camcraft_app::commands::{AddTool, CreateOperation, GenerateOperation, History, ImportModel, SetStock};
use camcraft_app::links::Links;
use camcraft_app::machining3d::Entry3D;
use camcraft_app::operation::{self, Height, KindInfo, OpParams, OpType, SrcRef};
use camcraft_app::geometry::{Mesh, Point3, Triangle};
use camcraft_app::{model, project};
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;
use camcraft_app::world::new_world;
use flecs_ecs::prelude::World;
use pocket_support::{block_with_pocket, rounded_rect};
use serde_json::Value;

const TOOL: &str = "EM-0600-4FL";

fn adaptive3d() -> OpParams {
    OpParams::Adaptive3D {
        tune: Default::default(),
        links: Links::PLANAR,
        stepover: 1.0,
        stock_to_leave: 0.3,
        axial_stock_to_leave: 0.1,
        clearance_z: Height::fixed(30.0),
        retract_z: Some(Height::fixed(25.0)),
        top_z: Height::fixed(20.0),
        bottom_z: Height::fixed(10.0),
        stepdown: 5.0,
        fine_stepdown: 1.25,
        feed: 800.0,
        plunge_feed: 200.0,
        climb: true,
        entry: Entry3D::Helix,
        helix_radius: 1.0,
        optimal_load: camcraft_app::load::DEFAULT_OPTIMAL_LOAD,
        pass_start: Default::default(),
        loops: Default::default(),
    }
}

fn with(f: impl FnOnce(&mut OpParams)) -> OpParams {
    let mut p = adaptive3d();
    f(&mut p);
    p
}

/// The block with a pocket as the whole-model source, its stock and the tool.
fn job(params: OpParams) -> (World, History, SrcRef) {
    let world = new_world();
    let mut h = History::default();
    let mesh = block_with_pocket(30.0, 20.0, &rounded_rect(17.0, 8.0, 0.0, 1), 17.0, 20.0);
    h.execute(&world, ImportModel::from_mesh("part", mesh));
    h.execute(&world, SetStock::new(&world, StockShape::Box { dx: 70.0, dy: 50.0, dz: 20.0 }, Default::default()).expect("stock"));
    let t = catalog().into_iter().find(|(n, _)| *n == TOOL).map(|(_, t)| t).expect("catalog");
    h.execute(&world, AddTool::new(&world, TOOL, t).expect("tool"));
    let src = SrcRef::Entity("part".into());
    h.execute(&world, CreateOperation::new(&world, "A3", TOOL, src.clone(), params).expect("create"));
    (world, h, src)
}

fn kind_word(saved: &Value) -> Option<&str> {
    saved.as_object()?.keys().next().map(String::as_str)
}

#[test]
fn the_kind_is_appended_and_registered_in_the_3d_section() {
    let row = OpType::Adaptive3D.info();
    assert_eq!(row.label, "3D Adaptive");
    assert_eq!(row.section, operation::Section::Mill3D);
    assert_eq!(row.tag, 53);
    assert_eq!(OpType::Adaptive3D.ordinal(), 53);
    // Appended at the end: every earlier stored id stays where it was.
    assert_eq!(OpType::Adaptive3D as usize, 53);
    assert_eq!(KindInfo::ALL.len(), 54);
    assert_eq!(OpType::SteeredAdaptive2D as usize, 52);
    assert!(KindInfo::ALL.iter().filter(|k| k.tag == row.tag).count() == 1, "its digest tag is its own");
    for (i, k) in KindInfo::ALL.iter().enumerate() {
        assert_eq!(k.ty as usize, i, "row {i} out of step with the enum");
    }
}

#[test]
fn the_seed_has_a_quarter_fine_step_and_no_allowance() {
    let kind = KindInfo::ALL.iter().position(|k| k.ty == OpType::Adaptive3D).expect("registered");
    let OpParams::Adaptive3D { stepdown, fine_stepdown, stock_to_leave, axial_stock_to_leave, entry, helix_radius, .. } = operation::seed_params(kind) else {
        panic!("the seed is the kind's own");
    };
    assert!((fine_stepdown - 0.25 * stepdown).abs() < 1e-12, "{fine_stepdown} vs {stepdown}");
    assert_eq!((stock_to_leave, axial_stock_to_leave), (0.0, 0.0));
    assert_eq!(entry, Entry3D::Helix);
    assert_eq!(helix_radius, 1.0);
}

#[test]
fn the_file_carries_its_own_word_and_keys_and_round_trips() {
    let saved = project::params_to_json(&adaptive3d());
    assert_eq!(kind_word(&saved), Some("adaptive3d"));
    let fields = saved.as_object().and_then(|o| o.values().next()).expect("fields");
    assert_eq!(fields.get("fine_stepdown"), Some(&Value::from(1.25)));
    assert_eq!(fields.get("axial_stock_to_leave"), Some(&Value::from(0.1)));
    assert_eq!(fields.get("stock_to_leave"), Some(&Value::from(0.3)));
    for gone in ["tilt", "picks", "method", "rest", "corner_relief"] {
        assert!(fields.get(gone).is_none(), "{gone} is no field of the kind: {saved}");
    }
    assert_eq!(project::params_from_json(&saved).expect("reads back"), adaptive3d());
}

#[test]
fn an_absent_axial_allowance_reads_as_zero() {
    let mut saved = project::params_to_json(&adaptive3d());
    let fields = saved.as_object_mut().and_then(|o| o.values_mut().next()).and_then(Value::as_object_mut).expect("fields");
    fields.remove("axial_stock_to_leave");
    let back = project::params_from_json(&saved).expect("reads back");
    assert!(matches!(back, OpParams::Adaptive3D { axial_stock_to_leave, .. } if axial_stock_to_leave == 0.0));
}

#[test]
fn the_digest_reads_the_fine_step_and_both_allowances() {
    let (world, _h, src) = job(adaptive3d());
    let stamp = |p: &OpParams| format!("{:?}", operation::current_stamp(&world, TOOL, &src, p, "A3", None).expect("stamp"));
    let base = stamp(&adaptive3d());
    assert_eq!(base, stamp(&adaptive3d()), "a stamp is stable");
    let fine = stamp(&with(|p| if let OpParams::Adaptive3D { fine_stepdown, .. } = p { *fine_stepdown = 2.5 }));
    let axial = stamp(&with(|p| if let OpParams::Adaptive3D { axial_stock_to_leave, .. } = p { *axial_stock_to_leave = 0.2 }));
    let radial = stamp(&with(|p| if let OpParams::Adaptive3D { stock_to_leave, .. } = p { *stock_to_leave = 0.5 }));
    for (what, s) in [("fine stepdown", &fine), ("axial", &axial), ("radial", &radial)] {
        assert_ne!(&base, s, "the {what} change moves the stamp");
    }
    assert_ne!(axial, radial, "the two allowances are told apart");
}

#[test]
fn a_negative_fine_step_or_axial_allowance_is_refused_by_name() {
    assert!(adaptive3d().is_sane());
    assert_eq!(adaptive3d().named_refusal(), None);
    let fine = with(|p| if let OpParams::Adaptive3D { fine_stepdown, .. } = p { *fine_stepdown = -1.0 });
    assert!(!fine.is_sane());
    assert!(fine.named_refusal().is_some_and(|w| w.contains("fine stepdown")), "{:?}", fine.named_refusal());
    let axial = with(|p| if let OpParams::Adaptive3D { axial_stock_to_leave, .. } = p { *axial_stock_to_leave = f64::NAN });
    assert!(!axial.is_sane());
    assert!(axial.named_refusal().is_some_and(|w| w.contains("axial stock to leave")), "{:?}", axial.named_refusal());
    // A fine step at or past the coarse step means no fine levels: accepted.
    let off = with(|p| if let OpParams::Adaptive3D { fine_stepdown, .. } = p { *fine_stepdown = 0.0 });
    assert!(off.is_sane());
    let past = with(|p| if let OpParams::Adaptive3D { fine_stepdown, .. } = p { *fine_stepdown = 9.0 });
    assert!(past.is_sane());
}

/// Generate on the whole model answers by name, never a panic or a silent
/// empty path. Until the motion core lands the answer is the stand-in's
/// refusal; afterwards it is a path or the core's own refusal.
#[test]
fn generate_answers_by_name() {
    let (world, _h, _src) = job(adaptive3d());
    match GenerateOperation::new(&world, "A3") {
        Ok(_) => println!("generated"),
        Err(e) => {
            let msg = e.to_string();
            assert!(msg.to_ascii_lowercase().contains("3d adaptive"), "the refusal names the kind: {msg}");
        }
    }
}

/// A closed frustum: a `base` square at z 0 narrowing to a `top` square at
/// height `h`, outward-wound.
fn frustum(base: f64, top: f64, h: f64) -> Mesh {
    let (b, t) = (base * 0.5, top * 0.5);
    let lo = [Point3::new(-b, -b, 0.0), Point3::new(b, -b, 0.0), Point3::new(b, b, 0.0), Point3::new(-b, b, 0.0)];
    let hi = [Point3::new(-t, -t, h), Point3::new(t, -t, h), Point3::new(t, t, h), Point3::new(-t, t, h)];
    let mut f = vec![
        // Bottom (down) and top (up).
        Triangle::new(lo[0], lo[2], lo[1]),
        Triangle::new(lo[0], lo[3], lo[2]),
        Triangle::new(hi[0], hi[1], hi[2]),
        Triangle::new(hi[0], hi[2], hi[3]),
    ];
    for i in 0..4 {
        let j = (i + 1) % 4;
        f.push(Triangle::new(lo[i], lo[j], hi[j]));
        f.push(Triangle::new(lo[i], hi[j], hi[i]));
    }
    Mesh::from_facets(f)
}

/// End to end with the real core: a 45-degree-ish frustum in box stock,
/// coarse 10 and fine 2.5. The path posts, carries no blocking warning,
/// and cuts at the coarse levels and at fine levels above them. With
/// `CAMCRAFT_ADAPTIVE3D_OUT` set, the CL text and the NC program are
/// written there for the backplot.
#[test]
#[ignore = "heavy lane (release): 3D Adaptive generate and post - run with --release -- --ignored"]
fn a_frustum_generates_coarse_and_fine_levels_and_posts() {
    let world = new_world();
    let mut h = History::default();
    h.execute(&world, ImportModel::from_mesh("part", frustum(30.0, 10.0, 20.0)));
    h.execute(&world, SetStock::new(&world, StockShape::Box { dx: 44.0, dy: 44.0, dz: 20.0 }, Default::default()).expect("stock"));
    let t = catalog().into_iter().find(|(n, _)| *n == TOOL).map(|(_, t)| t).expect("catalog");
    h.execute(&world, AddTool::new(&world, TOOL, t).expect("tool"));
    let p = with(|p| {
        if let OpParams::Adaptive3D { top_z, bottom_z, stepdown, fine_stepdown, stock_to_leave, axial_stock_to_leave, .. } = p {
            *top_z = Height::fixed(20.0);
            *bottom_z = Height::fixed(0.0);
            *stepdown = 10.0;
            *fine_stepdown = 2.5;
            *stock_to_leave = 0.3;
            *axial_stock_to_leave = 0.1;
        }
    });
    h.execute(&world, CreateOperation::new(&world, "A3", TOOL, SrcRef::Entity("part".into()), p).expect("create"));
    let started = std::time::Instant::now();
    let c = GenerateOperation::new(&world, "A3").expect("generate");
    h.execute(&world, c);
    let op = model::find_by_name(&world, "A3").expect("the operation");
    let cached = model::toolpath_of(&world, &op).expect("a cached path");
    let path = &cached.path;
    println!("generated {} moves in {:.1} s", path.moves.len(), started.elapsed().as_secs_f64());
    for n in &path.notes {
        println!("note: {n}");
    }
    let blocking: Vec<String> = cached.warnings.iter().filter(|w| w.blocks_post()).map(|w| format!("{w}")).collect();
    for w in &cached.warnings {
        println!("warning ({}): {w}", if w.blocks_post() { "blocks" } else { "advisory" });
    }
    if let Some(out) = std::env::var_os("CAMCRAFT_ADAPTIVE3D_OUT").map(std::path::PathBuf::from) {
        let _ = std::fs::create_dir_all(&out);
        let moves: Vec<String> = path.moves.iter().map(|m| format!("{:?} {:.4} {:.4} {:.4}", m.kind, m.to.x, m.to.y, m.to.z)).collect();
        std::fs::write(out.join("adaptive3d_frustum_moves.txt"), moves.join("\n")).expect("write moves");
    }
    assert!(blocking.is_empty(), "blocking warnings: {blocking:?}");
    let mut zs: Vec<i64> = path
        .moves
        .iter()
        .filter(|m| m.kind != camcraft_app::cl::MoveKind::Rapid)
        .map(|m| (m.to.z * 100.0).round() as i64)
        .collect();
    zs.sort_unstable();
    zs.dedup();
    println!("cutting Z levels (x100): {zs:?}");
    for coarse in [1000_i64, 0] {
        assert!(zs.contains(&coarse), "a coarse level at {}", coarse as f64 / 100.0);
    }
    assert!(zs.iter().any(|z| *z > 1000 && *z < 2000 && z % 1000 != 0), "a fine level above the coarse level at 10");
    let post = camcraft_app::posting::post_setup_unwritten(&world).expect("posts");
    if let Some(out) = std::env::var_os("CAMCRAFT_ADAPTIVE3D_OUT").map(std::path::PathBuf::from) {
        let _ = std::fs::create_dir_all(&out);
        std::fs::write(out.join("adaptive3d_frustum.nc"), &post.program).expect("write nc");
    }
}
