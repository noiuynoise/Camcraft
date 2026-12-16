//! The machined side of each picked loop and the stock contour of a 2D
//! Adaptive save and load whole, step the file above every earlier step,
//! and leave a file without them at its old version and bytes.
//! Provenance: our own file format (`project/loop_side_dto.rs`).
//!
//! Gate map: covers app::project (wire, apply, file), app::operation
//! (loop_side, loop_rows), app::commands (SetOperationGeometry,
//! EditOperationParams).

use camcraft_app::commands::{AddTool, CreateOperation, EditOperationParams, History, ImportModel, SetOperationGeometry, SetStock};
use camcraft_app::geometry::{Point3, cube};
use camcraft_app::model;
use camcraft_app::operation::{
    self, AdaptiveLoops, FeatureSel, GeoSel, LoopSide, LoopSideRow, OpParams, OpType, SrcRef, StockContour, StockSide, seed_params,
};
use camcraft_app::project::{self, LOOP_SIDE_PROJECT_VERSION, PROJECT_VERSION};
use camcraft_app::schema::Location;
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;
use camcraft_app::world::new_world;
use flecs_ecs::prelude::World;

const TOOL: &str = "EM-0600-4FL";

/// The top and the bottom face of the block, by their height (the sense of
/// a face's normal is not stated).
fn faces(world: &World) -> [GeoSel; 2] {
    let e = model::find_by_name(world, "part").expect("model");
    let f = model::features_of(world, &e).expect("features");
    [10.0, 0.0].map(|z: f64| {
        let face = f
            .faces
            .iter()
            .find(|face| face.loops.iter().flat_map(|l| &l.verts).all(|&v| (f.verts[v as usize][2] - z).abs() < 1e-9))
            .expect("a flat face");
        GeoSel { entity: "part".into(), feature: FeatureSel::Face(face.id) }
    })
}

fn world() -> (World, History) {
    let world = new_world();
    let mut h = History::default();
    h.execute(&world, ImportModel::from_mesh("part", cube(Point3::new(-20.0, -15.0, 0.0), Point3::new(20.0, 15.0, 10.0))));
    let stock = SetStock::new(&world, StockShape::Box { dx: 60.0, dy: 50.0, dz: 10.0 }, Location::default());
    h.execute(&world, stock.expect("stock"));
    let tool = catalog().into_iter().find(|(n, _)| *n == TOOL).map(|(_, t)| t).expect("catalog");
    h.execute(&world, AddTool::new(&world, TOOL, tool).expect("tool"));
    let src = SrcRef::Selection(vec![faces(&world)[0].clone()]);
    let params = seed_params(OpType::Adaptive2D.ordinal());
    h.execute(&world, CreateOperation::new(&world, "A1", TOOL, src, params).expect("create"));
    (world, h)
}

fn loops_of(world: &World) -> AdaptiveLoops {
    match params_of(world) {
        OpParams::Adaptive2D { loops, .. } => loops,
        other => panic!("not a 2D Adaptive: {other:?}"),
    }
}

fn params_of(world: &World) -> OpParams {
    let e = model::find_by_name(world, "A1").expect("op");
    model::operation_of(world, &e).expect("operation").params
}

fn with_loops(world: &World, loops: AdaptiveLoops) -> OpParams {
    let mut params = params_of(world);
    if let OpParams::Adaptive2D { loops: l, .. } = &mut params {
        *l = loops;
    }
    params
}

fn version(text: &str) -> u64 {
    serde_json::from_str::<serde_json::Value>(text).expect("json")["version"].as_u64().expect("version")
}

fn outside(pick: &GeoSel) -> Vec<LoopSideRow> {
    vec![LoopSideRow { pick: pick.clone(), side: LoopSide::Outside }]
}

#[test]
fn a_loop_side_and_a_stock_contour_round_trip_and_step_the_version() {
    let (world, mut h) = world();
    let [top, _] = faces(&world);
    let want = AdaptiveLoops { sides: outside(&top), stock_contour: vec![StockContour::StockOutline] };
    h.execute(&world, EditOperationParams::new(&world, "A1", with_loops(&world, want.clone())).expect("edit"));
    let text = project::save_text(&world).expect("save");
    assert_eq!(version(&text), u64::from(LOOP_SIDE_PROJECT_VERSION), "a loop side steps the file");
    let back = new_world();
    project::open(&back, &text).expect("open");
    assert_eq!(loops_of(&back), want);
    assert_eq!(project::save_text(&back).expect("save again"), text, "byte-identical round trip");

    // The stock contour alone is kept too, and steps the file.
    let only = AdaptiveLoops { sides: Vec::new(), ..want };
    h.execute(&world, EditOperationParams::new(&world, "A1", with_loops(&world, only.clone())).expect("edit"));
    let text = project::save_text(&world).expect("save");
    assert_eq!(version(&text), u64::from(LOOP_SIDE_PROJECT_VERSION));
    let back = new_world();
    project::open(&back, &text).expect("open");
    assert_eq!(loops_of(&back), only);
}

#[test]
fn an_adaptive_without_them_keeps_its_version_and_keys() {
    let (world, _) = world();
    let text = project::save_text(&world).expect("save");
    assert_eq!(version(&text), u64::from(PROJECT_VERSION), "nothing stated, no step");
    assert!(!text.contains("loop_sides") && !text.contains("stock_contour"), "no new key is written: {text}");
    let back = new_world();
    project::open(&back, &text).expect("open");
    assert_eq!(loops_of(&back), AdaptiveLoops::default(), "each loop Inside, no stock contour chosen");
}

#[test]
fn an_older_reader_refuses_the_file() {
    const { assert!(LOOP_SIDE_PROJECT_VERSION > project::WCS_FROM_PIVOT_PROJECT_VERSION) };
    const { assert!(project::NEWEST_PROJECT_VERSION >= LOOP_SIDE_PROJECT_VERSION) };
}

#[test]
fn a_row_on_a_point_and_two_rows_on_one_loop_are_refused() {
    let (world, _) = world();
    let [top, _] = faces(&world);
    let mut two = outside(&top);
    two.push(LoopSideRow { pick: top.clone(), side: LoopSide::Inside });
    assert!(!with_loops(&world, AdaptiveLoops { sides: two, stock_contour: Vec::new() }).is_sane());
    let point = GeoSel { feature: FeatureSel::Vertex(7), ..top };
    assert!(!with_loops(&world, AdaptiveLoops { sides: outside(&point), stock_contour: Vec::new() }).is_sane());
    let twice = vec![StockContour::StockOutline; 2];
    assert!(!with_loops(&world, AdaptiveLoops { sides: Vec::new(), stock_contour: twice }).is_sane());
}

#[test]
fn a_row_lives_and_leaves_with_its_pick() {
    let (world, mut h) = world();
    let [top, bottom] = faces(&world);
    // A side on a loop that is not picked is refused by name.
    let stray = with_loops(&world, AdaptiveLoops { sides: outside(&bottom), stock_contour: Vec::new() });
    let why = EditOperationParams::new(&world, "A1", stray).err().expect("a stray side is refused").to_string();
    assert!(why.contains("is not a pick of this operation"), "{why}");
    // Picks and sides land in one command, and one undo takes back both.
    let both = SetOperationGeometry::with_loop_sides(&world, "A1", vec![top.clone(), bottom.clone()], outside(&top));
    h.execute(&world, both.expect("pick"));
    assert_eq!(loops_of(&world).side_of(&top), LoopSide::Outside);
    assert_eq!(loops_of(&world).side_of(&bottom), LoopSide::Inside);
    // A re-pick that keeps the loop keeps its side; one that drops it drops it.
    h.execute(&world, SetOperationGeometry::new(&world, "A1", vec![top.clone()]).expect("re-pick"));
    assert_eq!(loops_of(&world).sides, outside(&top));
    h.execute(&world, SetOperationGeometry::new(&world, "A1", vec![bottom]).expect("re-pick"));
    assert_eq!(loops_of(&world).sides, Vec::new());
    h.undo(&world);
    assert_eq!(loops_of(&world).sides, outside(&top));
    h.undo(&world);
    h.undo(&world);
    assert_eq!(loops_of(&world), AdaptiveLoops::default());
}

#[test]
fn only_an_outside_loop_moves_the_stamp() {
    let (world, _) = world();
    let [top, _] = faces(&world);
    let digest = |sides: Vec<LoopSideRow>, stock_contour: Vec<StockContour>| {
        let entity = model::find_by_name(&world, "A1").expect("op");
        let mut op = model::operation_of(&world, &entity).expect("operation");
        op.params = with_loops(&world, AdaptiveLoops { sides, stock_contour });
        camcraft_app::operation::op_stamp(&world, &op, "A1").expect("a stamp")
    };
    let plain = digest(Vec::new(), Vec::new());
    let inside = vec![LoopSideRow { pick: top.clone(), side: LoopSide::Inside }];
    assert_eq!(plain, digest(inside, vec![StockContour::StockOutline]), "nothing reads them while every loop is Inside");
    let assumed = digest(outside(&top), Vec::new());
    assert_ne!(plain, assumed);
    assert_ne!(assumed, digest(outside(&top), vec![StockContour::StockOutline]), "the choice takes the warning back");
}

/// A kind change drops the rows with the params they are on.
#[test]
fn a_retype_drops_the_rows() {
    let (world, _) = world();
    let [top, _] = faces(&world);
    let sided = with_loops(&world, AdaptiveLoops { sides: outside(&top), stock_contour: Vec::new() });
    let there = operation::retype_params(&sided, OpType::Offset2D.ordinal());
    let back = operation::retype_params(&there, OpType::Adaptive2D.ordinal());
    assert!(matches!(back, OpParams::Adaptive2D { loops, .. } if loops == AdaptiveLoops::default()));
}

fn picked(picks: Vec<GeoSel>, side: StockSide) -> StockContour {
    StockContour::Picked { picks, side }
}

#[test]
fn picked_stock_contours_round_trip_undo_and_step_the_version() {
    let (world, mut h) = world();
    let [top, bottom] = faces(&world);
    let want = AdaptiveLoops {
        sides: outside(&top),
        stock_contour: vec![picked(vec![top.clone(), bottom.clone()], StockSide::Right), picked(vec![bottom], StockSide::Left)],
    };
    assert!(with_loops(&world, want.clone()).is_sane());
    h.execute(&world, EditOperationParams::new(&world, "A1", with_loops(&world, want.clone())).expect("edit"));
    let text = project::save_text(&world).expect("save");
    assert_eq!(version(&text), u64::from(LOOP_SIDE_PROJECT_VERSION), "a picked contour steps the file");
    let back = new_world();
    project::open(&back, &text).expect("open");
    assert_eq!(loops_of(&back), want, "picks and sides come back whole");
    assert_eq!(project::save_text(&back).expect("save again"), text, "byte-identical round trip");
    // One edit, one undo step.
    h.undo(&world);
    assert_eq!(loops_of(&world), AdaptiveLoops::default());
    assert_eq!(version(&project::save_text(&world).expect("save")), u64::from(PROJECT_VERSION), "undone, the file is as it was");
}

#[test]
fn a_picked_contour_alone_with_every_loop_inside_is_kept_and_stamped() {
    let (world, _) = world();
    let [top, bottom] = faces(&world);
    let digest = |stock_contour: Vec<StockContour>| {
        let entity = model::find_by_name(&world, "A1").expect("op");
        let mut op = model::operation_of(&world, &entity).expect("operation");
        op.params = with_loops(&world, AdaptiveLoops { sides: Vec::new(), stock_contour });
        camcraft_app::operation::op_stamp(&world, &op, "A1").expect("a stamp")
    };
    let plain = digest(Vec::new());
    let one = digest(vec![picked(vec![top.clone()], StockSide::Left)]);
    assert_ne!(plain, one, "a picked contour is read by the plan, so it moves the stamp with no Outside loop");
    assert_ne!(one, digest(vec![picked(vec![top.clone()], StockSide::Right)]), "the stock side moves it");
    assert_ne!(one, digest(vec![picked(vec![bottom], StockSide::Left)]), "so does the pick");
    assert_eq!(plain, digest(vec![StockContour::StockOutline]), "the setup stock outline alone reads nothing new");
}

#[test]
fn an_empty_vertex_or_repeated_contour_is_refused() {
    let (world, _) = world();
    let [top, _] = faces(&world);
    let point = GeoSel { feature: FeatureSel::Vertex(7), ..top.clone() };
    for bad in [
        vec![picked(Vec::new(), StockSide::Left)],
        vec![picked(vec![point], StockSide::Left)],
        vec![picked(vec![top.clone()], StockSide::Left), picked(vec![top.clone()], StockSide::Right)],
    ] {
        assert!(!with_loops(&world, AdaptiveLoops { sides: Vec::new(), stock_contour: bad.clone() }).is_sane(), "{bad:?}");
    }
}
