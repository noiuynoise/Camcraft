//! A 2D Adaptive whose picked loops have a side: an Outside loop is cleared
//! out to the stock contour, planned from the air, with nothing else set
//! (plan A1 - A3 and DC). Every answer is read off the path: the stock grid
//! it cuts, the warnings it raises and the notes it says.
//! Provenance: our own fixtures; no vendor material consulted.
//!
//! Gate map: covers app::operation (loop_region, loop_paint, loop_picks,
//! stock_contour, generate, area_sketch), sim::verify (SetupStockAssumed).

use crate::common::solid_part::{P2, circle, plate, rect};

use camcraft_app::cl::Toolpath;
use camcraft_app::commands::{AddTool, CreateOperation, EditOperationParams, GenerateOperation, History, ImportModel, SetOperationGeometry, SetStock};
use camcraft_app::geometry::{Mesh, feature};
use camcraft_app::machining2d;
use camcraft_app::model;
use camcraft_app::operation::{
    self, AreaControls, Containment, FeatureSel, GeoSel, LoopSide, LoopSideRow, OpParams, OpType, SrcRef, StockContour,
};
use camcraft_app::schema::{Location, Operation};
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;
use camcraft_app::verify::Warning;
use camcraft_app::world::new_world;
use flecs_ecs::prelude::World;

const TOOL: &str = "EM-0600-4FL";
const R: f64 = 3.0;
/// One level of the seeded stepdown.
const H: f64 = 5.0;
/// The stock is this half wide: 80 x 80 x 5.
const S: f64 = 40.0;
/// Columns this near a wall are not judged.
const GRID: f64 = 1.0;

fn hexagon() -> Vec<P2> {
    circle((0.0, 0.0), 22.0, 6)
}

struct Job {
    world: World,
    h: History,
}

/// A plate `outline` with a through hole `bore` in an 80 x 80 stock, and a
/// 2D Adaptive at its seeded parameters that picks nothing yet.
fn job(outline: &[P2], bore: Option<&[P2]>) -> Job {
    let mut tris = Vec::new();
    plate(outline, bore.map(|b| (b, 0.0)), 0.0, H, &mut tris);
    let (world, mut h) = (new_world(), History::default());
    h.execute(&world, ImportModel::from_mesh("part", Mesh::from_facets(tris)));
    let stock = StockShape::Box { dx: 2.0 * S, dy: 2.0 * S, dz: H };
    h.execute(&world, SetStock::new(&world, stock, Location::default()).expect("stock"));
    let tool = catalog().into_iter().find(|(n, _)| *n == TOOL).map(|(_, t)| t).expect("catalog");
    h.execute(&world, AddTool::new(&world, TOOL, tool).expect("tool"));
    let params = operation::seed_params(OpType::Adaptive2D.ordinal());
    h.execute(&world, CreateOperation::new(&world, "A1", TOOL, SrcRef::Stock, params).expect("create"));
    Job { world, h }
}

/// The edge chains of the top rim that lies on `on`, as a click on the
/// whole loop picks them: one closed chain, or the runs between its corners.
fn rim(world: &World, on: impl Fn(f64, f64) -> bool) -> Vec<GeoSel> {
    rim_at(world, H, on)
}

/// The edge chains of the rim at height `z` that lies on `on`.
fn rim_at(world: &World, z: f64, on: impl Fn(f64, f64) -> bool) -> Vec<GeoSel> {
    let e = model::find_by_name(world, "part").expect("model");
    let f = model::features_of(world, &e).expect("features");
    // The cap of a plate with a bore and its wall do not share their edge
    // vertices, so the mesh has each rim edge two times under one id.
    let mut picks: Vec<GeoSel> = Vec::new();
    for pick in feature::chains(&f)
        .into_iter()
        .filter(|c| feature::chain_points(&f, c).iter().all(|p| (p[2] - z).abs() < 1e-9 && on(p[0], p[1])))
        .map(|c| GeoSel { entity: "part".into(), feature: FeatureSel::Chain(c.id) })
    {
        if !picks.contains(&pick) {
            picks.push(pick);
        }
    }
    assert!(!picks.is_empty(), "a rim");
    picks
}

/// The rim of the convex loop `l`.
fn rim_of(world: &World, l: &[P2]) -> Vec<GeoSel> {
    rim(world, |x, y| beyond(l, x, y).abs() < 1e-6)
}

fn rows(picks: &[GeoSel], side: LoopSide) -> Vec<LoopSideRow> {
    picks.iter().map(|pick| LoopSideRow { pick: pick.clone(), side }).collect()
}

fn op_of(world: &World) -> Operation {
    model::operation_of(world, &model::find_by_name(world, "A1").expect("op")).expect("operation")
}

impl Job {
    fn pick(&mut self, rows: &[LoopSideRow]) {
        let picks = rows.iter().map(|r| r.pick.clone()).collect();
        let cmd = SetOperationGeometry::with_loop_sides(&self.world, "A1", picks, rows.to_vec()).expect("pick");
        self.h.execute(&self.world, cmd);
    }

    fn choose(&mut self, contour: Vec<StockContour>) {
        let mut params = op_of(&self.world).params;
        if let OpParams::Adaptive2D { loops, .. } = &mut params {
            loops.stock_contour = contour;
        }
        self.h.execute(&self.world, EditOperationParams::new(&self.world, "A1", params).expect("edit"));
    }

    fn generate(&self) -> Result<(Toolpath, Vec<Warning>), String> {
        operation::generate(&self.world, &op_of(&self.world), "A1").map_err(|e| e.to_string())
    }
}

/// Stock columns that the path left above the floor where `want` says that
/// the tool can clear, and columns it cut where `kept` says part.
fn misfits(world: &World, path: &Toolpath, want: impl Fn(f64, f64) -> bool, kept: impl Fn(f64, f64) -> bool) -> (usize, usize) {
    let mut grid = camcraft_app::stock_sim::stock_grid(world, None, 1.0).expect("the stock grid");
    for m in &path.moves {
        grid.subtract(m, R, 0.0);
    }
    let cols = camcraft_app::stock_sim::Columns::of_grid(&grid);
    let (mut left, mut cut) = (0, 0);
    for iy in 0..cols.ny() {
        for ix in 0..cols.nx() {
            let (c, top) = (cols.center(ix, iy), cols.top_at(ix, iy));
            left += usize::from(want(c.x, c.y) && top > 0.01);
            cut += usize::from(kept(c.x, c.y) && top < H - 0.01);
        }
    }
    (left, cut)
}

/// The distance outside the convex ccw loop `l` (under 0 inside).
fn beyond(l: &[P2], x: f64, y: f64) -> f64 {
    (0..l.len())
        .map(|k| {
            let (a, b) = (l[k], l[(k + 1) % l.len()]);
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            ((x - a.0) * dy - (y - a.1) * dx) / dx.hypot(dy)
        })
        .fold(f64::NEG_INFINITY, f64::max)
}

fn assumed(w: &[Warning]) -> usize {
    w.iter().filter(|w| matches!(w, Warning::SetupStockAssumed { .. })).count()
}

/// One loop set to Outside round a solid `part`, nothing else set.
fn round(part: &[P2]) -> Job {
    let mut j = job(part, None);
    let picks = rim_of(&j.world, part);
    j.pick(&rows(&picks, LoopSide::Outside));
    j
}

#[test]
fn one_outside_loop_clears_the_stock_round_a_solid_part_from_the_air() {
    let part = rect(-22.0, -22.0, 22.0, 22.0);
    let mut j = round(&part);
    let (path, warnings) = j.generate().expect("generates");
    assert!(path.notes.iter().any(|n| n.contains(machining2d::AUTO_FROM_AIR)), "planned from the air: {:?}", path.notes);
    assert!(!warnings.iter().any(|w| matches!(w, Warning::StrategyFallback { .. })), "no Offset rings: {warnings:?}");
    let (left, cut) = misfits(&j.world, &path, |x, y| beyond(&part, x, y) > GRID, |x, y| beyond(&part, x, y) < -GRID);
    assert_eq!((left, cut), (0, 0), "stock columns left round the part, part columns cut");
    assert_eq!(assumed(&warnings), 1, "the assumed stock is said: {warnings:?}");
    assert!(warnings.iter().filter(|w| matches!(w, Warning::SetupStockAssumed { .. })).all(|w| !w.blocks_post()));

    // The explicit choice silences the warning and cuts the same path.
    j.choose(vec![StockContour::StockOutline]);
    let (same, warnings) = j.generate().expect("generates");
    assert_eq!(assumed(&warnings), 0, "{warnings:?}");
    assert_eq!(same.moves, path.moves);
}

/// The real Generate command and the real post.
fn posts(part: &[P2]) {
    let mut j = round(part);
    j.h.execute(&j.world, GenerateOperation::new(&j.world, "A1").expect("generates"));
    if let Err(why) = camcraft_app::posting::post_setup_unwritten(&j.world) {
        let (path, warnings) = j.generate().expect("generates");
        let held: Vec<_> = warnings.iter().filter(|w| w.blocks_post()).collect();
        panic!("{} of {} findings hold the post: {held:?}\n{why}\n{:?}", held.len(), warnings.len(), path.notes);
    }
}

#[test]
#[ignore = "held by V1: 'the feed link at move 15752 runs through standing stock (5.000 mm deep)' - P3, the V1 film; not the loop side"]
fn a_square_cut_round_from_the_air_posts() {
    posts(&rect(-22.0, -22.0, 22.0, 22.0));
}

#[test]
#[ignore = "held by 4 Crossing and 30 FeedLinkInStock findings - the crossings fix and P3 (the V1 film); the whole part as source has the same kinds"]
fn a_hexagon_cut_round_from_the_air_posts() {
    posts(&hexagon());
}

/// A plate with a bore: the bore is cleared inside, the rim outside.
fn ring() -> (Job, Vec<P2>) {
    let (outer, bore) = (rect(-22.0, -22.0, 22.0, 22.0), circle((0.0, 0.0), 12.0, 48));
    let mut j = job(&outer, Some(&bore));
    let (o, i) = (rim_of(&j.world, &outer), rim_of(&j.world, &bore));
    j.pick(&[rows(&i, LoopSide::Inside), rows(&o, LoopSide::Outside)].concat());
    (j, outer)
}

/// The stock the ring's path left to cut that `named` does not excuse, and
/// the part columns it cut.
fn ring_misfits(j: &Job, outer: &[P2], path: &Toolpath, named: impl Fn(f64, f64) -> bool) -> (usize, usize) {
    let d = |x: f64, y: f64| x.hypot(y);
    misfits(
        &j.world,
        path,
        |x, y| (d(x, y) < 12.0 - GRID || beyond(outer, x, y) > GRID) && !named(x, y),
        |x, y| d(x, y) > 12.0 + GRID && beyond(outer, x, y) < -GRID,
    )
}

#[test]
fn a_ring_takes_its_bore_inside_and_its_rim_outside_in_one_operation() {
    let (j, outer) = ring();
    let region = operation::region_of(&j.world, &op_of(&j.world)).expect("the preview draws it");
    let hole: f64 = 0.5 * 48.0 * 144.0 * (std::f64::consts::TAU / 48.0).sin();
    assert!((region.area() - (4.0 * S * S - 44.0 * 44.0 + hole)).abs() < 1e-2, "{}", region.area());
    let (path, warnings) = j.generate().expect("generates");
    assert!(warnings.iter().all(|w| !w.blocks_post()), "{warnings:?}");
    // Until P4b the plan from the air does not reach the enclosed bore, so
    // rings cut both areas. They leave the corners of the stock, by name.
    let corner = |x: f64, y: f64| x.abs() > S - R && y.abs() > S - R;
    assert_eq!(ring_misfits(&j, &outer, &path, corner), (0, 0), "notes {:?}", path.notes);
    let said = path.notes.iter().any(|n| n.contains("uncut corner material"));
    assert!(said || ring_misfits(&j, &outer, &path, |_, _| false).0 == 0, "stock left in silence: {:?}", path.notes);
}

#[test]
#[ignore = "P4b: 'no plan from the air: the plan left 9.2% of the reachable stock' (the bore), then 'a trochoid needs one connected area (2 pieces) - Offset rings cut this pocket instead'"]
fn a_ring_in_one_operation_is_planned_and_not_cut_in_rings() {
    let (j, outer) = ring();
    let (path, warnings) = j.generate().expect("generates");
    assert!(!warnings.iter().any(|w| matches!(w, Warning::StrategyFallback { .. })), "{:?}", path.notes);
    assert_eq!(ring_misfits(&j, &outer, &path, |_, _| false), (0, 0), "notes {:?}", path.notes);
}

#[test]
fn contradictions_are_refused_by_name() {
    let (outer, bore) = (rect(-22.0, -22.0, 22.0, 22.0), circle((0.0, 0.0), 12.0, 48));
    let mut j = job(&outer, Some(&bore));
    let (o, i) = (rim_of(&j.world, &outer), rim_of(&j.world, &bore));
    j.pick(&[rows(&i, LoopSide::Outside), rows(&o, LoopSide::Outside)].concat());
    let why = j.generate().expect_err("nothing is left for the inner loop");
    assert!(why.contains("contradict") && why.contains("lies inside"), "{why}");
    assert!(operation::region_of(&j.world, &op_of(&j.world)).is_none(), "no preview of a refused area");

    // The Boundary containment answers the same question as the side.
    j.pick(&rows(&o, LoopSide::Outside));
    let mut op = op_of(&j.world);
    op.area = AreaControls { containment: Some(Containment::Outside), ..Default::default() };
    let why = operation::generate(&j.world, &op, "A1").expect_err("two answers").to_string();
    assert!(why.contains("Containment Outside"), "{why}");

    // Only a closed loop has sides: one edge of the rim, and a rim whose
    // edges disagree.
    j.pick(&rows(&o[..1], LoopSide::Outside));
    let why = j.generate().expect_err("an open run").to_string();
    assert!(why.contains("only a closed loop has sides"), "{why}");
    j.pick(&[rows(&o[..1], LoopSide::Inside), rows(&o[1..], LoopSide::Outside)].concat());
    let why = j.generate().expect_err("two sides on one loop").to_string();
    assert!(why.contains("give them all one side"), "{why}");

    // One pick with both sides is refused at the command: no last word.
    let both = [rows(&o, LoopSide::Inside), rows(&o[..1], LoopSide::Outside)].concat();
    let why = SetOperationGeometry::with_loop_sides(&j.world, "A1", o.clone(), both).err().expect("both sides").to_string();
    assert!(why.contains("both inside and outside"), "{why}");

    // A row that names no pick (a file edited by hand).
    let mut op = op_of(&j.world);
    op.src = SrcRef::Selection(i);
    let why = operation::generate(&j.world, &op, "A1").expect_err("a stray row").to_string();
    assert!(why.contains("not a pick of this operation"), "{why}");
}

#[test]
fn an_inside_row_cuts_the_path_of_no_row() {
    let bore = circle((0.0, 0.0), 12.0, 48);
    let mut j = job(&rect(-22.0, -22.0, 22.0, 22.0), Some(&bore));
    let i = rim_of(&j.world, &bore);
    j.pick(&rows(&i, LoopSide::Inside));
    let (plain, warnings) = j.generate().expect("generates");
    assert_eq!(assumed(&warnings), 0);
    let mut op = op_of(&j.world);
    if let OpParams::Adaptive2D { loops, .. } = &mut op.params {
        loops.sides = rows(&i, LoopSide::Inside);
        loops.stock_contour = vec![StockContour::StockOutline];
    }
    let (sided, _) = operation::generate(&j.world, &op, "A1").expect("generates");
    assert_eq!(plain.moves, sided.moves);
    assert_eq!(plain.notes, sided.notes);
}

/// A neighbour part in the stock is kept, though only one loop is picked.
#[test]
fn the_other_parts_of_the_setup_stay() {
    let part = rect(-30.0, -10.0, -10.0, 10.0);
    let mut j = job(&part, None);
    let mut tris = Vec::new();
    let other = rect(8.0, -10.0, 28.0, 10.0);
    plate(&other, None, 0.0, H, &mut tris);
    j.h.execute(&j.world, ImportModel::from_mesh("other", Mesh::from_facets(tris)));
    let o = rim_of(&j.world, &part);
    j.pick(&rows(&o, LoopSide::Outside));
    let region = operation::region_of(&j.world, &op_of(&j.world)).expect("region");
    assert!((region.area() - (4.0 * S * S - 800.0)).abs() < 1e-2, "{}", region.area());
    let (path, warnings) = j.generate().expect("generates");
    assert!(warnings.iter().all(|w| !w.blocks_post()), "{warnings:?}");
    let (_, cut) = misfits(&j.world, &path, |_, _| false, |x, y| beyond(&part, x, y) < -1.0 || beyond(&other, x, y) < -1.0);
    assert_eq!(cut, 0, "part columns cut");
}

/// The page's and the viewport's account of the sides says what the region
/// does: each arrow points at a side that is cleared, off one that is not.
#[test]
fn the_side_arrows_point_into_the_cleared_side() {
    let (outer, bore) = (rect(-22.0, -22.0, 22.0, 22.0), circle((0.0, 0.0), 12.0, 48));
    let mut j = job(&outer, Some(&bore));
    let (o, i) = (rim_of(&j.world, &outer), rim_of(&j.world, &bore));
    assert_eq!(operation::loop_mates(&j.world, None, &o, &o[0]), o, "the runs of one rim flip together");
    j.pick(&[rows(&i, LoopSide::Inside), rows(&o, LoopSide::Outside)].concat());
    let op = op_of(&j.world);
    let region = operation::region_of(&j.world, &op).expect("region");
    let arrows = operation::loop_side_arrows(&j.world, None, &op.src, &op.params);
    assert_eq!(arrows.len(), 16, "eight on each loop");
    for a in &arrows {
        assert!(a.z.is_some_and(|z| (z - H).abs() < 1e-9), "each arrow stands on its picked rim: {a:?}");
        let off = |d: f64| point(a.at.x + a.into.x * d, a.at.y + a.into.y * d);
        assert!(region.contains(off(0.5)) && !region.contains(off(-0.5)), "{a:?}");
    }

    // Sides that contradict have no arrow, and the page says why.
    j.pick(&[rows(&i, LoopSide::Outside), rows(&o, LoopSide::Outside)].concat());
    let op = op_of(&j.world);
    assert!(operation::loop_side_arrows(&j.world, None, &op.src, &op.params).is_empty());
    let SrcRef::Selection(items) = &op.src else { panic!("picks") };
    let (_, why) = operation::selection_account(&j.world, None, &items[..], &op.params);
    assert!(why.as_deref().is_some_and(|w| w.contains("contradict")), "{why:?}");
}

fn point(x: f64, y: f64) -> camcraft_app::geo2d::Point2 {
    camcraft_app::geo2d::Point2::new(x, y)
}

/// The path runs round every part, so a part that appears makes it stale;
/// an operation with no Outside loop keeps its stamp.
#[test]
fn a_new_part_makes_an_outside_operation_stale() {
    let part = rect(-30.0, -10.0, -10.0, 10.0);
    for (side, moves) in [(LoopSide::Outside, true), (LoopSide::Inside, false)] {
        let mut j = job(&part, None);
        let o = rim_of(&j.world, &part);
        j.pick(&rows(&o, side));
        let before = operation::op_stamp(&j.world, &op_of(&j.world), "A1");
        let mut tris = Vec::new();
        plate(&rect(8.0, -10.0, 28.0, 10.0), None, 0.0, H, &mut tris);
        j.h.execute(&j.world, ImportModel::from_mesh("other", Mesh::from_facets(tris)));
        let after = operation::op_stamp(&j.world, &op_of(&j.world), "A1");
        assert!(before.is_some());
        assert_eq!(before != after, moves, "{side:?}");
    }
}

/// A loop picked low on the part marks its side at its own height, not on
/// the top of the part: the arrows stand where the picked edges are.
#[test]
fn the_side_arrows_stand_at_the_height_of_their_loop() {
    let outer = rect(-22.0, -22.0, 22.0, 22.0);
    let mut j = job(&outer, None);
    let low = rim_at(&j.world, 0.0, |x, y| beyond(&outer, x, y).abs() < 1e-6);
    j.pick(&rows(&low, LoopSide::Outside));
    let op = op_of(&j.world);
    let arrows = operation::loop_side_arrows(&j.world, None, &op.src, &op.params);
    assert!(!arrows.is_empty(), "the low loop has arrows");
    for a in &arrows {
        assert!(a.z.is_some_and(|z| z.abs() < 1e-9), "at the picked rim's Z, not the part's top: {a:?}");
    }
}
