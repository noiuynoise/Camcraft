//! A 2D Adaptive whose stock is a picked contour (plan DA): a part roughed to
//! 2 mm oversize, the roughing's outline picked, a 10 mm tool - the plan
//! enters through the air outside the contour and cuts only the band. A wrong
//! contour is the user's responsibility; the part still gates the path.
//! Every refusal is by name, and a lost pick never becomes the setup stock.
//! Provenance: our own fixtures; no vendor material consulted.
//!
//! Gate map: covers app::operation (stock_contour, stock_contour_pick,
//! stock_contour_close, stock_contour_prism, job, loop_region), app::commands
//! (stock_contour_gate), sim::verify (StockDeclared).

use crate::common::solid_part::{P2, plate, rect};

use camcraft_app::cl::{MoveKind, Toolpath};
use camcraft_app::commands::{AddTool, CreateOperation, DxfOptions, EditOperationParams, History, ImportDxf, ImportModel, SetOperationGeometry, SetStock};
use camcraft_app::geometry::{Mesh, feature};
use camcraft_app::machining2d;
use camcraft_app::model;
use camcraft_app::operation::{self, FeatureSel, GeoSel, LoopSide, LoopSideRow, OpParams, OpType, SrcRef, StockContour, StockSide};
use camcraft_app::schema::{Location, Operation};
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;
use camcraft_app::verify::Warning;
use camcraft_app::world::new_world;
use flecs_ecs::prelude::World;

const TOOL: &str = "EM-1000-4FL";
const R: f64 = 5.0;
const H: f64 = 5.0;
/// The stock is this half wide: 80 x 80 x 5.
const S: f64 = 40.0;
/// The part is this half wide: 40 x 40.
const PART: f64 = 20.0;
/// The picked contour stands this far outside the part.
const BAND: f64 = 2.0;
const GRID: f64 = 1.0;

struct Job {
    world: World,
    h: History,
}

fn dxf(layers: &[(&str, bool, &[P2])]) -> String {
    let mut s = String::from("0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n");
    for (layer, closed, pts) in layers {
        s.push_str(&format!("0\nLWPOLYLINE\n8\n{layer}\n90\n{}\n70\n{}\n", pts.len(), u8::from(*closed)));
        for (x, y) in *pts {
            s.push_str(&format!("10\n{x}\n20\n{y}\n"));
        }
    }
    s.push_str("0\nENDSEC\n0\nEOF\n");
    s
}

/// A 40 x 40 plate in an 80 x 80 stock, the 10 mm tool, a 2D Adaptive with
/// the part's rim Outside, and a drawing "lines" holding `layers`.
fn job(layers: &[(&str, bool, &[P2])]) -> Job {
    let mut tris = Vec::new();
    plate(&rect(-PART, -PART, PART, PART), None, 0.0, H, &mut tris);
    let (world, mut h) = (new_world(), History::default());
    h.execute(&world, ImportModel::from_mesh("part", Mesh::from_facets(tris)));
    let stock = StockShape::Box { dx: 2.0 * S, dy: 2.0 * S, dz: H };
    h.execute(&world, SetStock::new(&world, stock, Location::default()).expect("stock"));
    let tool = catalog().into_iter().find(|(n, _)| *n == TOOL).map(|(_, t)| t).expect("catalog");
    h.execute(&world, AddTool::new(&world, TOOL, tool).expect("tool"));
    let text = dxf(layers);
    h.execute(&world, ImportDxf::from_bytes(&world, None, "lines.dxf", text.as_bytes(), &DxfOptions::default()).expect("drawing"));
    let rim = rim(&world);
    let params = operation::seed_params(OpType::Adaptive2D.ordinal());
    h.execute(&world, CreateOperation::new(&world, "A1", TOOL, SrcRef::Selection(rim.clone()), params).expect("create"));
    let rows = rim.iter().map(|pick| LoopSideRow { pick: pick.clone(), side: LoopSide::Outside }).collect();
    h.execute(&world, SetOperationGeometry::with_loop_sides(&world, "A1", rim, rows).expect("sides"));
    Job { world, h }
}

/// The edge chains of the part's top rim.
fn rim(world: &World) -> Vec<GeoSel> {
    let f = model::features_of(world, &model::find_by_name(world, "part").expect("model")).expect("features");
    let mut picks: Vec<GeoSel> = Vec::new();
    for c in feature::chains(&f).into_iter().filter(|c| feature::chain_points(&f, c).iter().all(|p| (p[2] - H).abs() < 1e-9)) {
        let g = GeoSel { entity: "part".into(), feature: FeatureSel::Chain(c.id) };
        if !picks.contains(&g) {
            picks.push(g);
        }
    }
    assert!(!picks.is_empty(), "a rim");
    picks
}

/// The pick of the drawing's one chain on `layer`.
fn chain(world: &World, layer: &str) -> GeoSel {
    let (_, sk) = camcraft_app::sketch::find(world, "lines").expect("the drawing");
    let chains = sk.data.chains().by_layer(layer);
    assert_eq!(chains.len(), 1, "one chain on {layer}");
    GeoSel { entity: "lines".into(), feature: FeatureSel::SketchChain(chains[0].id()) }
}

fn op_of(world: &World) -> Operation {
    model::operation_of(world, &model::find_by_name(world, "A1").expect("op")).expect("operation")
}

impl Job {
    /// The command that sets the contour, or its refusal.
    fn declare(&mut self, contour: Vec<StockContour>) -> Result<(), String> {
        let mut params = op_of(&self.world).params;
        if let OpParams::Adaptive2D { loops, .. } = &mut params {
            loops.stock_contour = contour;
        }
        let cmd = EditOperationParams::new(&self.world, "A1", params).map_err(|e| e.to_string())?;
        self.h.execute(&self.world, cmd);
        Ok(())
    }

    fn pick(&mut self, layer: &str, side: StockSide) -> Result<(), String> {
        let g = chain(&self.world, layer);
        self.declare(vec![StockContour::Picked { picks: vec![g], side }])
    }

    fn generate(&self) -> Result<(Toolpath, Vec<Warning>), String> {
        operation::generate(&self.world, &op_of(&self.world), "A1").map_err(|e| e.to_string())
    }
}

fn declared(w: &[Warning]) -> usize {
    w.iter().filter(|w| matches!(w, Warning::StockDeclared { .. })).count()
}

/// How far outside the axis-aligned square of half-width `h` the point is
/// (under 0 inside).
fn beyond(h: f64, x: f64, y: f64) -> f64 {
    x.abs().max(y.abs()) - h
}

/// Stock columns of the real 80 x 80 stock that the path left standing where
/// `want` says the tool can clear, and columns it cut where `kept` says part.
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

const CONTOUR: &[P2] = &[(-22.0, -22.0), (22.0, -22.0), (22.0, 22.0), (-22.0, 22.0)];

/// A part roughed to 2 mm oversize, the roughing picked, a 10 mm tool: it
/// enters in the air, cuts only the band, and what is beyond is nothing.
#[test]
fn a_two_mm_band_is_cleared_from_the_air_and_only_the_band() {
    let mut j = job(&[("stock", true, CONTOUR)]);
    j.pick("stock", StockSide::Left).expect("picks");
    let (path, warnings) = j.generate().expect("a band narrower than the tool plans");
    assert!(path.notes.iter().any(|n| n.contains(machining2d::AUTO_FROM_AIR)), "planned from the air (A3): {:?}", path.notes);
    assert!(!warnings.iter().any(|w| matches!(w, Warning::StrategyFallback { .. })), "no Offset rings: {warnings:?}");
    assert_eq!(declared(&warnings), 1, "the declared stock is said once: {warnings:?}");
    assert!(warnings.iter().filter(|w| matches!(w, Warning::StockDeclared { .. })).all(|w| !w.blocks_post()), "and does not hold the post");
    assert!(!warnings.iter().any(|w| matches!(w, Warning::SetupStockAssumed { .. })), "the stock was not assumed: it was declared");

    // The first descent to cut depth stands in the air outside the contour.
    let dive = path.moves.iter().find(|m| m.to.z < H - 0.01).expect("a descent");
    assert!(beyond(PART + BAND, dive.to.x, dive.to.y) > 0.0, "enters through the air: {:?}", dive.to);
    // No cut reaches farther than the band and the tool's own reach.
    let far = path.moves.iter().filter(|m| m.kind != MoveKind::Rapid && m.to.z < H - 0.01).filter(|m| beyond(PART + BAND, m.to.x, m.to.y) > R + 1.0).count();
    assert_eq!(far, 0, "no feed move runs beyond the band");
    let (left, cut) = misfits(
        &j.world,
        &path,
        |x, y| beyond(PART, x, y) > GRID && beyond(PART + BAND, x, y) < -GRID,
        |x, y| beyond(PART, x, y) < -GRID,
    );
    assert_eq!((left, cut), (0, 0), "the band is cleared, the part is not cut");
    let rest = misfits(&j.world, &path, |x, y| beyond(PART + BAND + R + GRID, x, y) > 0.0, |_, _| false).0;
    assert!(rest > 0, "the rest of the real stock stands: the contour declared it away, the plan left it");
    assert_eq!(misfits(&j.world, &path, |x, y| beyond(PART + BAND + R + GRID, x, y) > 0.0 && beyond(S - GRID, x, y) < 0.0, |_, _| false).0, rest, "none of it was cut");
}

/// One edit, one undo step; the default operation is as it was.
#[test]
fn one_edit_is_one_undo_step() {
    let mut j = job(&[("stock", true, CONTOUR)]);
    let before = op_of(&j.world).params;
    j.pick("stock", StockSide::Left).expect("picks");
    assert_ne!(op_of(&j.world).params, before);
    j.h.undo(&j.world);
    assert_eq!(op_of(&j.world).params, before);
}

/// A contour that equals the setup stock outline reads the same as the
/// default, but says that it was declared; the default says nothing new.
#[test]
fn a_contour_equal_to_the_setup_stock_cuts_the_default_path() {
    let stock: &[P2] = &[(-S, -S), (S, -S), (S, S), (-S, S)];
    let mut j = job(&[("stock", true, stock)]);
    j.declare(vec![StockContour::StockOutline]).expect("explicit");
    let (same, plain) = j.generate().expect("generates");
    assert_eq!(declared(&plain), 0, "the default declares nothing: {plain:?}");
    j.pick("stock", StockSide::Left).expect("picks");
    let (path, warnings) = j.generate().expect("generates");
    assert_eq!(declared(&warnings), 1);
    assert_eq!(path.moves, same.moves, "the same stock, the same path");
}

/// An open chain with a stock side is closed along its tangents to the stock
/// outline; the side flips the clearing from one side to the other.
#[test]
fn an_open_chain_takes_the_stock_on_its_side() {
    // A line across the whole stock at y = 24: the stock is the band above the part or below it.
    let cut: &[P2] = &[(-30.0, 24.0), (30.0, 24.0)];
    let mut j = job(&[("cut", false, cut)]);
    j.pick("cut", StockSide::Left).expect("picks");
    let (above, _) = j.generate().expect("generates: the stock above the line is cleared");
    let high = above.moves.iter().filter(|m| m.kind != MoveKind::Rapid && m.to.z < H - 0.01).all(|m| m.to.y > 24.0 - R - 1.0);
    assert!(high, "the left of a +x chain is the +y side: no feed move works below the line");
    j.pick("cut", StockSide::Right).expect("flips");
    let (below, _) = j.generate().expect("generates: the other side holds the whole part");
    assert!(below.moves.iter().any(|m| m.kind != MoveKind::Rapid && m.to.y < 0.0), "the right side reaches round the part");
}

fn refusal(j: &Job) -> String {
    j.generate().err().expect("refused")
}

#[test]
fn every_contour_that_cannot_work_is_refused_by_name() {
    // Never reaches the stock outline: the stock is closed, so the chain must run out of it.
    let far: &[P2] = &[(60.0, 60.0), (70.0, 60.0)];
    let mut j = job(&[("open", false, far)]);
    j.pick("open", StockSide::Left).expect("picks");
    assert!(refusal(&j).contains("never meets the stock outline"), "{}", refusal(&j));

    // A bow tie has no inside.
    let tie: &[P2] = &[(-22.0, -22.0), (22.0, 22.0), (22.0, -22.0), (-22.0, 22.0)];
    let mut j = job(&[("tie", true, tie)]);
    j.pick("tie", StockSide::Left).expect("picks");
    assert!(refusal(&j).contains("crosses itself"), "{}", refusal(&j));

    // Wholly inside the part: nothing of the stock stands outside the loop.
    let inside: &[P2] = &[(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)];
    let mut j = job(&[("in", true, inside)]);
    j.pick("in", StockSide::Left).expect("picks");
    assert!(refusal(&j).contains("nothing of the stock stands outside"), "{}", refusal(&j));

    // No area.
    let flat: &[P2] = &[(-22.0, 0.0), (0.0, 0.0), (22.0, 0.0)];
    let mut j = job(&[("flat", true, flat)]);
    let _ = j.pick("flat", StockSide::Left);
    let why = refusal(&j);
    assert!(why.contains("no area") || why.contains("stock contour") || why.contains("fewer than"), "{why}");
}

/// A pick that the model no longer has is refused where the edit is made,
/// and an old one that is lost is refused by name and never read as the setup stock.
#[test]
fn a_lost_pick_is_refused_and_never_replaced_by_the_setup_stock() {
    let mut j = job(&[("stock", true, CONTOUR)]);
    let lost = GeoSel { entity: "lines".into(), feature: FeatureSel::SketchChain(camcraft_app::geometry::sketch_chains::ChainId(7)) };
    let why = j.declare(vec![StockContour::Picked { picks: vec![lost.clone()], side: StockSide::Left }]).err().expect("the door refuses it");
    assert!(why.contains("stock contour"), "{why}");
    // A document that already holds it (an older file) opens, and the plan refuses it by name.
    let mut params = op_of(&j.world).params;
    if let OpParams::Adaptive2D { loops, .. } = &mut params {
        loops.stock_contour = vec![StockContour::Picked { picks: vec![lost], side: StockSide::Left }];
    }
    let mut old = op_of(&j.world);
    old.params = params;
    let why = operation::generate(&j.world, &old, "A1").err().expect("refused").to_string();
    assert!(why.contains("stock contour") && why.contains("pick the contour again"), "{why}");
}
