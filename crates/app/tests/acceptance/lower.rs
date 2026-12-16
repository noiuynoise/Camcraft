//! A fixture as a real operation: the world (part, tool, setup, stock) and
//! the one function [`lower`] that maps the fixture's picks and asks to the
//! product's own fields. What the product cannot say yet is an `Err` that
//! names it; nothing is emulated here. Today's ways round a missing feature
//! are in `probes`, apart from the pins.
//! Provenance: our own test support; no vendor material consulted.

use super::fixture::{AdaptiveMethod, Fixture, Loop, MachiningSide};
use super::geom::{P2, edges, pt_seg};
use camcraft_app::commands::{AddTool, CreateSetup, DxfOptions, History, ImportDxf, ImportModel, SetStock, SetStockSourceOnly};
use camcraft_app::geometry::{Point3, feature::{LoopKind, chain_points, chains}};
use camcraft_app::machining3d::Entry3D;
use camcraft_app::model;
use camcraft_app::operation::{AreaControls, FeatureSel, GeoSel, Height, LoopSide, OpParams, SrcRef, StockContour, StockSide};
use camcraft_app::schema::Location;
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;
use camcraft_app::world::new_world;
use flecs_ecs::prelude::World;

pub const PART: &str = "part";
pub const OP: &str = "ACC";
const ROUGH: &str = "rough";
/// The drawing that holds the selected stock contour, and its layer.
const CONTOUR: &str = "stockline";
const CONTOUR_LAYER: &str = "stock";

/// A DXF drawing of one closed polyline on [`CONTOUR_LAYER`], in mm.
fn contour_dxf(poly: &[P2]) -> String {
    let mut s = String::from("0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n");
    s.push_str(&format!("0\nLWPOLYLINE\n8\n{CONTOUR_LAYER}\n90\n{}\n70\n1\n", poly.len()));
    for (x, y) in poly {
        s.push_str(&format!("10\n{x}\n20\n{y}\n"));
    }
    s.push_str("0\nENDSEC\n0\nEOF\n");
    s
}

/// The pick of the drawing's one closed chain.
fn contour_pick(world: &World) -> GeoSel {
    let (_, sk) = camcraft_app::sketch::find(world, CONTOUR).expect("the contour drawing");
    let chains = sk.data.chains().by_layer(CONTOUR_LAYER);
    assert_eq!(chains.len(), 1, "one chain on the contour layer");
    GeoSel { entity: CONTOUR.into(), feature: FeatureSel::SketchChain(chains[0].id()) }
}

/// Why a fixture cannot be an operation yet. Each one is a feature of the
/// plan that a later phase builds; `lower` then maps it.
pub const NO_LEAD_OUT: &str = "an arc lead-out is not supported yet (P2, A7)";
pub const NO_RISE: &str = "a vertical arc before and after a lead is not supported yet (P2, DD6)";

/// The three things that make an operation.
#[derive(Clone, Debug)]
pub struct Lowered {
    pub src: SrcRef,
    pub params: OpParams,
    pub area: AreaControls,
}

/// The world of `f` with no operation in it: the part, its tool, a setup
/// and the stock box.
pub fn world_of(f: &Fixture) -> (World, History) {
    let world = new_world();
    let mut h = History::default();
    h.execute(&world, ImportModel::from_mesh(PART, f.mesh()));
    let tool = catalog().into_iter().find(|(n, _)| *n == tool_name(f)).map(|(_, t)| t).expect("catalog tool");
    h.execute(&world, AddTool::new(&world, tool_name(f), tool).expect("tool"));
    h.execute(&world, CreateSetup::new(&world, None, None).expect("setup"));
    let ((x0, y0), (x1, y1)) = f.stock;
    let z0 = if f.part.base.is_some() { 0.0 } else { f.bottom };
    let shape = StockShape::Box { dx: x1 - x0, dy: y1 - y0, dz: f.top - z0 };
    let mut at = Location { pos: Point3::new(0.5 * (x0 + x1), 0.5 * (y0 + y1), z0), ..Default::default() };
    let mut shape = shape;
    if let Some(rough) = f.rough_mesh() {
        h.execute(&world, ImportModel::from_mesh(ROUGH, rough));
        (shape, at) = (StockShape::FromModel { source: ROUGH.into() }, Location::default());
    }
    h.execute(&world, SetStock::new(&world, shape, at).expect("stock"));
    if let Some(contour) = &f.contour {
        // The selected stock contour is a closed chain of a drawing.
        let dxf = contour_dxf(contour);
        h.execute(&world, ImportDxf::from_bytes(&world, None, &format!("{CONTOUR}.dxf"), dxf.as_bytes(), &DxfOptions::default()).expect("contour drawing"));
    }
    if f.rough.is_some() {
        // The rough body is stock, not a part to keep.
        h.execute(&world, SetStockSourceOnly::new(&world, true).expect("stock only"));
    }
    (world, h)
}

pub fn tool_name(f: &Fixture) -> &'static str {
    assert_eq!(f.tool_d, 10.0, "the suite's one tool");
    "EM-1000-4FL"
}

/// The flat face of the part at `z` (a face's normal has no sense: the
/// suite's parts have one face at each height).
pub fn flat_face(world: &World, z: f64) -> FeatureSel {
    let e = model::find_by_name(world, PART).expect("the part");
    let f = model::features_of(world, &e).expect("features");
    let flat = f.faces.iter().find(|face| {
        face.normal[2].abs() > 1.0 - 1e-6
            && face.loops.iter().filter(|l| l.kind == LoopKind::Outer).flat_map(|l| &l.verts).all(|&v| f.verts.get(v as usize).is_some_and(|p| (p[2] - z).abs() < 1e-6))
    });
    FeatureSel::Face(flat.expect("a flat face at that height").id)
}

pub fn pick(face: FeatureSel) -> Vec<GeoSel> {
    vec![GeoSel { entity: PART.into(), feature: face }]
}

/// Every edge run of the part on the loop `l` at height `z`, as a click on
/// the whole loop picks them: a closed chain, or the runs between corners.
fn rim(world: &World, l: &[P2], z: f64) -> Vec<GeoSel> {
    let e = model::find_by_name(world, PART).expect("the part");
    let f = model::features_of(world, &e).expect("features");
    let on = |p: &[f64; 3]| (p[2] - z).abs() < 1e-6 && edges(l).any(|(a, b)| pt_seg((p[0], p[1]), a, b) < 1e-6);
    let mut out: Vec<GeoSel> = Vec::new();
    for c in chains(&f).iter().filter(|c| chain_points(&f, c).iter().all(on)) {
        let g = GeoSel { entity: PART.into(), feature: FeatureSel::Chain(c.id) };
        if !out.contains(&g) {
            out.push(g);
        }
    }
    assert!(!out.is_empty(), "a rim at Z {z}");
    out
}

/// The operation's numbers: everything but the area, the same for a pin
/// and for a probe.
pub fn params(f: &Fixture) -> OpParams {
    let mut links = camcraft_app::links::Links::PLANAR;
    if let Some(r) = f.asks.lead_in {
        (links.approach.arc_xy, links.approach.arc_radius, links.approach.arc_sweep) = (true, r, 90.0);
    }
    let tune = camcraft_app::links::AdaptiveTune { min_radius: f.asks.min_radius, link_feed: f.asks.link_feed, ..Default::default() };
    let method = match f.method {
        AdaptiveMethod::Spiral => camcraft_app::machining2d::AdaptiveMethod::Spiral,
        AdaptiveMethod::Trochoidal => camcraft_app::machining2d::AdaptiveMethod::Trochoidal,
        AdaptiveMethod::Steered => {
            return OpParams::SteeredAdaptive2D {
                tune,
                stepover: 4.0,
                stock_to_leave: f.leave,
                clearance_z: Height::fixed(f.top + 15.0),
                retract_z: None,
                top_z: Height::fixed(f.op_top()),
                bottom_z: Height::fixed(f.bottom),
                stepdown: f.stepdown,
                feed: f.feed,
                plunge_feed: f.plunge_feed,
                climb: f.climb,
                entry: Entry3D::Helix,
                helix_radius: f.helix_radius,
                optimal_load: f.load,
                tilt: None,
                links,
                pass_start: Default::default(),
                picks: Default::default(),
                loops: Default::default(),
            };
        }
    };
    OpParams::Adaptive2D {
        tune,
        rest: None,
        stepover: 4.0,
        stock_to_leave: f.leave,
        clearance_z: Height::fixed(f.top + 15.0),
        retract_z: None,
        top_z: Height::fixed(f.op_top()),
        bottom_z: Height::fixed(f.bottom),
        stepdown: f.stepdown,
        feed: f.feed,
        plunge_feed: f.plunge_feed,
        climb: f.climb,
        entry: Entry3D::Helix,
        helix_radius: f.helix_radius,
        optimal_load: f.load,
        method,
        troch: Default::default(),
        tilt: None,
        blend_turns: false,
        blend_radius: None,
        links,
        corner_relief: Default::default(),
        pass_start: Default::default(),
        picks: Default::default(),
        loops: Default::default(),
    }
}

/// `f` as an operation of `world` ([`world_of`]), or the feature it needs
/// that the product does not have.
pub fn lower(world: &World, f: &Fixture) -> Result<Lowered, &'static str> {
    if f.asks.lead_out.is_some() {
        return Err(NO_LEAD_OUT);
    }
    if f.asks.rise_in.or(f.asks.rise_out).is_some() {
        return Err(NO_RISE);
    }
    let (mut items, mut params) = (Vec::new(), params(f));
    let (OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. }) = &mut params else { unreachable!("a 2D Adaptive") };
    for k in &f.picks {
        // The shelf is its floor face; an outline is its edges on the top.
        let picked = match k.at {
            Loop::Shelf => pick(flat_face(world, f.bottom)),
            Loop::Outline => rim(world, &f.part.wall, f.top),
            Loop::Hole => rim(world, f.part.hole.as_deref().expect("a hole"), f.top),
        };
        let side = match k.side {
            MachiningSide::Inside => LoopSide::Inside,
            MachiningSide::Outside => LoopSide::Outside,
        };
        for p in picked {
            loops.set_side(&p, side);
            items.push(p);
        }
    }
    if f.contour.is_some() {
        loops.stock_contour = vec![StockContour::Picked { picks: vec![contour_pick(world)], side: StockSide::Left }];
    }
    Ok(Lowered { src: SrcRef::Selection(items), params, area: AreaControls::default() })
}
