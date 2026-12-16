//! A fixture made a real 3D Adaptive operation: import the part, set the
//! stock box, add the 6 mm flat mill, create the operation, run the real
//! Generate command and the post. What comes back is only what a user sees:
//! the cached path, its warnings and the post's answer.
//! Provenance: our own test support over CamCraft's public commands.

use camcraft_app::cl::Toolpath;
use camcraft_app::commands::{AddTool, CreateOperation, GenerateOperation, History, ImportModel, SetStock};
use camcraft_app::links::Links;
use camcraft_app::machining3d::Entry3D;
use camcraft_app::model;
use camcraft_app::operation::{Height, OpParams, SrcRef};
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;
use camcraft_app::world::new_world;

use super::fixture::Fixture;

pub const TOOL: &str = "EM-0600-4FL";
pub const R: f64 = 3.0;
pub const CLEARANCE: f64 = 40.0;
/// The helix radius: 2 mm on the 3 mm cutter. The 1 mm default leaves the
/// first lap of the closed cavity (3D-4) no room to turn out under the load
/// cap, and the steered planner refuses the coarse level.
pub const HELIX_R: f64 = 2.0;

/// What the user gets back.
pub struct Outcome {
    pub path: Toolpath,
    /// Each warning, with whether it blocks the post.
    pub warnings: Vec<(bool, String)>,
    /// The post's refusal, if it refused.
    pub post: Result<(), String>,
    pub seconds: f64,
}

pub fn params(f: &Fixture) -> OpParams {
    OpParams::Adaptive3D {
        tune: Default::default(),
        links: Links::PLANAR,
        stepover: 1.0,
        stock_to_leave: f.radial,
        axial_stock_to_leave: f.axial,
        clearance_z: Height::fixed(CLEARANCE),
        retract_z: Some(Height::fixed(f.top + 5.0)),
        top_z: Height::fixed(f.top),
        bottom_z: Height::fixed(f.bottom),
        stepdown: f.coarse,
        fine_stepdown: f.fine,
        feed: 1000.0,
        plunge_feed: 300.0,
        climb: true,
        entry: Entry3D::Helix,
        helix_radius: HELIX_R,
        optimal_load: camcraft_app::load::DEFAULT_OPTIMAL_LOAD,
        pass_start: Default::default(),
        loops: Default::default(),
    }
}

/// Generate and post `f`; `Err` is the product's refusal to generate.
pub fn run(f: &Fixture) -> Result<Outcome, String> {
    let world = new_world();
    let mut h = History::default();
    h.execute(&world, ImportModel::from_mesh("part", f.part.clone()));
    let (dx, dy, dz) = f.stock;
    h.execute(&world, SetStock::new(&world, StockShape::Box { dx, dy, dz }, Default::default()).map_err(|e| e.to_string())?);
    let t = catalog().into_iter().find(|(n, _)| *n == TOOL).map(|(_, t)| t).ok_or("the 6 mm tool is not in the catalog")?;
    h.execute(&world, AddTool::new(&world, TOOL, t).map_err(|e| e.to_string())?);
    h.execute(&world, CreateOperation::new(&world, "A3", TOOL, SrcRef::Entity("part".into()), params(f)).map_err(|e| e.to_string())?);
    let started = std::time::Instant::now();
    let c = GenerateOperation::new(&world, "A3").map_err(|e| e.to_string())?;
    h.execute(&world, c);
    let seconds = started.elapsed().as_secs_f64();
    let op = model::find_by_name(&world, "A3").ok_or("no operation")?;
    let cached = model::toolpath_of(&world, &op).ok_or("no cached path")?;
    let warnings = cached.warnings.iter().map(|w| (w.blocks_post(), format!("{w}"))).collect();
    let post = camcraft_app::posting::post_setup_unwritten(&world).map(|_| ());
    Ok(Outcome { path: cached.path.clone(), warnings, post, seconds })
}
