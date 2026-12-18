//! The opt-in Steered method of 2D Adaptive (seam-map step 5): the file
//! word, the digest law (a byte only for Steered), 3D Pocket's refusal and
//! the named generate refusal of a closed pocket (the planner arm is wired).
//!
//! Provenance: our own fixtures (pocket_support's block with a pocket).
//!
//! Gate map: covers app::operation (params digest, sane, generate),
//! app::project (params, params_impl), motion::machining2d (adaptive_method).

mod common;
mod pocket_support;

use camcraft_app::commands::{AddTool, CreateOperation, GenerateOperation, History, ImportModel, SetStock};
use camcraft_app::links::Links;
use camcraft_app::machining2d::{AdaptiveMethod, PocketStrategy};
use camcraft_app::machining3d::Entry3D;
use camcraft_app::operation::{self, FeatureSel, GeoSel, Height, OpParams, SrcRef};
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;
use camcraft_app::world::new_world;
use camcraft_app::{project, recognize};
use flecs_ecs::prelude::World;
use pocket_support::{block_with_pocket, rounded_rect};
use serde_json::Value;

const TOOL: &str = "EM-0600-4FL";

fn adaptive(method: AdaptiveMethod) -> OpParams {
    OpParams::Adaptive2D {
        tune: Default::default(),
        rest: None,
        blend_radius: None,
        blend_turns: false,
        links: Links::PLANAR,
        stepover: 1.0,
        stock_to_leave: 0.0,
        clearance_z: Height::fixed(30.0),
        retract_z: Some(Height::fixed(25.0)),
        top_z: Height::fixed(20.0),
        bottom_z: Height::fixed(17.0),
        stepdown: 3.0,
        feed: 800.0,
        plunge_feed: 200.0,
        climb: true,
        entry: Entry3D::Helix,
        helix_radius: 1.0,
        optimal_load: camcraft_app::load::DEFAULT_OPTIMAL_LOAD,
        method,
        troch: Default::default(),
        tilt: None,
        corner_relief: Default::default(),
        pass_start: Default::default(),
        picks: Default::default(),
        loops: Default::default(),
    }
}

fn pocket3d(method: AdaptiveMethod) -> OpParams {
    OpParams::Pocket3D {
        pass_start: Default::default(),
        links: Links::ROUGH3D,
        stepover: 2.0,
        stock_to_leave: 0.0,
        clearance_z: Height::fixed(30.0),
        retract_z: Some(Height::fixed(25.0)),
        top_z: Height::fixed(20.0),
        bottom_z: Height::fixed(14.0),
        stepdown: 3.0,
        feed: 800.0,
        plunge_feed: 200.0,
        climb: true,
        strategy: PocketStrategy::Adaptive,
        entry: Entry3D::Helix,
        helix_radius: 1.0,
        rest_rough: false,
        optimal_load: camcraft_app::load::DEFAULT_OPTIMAL_LOAD,
        feed_opt: false,
        shell: false,
        method,
        picks: Default::default(),
    }
}

/// The block, its stock, the tool and "A1" on the pocket floor face.
fn job(method: AdaptiveMethod) -> (World, History, SrcRef) {
    let world = new_world();
    let mut h = History::default();
    let mesh = block_with_pocket(30.0, 20.0, &rounded_rect(17.0, 8.0, 0.0, 1), 17.0, 20.0);
    h.execute(&world, ImportModel::from_mesh("part", mesh));
    h.execute(&world, SetStock::new(&world, StockShape::Box { dx: 70.0, dy: 50.0, dz: 20.0 }, Default::default()).expect("stock"));
    let t = catalog().into_iter().find(|(n, _)| *n == TOOL).map(|(_, t)| t).expect("catalog");
    h.execute(&world, AddTool::new(&world, TOOL, t).expect("tool"));
    let p = recognize::pockets_of(&world, "part").expect("recognised").into_iter().next().expect("the pocket");
    let src = SrcRef::Selection(vec![GeoSel { entity: "part".into(), feature: FeatureSel::Face(p.floor) }]);
    h.execute(&world, CreateOperation::new(&world, "A1", TOOL, src.clone(), adaptive(method)).expect("create"));
    (world, h, src)
}

/// The object of the saved params that carries the `method` word.
fn method_word(saved: &Value) -> Option<&Value> {
    saved.as_object()?.values().find_map(|v| v.get("method"))
}

#[test]
fn the_steered_word_round_trips_and_an_absent_key_reads_spiral() {
    for (m, word) in [(AdaptiveMethod::Spiral, "spiral"), (AdaptiveMethod::Trochoidal, "trochoidal"), (AdaptiveMethod::Steered, "steered")] {
        let saved = project::params_to_json(&adaptive(m));
        assert_eq!(method_word(&saved), Some(&Value::from(word)));
        assert_eq!(project::params_from_json(&saved).expect("reads back"), adaptive(m));
    }
    // A file written before the word existed: no key reads as Spiral.
    let mut old = project::params_to_json(&adaptive(AdaptiveMethod::Spiral));
    let fields = old.as_object_mut().and_then(|o| o.values_mut().find(|v| v.get("method").is_some())).and_then(Value::as_object_mut).expect("grammar");
    fields.remove("method");
    assert_eq!(project::params_from_json(&old).expect("older file reads"), adaptive(AdaptiveMethod::Spiral));
    assert_eq!(AdaptiveMethod::default(), AdaptiveMethod::Spiral);
}

#[test]
fn the_pickers_list_steered_for_2d_only() {
    assert!(AdaptiveMethod::ALL_2D.contains(&AdaptiveMethod::Steered));
    assert!(!AdaptiveMethod::ALL.contains(&AdaptiveMethod::Steered), "3D Pocket's list has no Steered");
}

#[test]
fn only_steered_moves_the_digest() {
    let (world, _h, src) = job(AdaptiveMethod::Spiral);
    let stamp = |m| format!("{:?}", operation::current_stamp(&world, TOOL, &src, &adaptive(m), "A1", None).expect("stamp"));
    // Pinned from the build before Steered existed.
    assert_eq!(stamp(AdaptiveMethod::Spiral), PINNED_SPIRAL);
    assert_eq!(stamp(AdaptiveMethod::Trochoidal), PINNED_TROCHOIDAL);
    assert_ne!(stamp(AdaptiveMethod::Steered), stamp(AdaptiveMethod::Spiral));
    assert_ne!(stamp(AdaptiveMethod::Steered), stamp(AdaptiveMethod::Trochoidal));
}

const PINNED_SPIRAL: &str = "GenStamp(7756780622601222796)";
const PINNED_TROCHOIDAL: &str = "GenStamp(1710374246454745105)";

#[test]
fn a_3d_pocket_with_steered_is_refused_by_name() {
    let why = pocket3d(AdaptiveMethod::Steered).named_refusal().expect("refused");
    assert!(why.contains("Steered") && why.contains("3D Pocket"), "{why}");
    assert!(pocket3d(AdaptiveMethod::Trochoidal).named_refusal().is_none());
    assert!(pocket3d(AdaptiveMethod::Spiral).named_refusal().is_none());
}

#[test]
fn a_2d_adaptive_with_steered_in_a_closed_pocket_is_refused_at_generate_by_name() {
    let (world, _h, _src) = job(AdaptiveMethod::Steered);
    let err = GenerateOperation::new(&world, "A1").map(|_| ()).expect_err("refused").to_string();
    // The planner's own entry refusal (a helix that cannot turn out) meets this
    // closed pocket before the adapter's "closed pocket" text: both are named.
    assert!(err.contains("adaptive (steered)") && err.contains("entry refused"), "{err}");
}
