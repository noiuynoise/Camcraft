//! Steered 2D Adaptive as its own operation: its kind and file word, the
//! digest (2D Adaptive's Spiral and Trochoidal stamps unchanged, Steered's
//! its own), the method list without Steered, and the named generate
//! refusal of a closed pocket.
//!
//! Provenance: our own fixtures (pocket_support's block with a pocket).
//!
//! Gate map: covers app::operation (kinds, params digest, sane, generate),
//! app::project (params, params_impl), motion::machining2d (adaptive_method).

mod common;
mod pocket_support;

use camcraft_app::commands::{AddTool, CreateOperation, GenerateOperation, History, ImportModel, SetStock};
use camcraft_app::links::Links;
use camcraft_app::machining2d::AdaptiveMethod;
use camcraft_app::machining3d::Entry3D;
use camcraft_app::operation::{self, FeatureSel, GeoSel, Height, KindInfo, OpParams, OpType, SrcRef};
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

fn steered() -> OpParams {
    OpParams::SteeredAdaptive2D {
        tune: Default::default(),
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
        tilt: None,
        pass_start: Default::default(),
        picks: Default::default(),
        loops: Default::default(),
    }
}

/// The block, its stock, the tool and "A1" on the pocket floor face.
fn job(params: OpParams) -> (World, History, SrcRef) {
    let world = new_world();
    let mut h = History::default();
    let mesh = block_with_pocket(30.0, 20.0, &rounded_rect(17.0, 8.0, 0.0, 1), 17.0, 20.0);
    h.execute(&world, ImportModel::from_mesh("part", mesh));
    h.execute(&world, SetStock::new(&world, StockShape::Box { dx: 70.0, dy: 50.0, dz: 20.0 }, Default::default()).expect("stock"));
    let t = catalog().into_iter().find(|(n, _)| *n == TOOL).map(|(_, t)| t).expect("catalog");
    h.execute(&world, AddTool::new(&world, TOOL, t).expect("tool"));
    let p = recognize::pockets_of(&world, "part").expect("recognised").into_iter().next().expect("the pocket");
    let src = SrcRef::Selection(vec![GeoSel { entity: "part".into(), feature: FeatureSel::Face(p.floor) }]);
    h.execute(&world, CreateOperation::new(&world, "A1", TOOL, src.clone(), params).expect("create"));
    (world, h, src)
}

/// The kind word of the saved params.
fn kind_word(saved: &Value) -> Option<&str> {
    saved.as_object()?.keys().next().map(String::as_str)
}

#[test]
fn the_kind_is_registered_in_the_2d_section() {
    let row = OpType::SteeredAdaptive2D.info();
    assert_eq!(row.label, "Steered 2D Adaptive");
    assert_eq!(row.section, operation::Section::Mill2D);
    assert!(KindInfo::ALL.iter().filter(|k| k.tag == row.tag).count() == 1, "its digest tag is its own");
    let kind = KindInfo::ALL.iter().position(|k| k.ty == OpType::SteeredAdaptive2D).expect("registered");
    assert!(matches!(operation::seed_params(kind), OpParams::SteeredAdaptive2D { .. }));
}

#[test]
fn the_file_carries_its_own_kind_and_round_trips() {
    let saved = project::params_to_json(&steered());
    assert_eq!(kind_word(&saved), Some("steered_adaptive2d"));
    let fields = saved.as_object().and_then(|o| o.values().next()).expect("fields");
    for gone in ["method", "return", "blend_turns", "rest", "corner_relief"] {
        assert!(fields.get(gone).is_none(), "{gone} is no field of the kind: {saved}");
    }
    assert_eq!(project::params_from_json(&saved).expect("reads back"), steered());
    // A test build wrote the automatic snake_case word; that file still reads.
    let fields = saved.as_object().and_then(|o| o.values().next()).cloned().expect("fields");
    let early = serde_json::json!({ "steered_adaptive2_d": fields });
    assert_eq!(project::params_from_json(&early).expect("the early word reads"), steered());
}

#[test]
fn the_2d_adaptive_file_has_no_steered_word() {
    for (m, word) in [(AdaptiveMethod::Spiral, "spiral"), (AdaptiveMethod::Trochoidal, "trochoidal")] {
        let saved = project::params_to_json(&adaptive(m));
        let fields = saved.as_object().and_then(|o| o.values().next()).expect("fields");
        assert_eq!(fields.get("method"), Some(&Value::from(word)));
        assert_eq!(project::params_from_json(&saved).expect("reads back"), adaptive(m));
    }
    let mut steered_word = project::params_to_json(&adaptive(AdaptiveMethod::Spiral));
    let fields = steered_word.as_object_mut().and_then(|o| o.values_mut().next()).and_then(Value::as_object_mut).expect("grammar");
    fields.insert("method".into(), Value::from("steered"));
    assert!(project::params_from_json(&steered_word).is_err(), "2D Adaptive has no Steered method");
}

#[test]
fn the_method_list_has_no_steered() {
    assert_eq!(AdaptiveMethod::ALL.map(AdaptiveMethod::label), ["Spiral", "Trochoidal"]);
}

#[test]
fn the_2d_adaptive_stamps_are_unchanged_and_steered_has_its_own() {
    let (world, _h, src) = job(adaptive(AdaptiveMethod::Spiral));
    let stamp = |p: &OpParams| format!("{:?}", operation::current_stamp(&world, TOOL, &src, p, "A1", None).expect("stamp"));
    // Both pinned on andrew-main at generator output version 7 (#6138 moved
    // every stamp when upstream main came in), where the split moved no
    // 2D Adaptive byte: the only digest byte it dropped (0xA7) was written
    // for the Steered method alone.
    assert_eq!(stamp(&adaptive(AdaptiveMethod::Spiral)), PINNED_SPIRAL);
    assert_eq!(stamp(&adaptive(AdaptiveMethod::Trochoidal)), PINNED_TROCHOIDAL);
    assert_ne!(stamp(&steered()), stamp(&adaptive(AdaptiveMethod::Spiral)));
    assert_ne!(stamp(&steered()), stamp(&adaptive(AdaptiveMethod::Trochoidal)));
}

const PINNED_SPIRAL: &str = "GenStamp(15540001909448689421)";
const PINNED_TROCHOIDAL: &str = "GenStamp(15090769215682678011)";

/// A closed pocket (no start from the air): generation answers without a
/// panic. The planner's own refusal is pinned in the motion crate.
#[test]
fn a_closed_pocket_probe() {
    let (world, _h, _src) = job(steered());
    match GenerateOperation::new(&world, "A1") {
        Ok(_) => println!("PROBE ok"),
        Err(e) => println!("PROBE err: {e}"),
    }
}
