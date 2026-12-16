//! The Geometry tab of a 2D Adaptive: the Inside / Outside toggle on each
//! pick, the Stock contour row and the side arrows in the viewport.
//! Provenance: our own page law; asserted structurally (labels, roles,
//! commands; no pixels).
//! Gate map: covers ui::egui_app::loop_side_rows, ui::loop_side_viz,
//! ui::state_geometry_pick.

use super::*;
use super::super::stock_contour_section::{STOCK_ASSUMED, STOCK_CONTOUR_NAMES};
use camcraft_app::commands::{ImportModel, SetStock};
use camcraft_app::geometry::{Point3, cube, feature};
use camcraft_app::operation::{self, AdaptiveLoops, FeatureSel, GeoSel, OpType, SrcRef, StockContour, retype_params};
use egui::accesskit::Role;

pub(super) const OP: &str = "Round";

/// A 30 mm block in a 60 mm stock, and a 2D Adaptive on the four edges of
/// its top rim, open on its Geometry tab.
pub(super) fn page() -> Harness<'static, ShellUi> {
    let mut h = Harness::builder().with_size(Vec2::new(1400.0, 1200.0)).build_ui_state(frame, ShellUi::seeded());
    h.run_steps(2);
    let st = &mut h.state_mut().state;
    st.history.execute(&st.world, ImportModel::from_mesh("block", cube(Point3::new(-15.0, -15.0, 0.0), Point3::new(15.0, 15.0, 10.0))));
    let stock = camcraft_app::stock::StockShape::Box { dx: 60.0, dy: 60.0, dz: 10.0 };
    let set = SetStock::new(&st.world, stock, camcraft_app::schema::Location::default()).expect("stock");
    st.history.execute(&st.world, set);
    let feats = camcraft_app::model::find_by_name(&st.world, "block")
        .and_then(|e| camcraft_app::model::features_of(&st.world, &e))
        .expect("features");
    let rim: Vec<GeoSel> = feature::chains(&feats)
        .into_iter()
        .filter(|c| feature::chain_points(&feats, c).iter().all(|p| (p[2] - 10.0).abs() < 1e-9))
        .map(|c| GeoSel { entity: "block".into(), feature: FeatureSel::Chain(c.id) })
        .collect();
    let tool = camcraft_app::model::named_entities(&st.world)
        .into_iter()
        .find_map(|(n, e)| camcraft_app::model::tool_of(&st.world, &e).map(|_| n))
        .expect("seeded tool");
    let params = retype_params(&st.op_ui.params, OpType::Adaptive2D as usize);
    st.pending.push_back(CommandKind::CreateOperation { name: OP.into(), tool, src: SrcRef::Selection(rim), params });
    st.drain_actions();
    crate::actions::target(st, UiTarget::Operation(OP.into()));
    h.run_steps(3);
    h
}

pub(super) fn saved(h: &Harness<'static, ShellUi>) -> (usize, AdaptiveLoops) {
    let st = &h.state().state;
    let op = camcraft_app::model::find_by_name(&st.world, OP)
        .and_then(|e| camcraft_app::model::operation_of(&st.world, &e))
        .expect("operation");
    let picks = match &op.src {
        SrcRef::Selection(items) => items.len(),
        _ => 0,
    };
    match op.params {
        OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. } => (picks, loops),
        _ => panic!("a 2D Adaptive"),
    }
}

pub(super) fn toggles(h: &Harness<'static, ShellUi>, side: &str) -> usize {
    h.query_all_by(|n| n.role() == Role::Button && n.label().as_deref() == Some(side)).count()
}

pub(super) fn click_first(h: &mut Harness<'static, ShellUi>, side: &str) {
    let node = h.query_all_by(|n| n.role() == Role::Button && n.label().as_deref() == Some(side)).next().expect("a toggle");
    node.click();
    h.run_steps(3);
}

#[test]
fn one_click_flips_the_whole_loop_and_undo_flips_it_back() {
    let _g = snapshot_guard();
    let mut h = page();
    let (picks, loops) = saved(&h);
    assert!(picks > 1 && loops == AdaptiveLoops::default(), "{picks} {loops:?}");
    assert_eq!((toggles(&h, "Inside"), toggles(&h, "Outside")), (picks, 0), "each pick shows its side");
    assert_eq!(h.query_all_by_label("Stock contour").count(), 0, "no Outside loop, no stock contour");

    click_first(&mut h, "Inside");
    assert!(saved(&h).1.any_outside());
    assert_eq!((toggles(&h, "Inside"), toggles(&h, "Outside")), (0, picks), "the runs of one loop flip together");
    assert_eq!(h.query_all_by_label("Stock contour").count(), 1);
    assert_eq!(h.query_all_by_label(STOCK_ASSUMED).count(), 1, "the assumed stock is said");

    h.state_mut().state.pending.push_back(CommandKind::Undo);
    h.run_steps(3);
    assert_eq!(saved(&h).1, AdaptiveLoops::default(), "one undo step");
    assert_eq!((toggles(&h, "Inside"), toggles(&h, "Outside")), (picks, 0));
}

#[test]
fn the_setup_stock_outline_is_chosen_by_name() {
    let _g = snapshot_guard();
    let mut h = page();
    click_first(&mut h, "Inside");
    let shows = |h: &Harness<'static, ShellUi>, name: &str| {
        h.query_all_by(|n| n.role() == Role::ComboBox && n.value().as_deref() == Some(name)).count()
    };
    assert_eq!(shows(&h, STOCK_CONTOUR_NAMES[0]), 1);
    h.get_by(|n| n.role() == Role::ComboBox && n.value().as_deref() == Some(STOCK_CONTOUR_NAMES[0])).click();
    h.run_steps(3);
    h.get_by_label(STOCK_CONTOUR_NAMES[1]).click();
    h.run_steps(3);
    assert_eq!(saved(&h).1.stock_contour, vec![StockContour::StockOutline]);
    assert_eq!(shows(&h, STOCK_CONTOUR_NAMES[1]), 1);
    assert_eq!(h.query_all_by_label(STOCK_ASSUMED).count(), 0, "chosen, so nothing is assumed");
}

#[test]
fn the_side_arrows_follow_the_flip_and_a_still_frame_walks_nothing() {
    let _g = snapshot_guard();
    let mut h = page();
    let marks = |h: &Harness<'static, ShellUi>| crate::loop_side_viz::loop_side_marks(&h.state().state, 1.0);
    let inside = marks(&h);
    assert!(!inside.is_empty(), "an Inside loop has its arrows too");
    click_first(&mut h, "Inside");
    let outside = marks(&h);
    assert_eq!(inside.len(), outside.len());
    assert_ne!(inside, outside, "the arrows turn with the side");
    h.run_steps(2);
    let before = operation::selection_walks();
    h.run_steps(3);
    assert_eq!(marks(&h), outside);
    assert_eq!(operation::selection_walks() - before, 0, "a still frame walks no selection");
}
