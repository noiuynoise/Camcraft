//! The Stock contour section of a 2D Adaptive's Geometry tab: Selected
//! contours arms the viewport pick, a pick lands as one undoable edit, the
//! list takes Remove and, for an open chain, the stock side; the picked
//! contours stand in the viewport in a colour of their own.
//! Provenance: our own page law; asserted structurally (labels, roles,
//! commands; no pixels). The screenshots are opt-in evidence.
//! Gate map: covers ui::egui_app::stock_contour_section, ui::stock_contour_pick,
//! ui::loop_side_viz.

use super::adaptive_loop_side::{OP, click_first, page, saved};
use super::super::stock_contour_section::{STOCK_CONTOUR_NAMES, STOCK_DECLARED};
use super::*;
use crate::interact::Mods;
use crate::stock_contour_pick::{PICK_CONTOUR, STOP_PICKING};
use camcraft_app::commands::{DxfOptions, ImportDxf};
use camcraft_app::operation::{FeatureSel, GeoSel, StockContour, StockSide};
use egui::accesskit::Role;

/// A closed 40 mm square round the 30 mm block, and an open line across it.
const DXF: &str = "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n\
    0\nLWPOLYLINE\n8\nstock\n90\n4\n70\n1\n10\n-20\n20\n-20\n10\n20\n20\n-20\n10\n20\n20\n20\n10\n-20\n20\n20\n\
    0\nLWPOLYLINE\n8\nline\n90\n2\n70\n0\n10\n-20\n20\n18\n10\n20\n20\n18\n0\nENDSEC\n0\nEOF\n";

/// The page with its Outside loop, the drawing, and the stock contour armed.
fn armed() -> Harness<'static, ShellUi> {
    let mut h = page();
    {
        let st = &mut h.state_mut().state;
        st.history.execute(&st.world, ImportDxf::from_bytes(&st.world, None, "lines.dxf", DXF.as_bytes(), &DxfOptions::default()).expect("drawing"));
    }
    click_first(&mut h, "Inside");
    h.get_by(|n| n.role() == Role::ComboBox && n.value().as_deref() == Some(STOCK_CONTOUR_NAMES[0])).click();
    h.run_steps(3);
    h.get_by_label(STOCK_CONTOUR_NAMES[2]).click();
    h.run_steps(3);
    h
}

fn chain(h: &Harness<'static, ShellUi>, layer: &str) -> GeoSel {
    let (_, sk) = camcraft_app::sketch::find(&h.state().state.world, "lines").expect("the drawing");
    let chains = sk.data.chains().by_layer(layer);
    GeoSel { entity: "lines".into(), feature: FeatureSel::SketchChain(chains[0].id()) }
}

fn take(h: &mut Harness<'static, ShellUi>, pick: GeoSel, mods: Mods) {
    crate::stock_contour_pick::take(&mut h.state_mut().state, pick, mods);
    h.run_steps(3);
}

fn take_chain(h: &mut Harness<'static, ShellUi>, layer: &str) {
    let pick = chain(h, layer);
    take(h, pick, Mods::default());
}

fn buttons(h: &Harness<'static, ShellUi>, label: &str) -> usize {
    h.query_all_by(|n| n.role() == Role::Button && n.label().as_deref() == Some(label)).count()
}

#[test]
fn selected_contours_arms_the_pick_and_the_row_is_shown() {
    let _g = snapshot_guard();
    let h = armed();
    assert!(h.state().state.op_ui.stock_pick, "choosing Selected contours arms the pick");
    assert_eq!(buttons(&h, STOP_PICKING), 1, "the pick button says it is armed");
    assert_eq!(saved(&h).1.stock_contour, Vec::<StockContour>::new(), "nothing is stored until a contour is picked");
    assert_eq!(buttons(&h, PICK_CONTOUR), 0);
}

#[test]
fn a_pick_is_one_undo_step_and_the_list_takes_remove() {
    let _g = snapshot_guard();
    let mut h = armed();
    let closed = chain(&h, "stock");
    take(&mut h, closed.clone(), Mods::default());
    let loops = saved(&h).1;
    assert!(matches!(&loops.stock_contour[..], [StockContour::Picked { picks, .. }] if picks == std::slice::from_ref(&closed)), "{loops:?}");
    assert_eq!(h.query_all_by_label(STOCK_DECLARED).count(), 1, "the declared stock is said");
    assert_eq!(buttons(&h, "Stock on the left") + buttons(&h, "Stock on the right"), 0, "a closed loop has no side");
    h.state_mut().state.pending.push_back(CommandKind::Undo);
    h.run_steps(3);
    assert!(saved(&h).1.stock_contour.is_empty(), "one undo takes the pick back");
    // A plain click on a held contour takes it out; Remove does too.
    take(&mut h, closed.clone(), Mods::default());
    assert_eq!(buttons(&h, "Remove"), 1);
    take(&mut h, closed.clone(), Mods::default());
    assert!(saved(&h).1.stock_contour.is_empty(), "a click on the held contour removes it");
    take(&mut h, closed, Mods::default());
    click_first(&mut h, "Remove");
    assert!(saved(&h).1.stock_contour.is_empty(), "Remove takes the contour out");
}

#[test]
fn an_open_chain_has_a_stock_side_that_flips() {
    let _g = snapshot_guard();
    let mut h = armed();
    take_chain(&mut h, "line");
    assert_eq!(buttons(&h, "Stock on the left"), 1);
    click_first(&mut h, "Stock on the left");
    assert!(matches!(&saved(&h).1.stock_contour[..], [StockContour::Picked { side: StockSide::Right, .. }]));
    assert_eq!(buttons(&h, "Stock on the right"), 1);
    h.state_mut().state.pending.push_back(CommandKind::Undo);
    h.run_steps(3);
    assert!(matches!(&saved(&h).1.stock_contour[..], [StockContour::Picked { side: StockSide::Left, .. }]), "the flip is one undo step");
}

#[test]
fn a_point_is_refused_and_the_setup_stock_is_chosen_again_by_name() {
    let _g = snapshot_guard();
    let mut h = armed();
    let point = GeoSel { entity: OP.into(), feature: FeatureSel::Vertex(1) };
    take(&mut h, point, Mods::default());
    assert!(saved(&h).1.stock_contour.is_empty());
    assert!(h.state().state.status.contains("a point bounds nothing"), "{}", h.state().state.status);
    take_chain(&mut h, "stock");
    h.get_by(|n| n.role() == Role::ComboBox && n.value().as_deref() == Some(STOCK_CONTOUR_NAMES[2])).click();
    h.run_steps(3);
    h.get_by_label(STOCK_CONTOUR_NAMES[1]).click();
    h.run_steps(3);
    assert_eq!(saved(&h).1.stock_contour, vec![StockContour::StockOutline]);
    assert!(!h.state().state.op_ui.stock_pick, "choosing a word stops the pick");
}

#[test]
fn the_picked_contour_stands_in_the_viewport_in_its_own_colour() {
    let _g = snapshot_guard();
    let mut h = armed();
    let marks = |h: &Harness<'static, ShellUi>| crate::loop_side_viz::loop_side_marks(&h.state().state, 1.0);
    let before = marks(&h);
    take_chain(&mut h, "stock");
    let after = marks(&h);
    let palette = crate::egui_app::colorvision::palette_of(&h.state().state.session_prefs);
    assert_ne!(palette.bound_open, palette.bound_include);
    assert_eq!(after.iter().filter(|m| m.rgb == palette.bound_open).count(), 4, "the four sides of the contour");
    assert_eq!(after.iter().filter(|m| m.rgb == palette.bound_include).count(), before.iter().filter(|m| m.rgb == palette.bound_include).count(), "the machined loops' arrows are unchanged");
}

/// An open chain's row fits the panel at its normal width: the side button and
/// Remove stand inside it, Delete operation is not cut off, and no blank band
/// opens between the list and the note under it.
#[test]
fn an_open_chain_row_fits_the_panel_and_leaves_no_blank_band() {
    let _g = snapshot_guard();
    let mut h = armed();
    take_chain(&mut h, "line");
    let screen = 1400.0;
    let right = |h: &Harness<'static, ShellUi>, label: &str| h.get_by_role_and_label(Role::Button, label).rect();
    let (side, remove, delete) = (right(&h, "Stock on the left"), right(&h, "Remove"), right(&h, "Delete operation"));
    assert!(delete.right() <= screen, "Delete operation is whole: {delete:?}");
    assert!(side.right() <= delete.right() && remove.right() <= delete.right(), "the row stays in the panel: {side:?} {remove:?} {delete:?}");
    assert!(remove.right() <= screen - 8.0, "Remove is on screen: {remove:?}");
    let note = h.get_by_label(STOCK_DECLARED).rect();
    assert!(note.top() - remove.bottom() < 40.0, "no blank band under the list: remove {remove:?} note {note:?}");
}

/// Opt-in evidence: the section armed, with a closed contour, and with an
/// open chain, written to the folder `CAMCRAFT_STOCK_CONTOUR_SHOTS_OUT` names.
#[test]
#[ignore = "evidence generator: opt-in with CAMCRAFT_STOCK_CONTOUR_SHOTS_OUT"]
fn render_stock_contour_evidence() {
    let _gpu = crate::headless_gpu::gpu_guard();
    let Some(out) = std::env::var_os("CAMCRAFT_STOCK_CONTOUR_SHOTS_OUT").map(std::path::PathBuf::from) else { return };
    let _ = std::fs::create_dir_all(&out);
    let _g = snapshot_guard();
    let mut h = armed();
    h.render().expect("render").save(out.join("1_armed.png")).expect("save image");
    take_chain(&mut h, "stock");
    h.run_steps(4);
    h.render().expect("render").save(out.join("2_closed_contour.png")).expect("save image");
    take_chain(&mut h, "stock");
    take_chain(&mut h, "line");
    h.run_steps(4);
    h.render().expect("render").save(out.join("3_open_chain.png")).expect("save image");
}
