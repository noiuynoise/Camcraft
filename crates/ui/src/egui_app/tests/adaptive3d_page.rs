//! 3D Adaptive's page: Heights shows the coarse and the fine stepdown,
//! Passes the radial and the axial stock to leave, and the page has no
//! orientation editor (the kind takes no 3+2 index). An untouched fine
//! stepdown field keeps the draft's bits.
//! Provenance: our own page law; asserted structurally (labels; no pixels).

use super::untouched_fields::{Leave, click_in_and_out};
use super::*;
use camcraft_app::operation::{KindInfo, OpType};

fn kind(ty: OpType) -> usize {
    KindInfo::ALL.iter().position(|k| k.ty == ty).unwrap_or(usize::MAX)
}

/// The tab named `tab` of a draft retyped to 3D Adaptive, drawn.
fn tab_of(tab: &str) -> Harness<'static, ShellUi> {
    let mut harness = shell_harness();
    let cur = harness.state().state.op_ui.params.clone();
    harness.state_mut().state.op_ui.params = crate::operations::retype(&cur, kind(OpType::Adaptive3D));
    let at = super::super::op_tabs::SECTIONS.iter().position(|s| *s == tab);
    harness.state_mut().state.op_tab = at.unwrap_or(0);
    harness.run();
    harness
}

#[test]
fn the_heights_tab_shows_the_coarse_and_the_fine_stepdown() {
    let h = tab_of("Heights");
    assert!(matches!(h.state().state.op_ui.params, OpParams::Adaptive3D { .. }), "the draft is a 3D Adaptive");
    for label in ["Coarse stepdown", "Fine stepdown"] {
        assert_eq!(h.query_all_by_label(label).count(), 1, "Heights shows {label}");
    }
    assert_eq!(h.query_all_by_label("Stepdown").count(), 0, "the plain stepdown row is renamed");
}

#[test]
fn the_passes_tab_shows_both_allowances() {
    let h = tab_of("Passes");
    for label in ["Radial stock to leave", "Axial stock to leave"] {
        assert_eq!(h.query_all_by_label(label).count(), 1, "Passes shows {label}");
    }
    assert_eq!(h.query_all_by_label("Stock to leave").count(), 0, "one allowance row is split in two");
}

#[test]
fn an_untouched_fine_stepdown_keeps_the_draft() {
    const FINE: f64 = 1.234_567_890_123_4;
    let mut h = tab_of("Heights");
    if let OpParams::Adaptive3D { fine_stepdown, .. } = &mut h.state_mut().state.op_ui.params {
        *fine_stepdown = FINE;
    }
    h.run_steps(3);
    let done = h.state().state.history.done_len();
    click_in_and_out(&mut h, "Fine stepdown", 0, Leave::Tab, "");
    assert_eq!(h.state().state.history.done_len(), done, "history");
    let OpParams::Adaptive3D { fine_stepdown, .. } = &h.state().state.op_ui.params else { panic!("3D Adaptive draft") };
    assert_eq!(fine_stepdown.to_bits(), FINE.to_bits(), "the fine stepdown is not re-rounded");
}

/// Evidence for the phase 3 review: the shell with a 3D Adaptive in the
/// operation list, its Heights, Passes, Feeds and Geometry tabs. Opt-in: an
/// ignored test that writes PNGs only when `CAMCRAFT_ADAPTIVE3D_SHOTS_OUT`
/// names a folder.
#[test]
#[ignore = "evidence generator: opt-in with CAMCRAFT_ADAPTIVE3D_SHOTS_OUT"]
fn render_adaptive3d_page_evidence() {
    let _gpu = crate::headless_gpu::gpu_guard();
    let Some(out) = std::env::var_os("CAMCRAFT_ADAPTIVE3D_SHOTS_OUT").map(std::path::PathBuf::from) else { return };
    let _ = std::fs::create_dir_all(&out);
    let mut h = Harness::builder().with_size(Vec2::new(1500.0, 1180.0)).build_ui_state(frame, ShellUi::seeded());
    h.run_steps(2);
    let (tool, src) = {
        let st = &h.state().state;
        let e = model::find_by_name(&st.world, "Contour1").expect("the seed's op");
        let op = model::operation_of(&st.world, &e).expect("op");
        let model_src = match &op.src {
            SrcRef::Selection(items) => items.first().map(|g| SrcRef::Entity(g.entity.clone())).unwrap_or_else(|| op.src.clone()),
            other => other.clone(),
        };
        (op.tool.clone(), model_src)
    };
    let mut params = camcraft_app::operation::seed_params(kind(OpType::Adaptive3D));
    if let OpParams::Adaptive3D { stepdown, fine_stepdown, stock_to_leave, axial_stock_to_leave, .. } = &mut params {
        *stepdown = 10.0;
        *fine_stepdown = 2.0;
        *stock_to_leave = 0.3;
        *axial_stock_to_leave = 0.15;
    }
    let name = "3D Adaptive1".to_owned();
    let st = &mut h.state_mut().state;
    st.pending.push_back(CommandKind::CreateOperation { name: name.clone(), tool, src, params });
    st.pending.push_back(CommandKind::Select(Some(name.clone())));
    st.ui_target = UiTarget::Operation(name);
    h.run_steps(4);
    for tab in ["Heights", "Passes", "Feeds", "Geometry", "Lead in / Lead out"] {
        let at = super::super::op_tabs::SECTIONS.iter().position(|s| *s == tab).unwrap_or(0);
        h.state_mut().state.op_tab = at;
        h.run_steps(4);
        let file = tab.to_ascii_lowercase().replace([' ', '/'], "_").replace("__", "_");
        h.render().expect("render").save(out.join(format!("adaptive3d_{file}.png"))).expect("save image");
    }
}
