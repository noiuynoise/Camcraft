//! Evidence pictures for the 3D Adaptive review: a generated 3D Adaptive
//! path on a frustum, drawn by the app's own viewport pipelines and toolpath
//! overlay (`View3D`, `interact::toolpath_overlay`), and the machined stock
//! the app's field view builds from it. Opt-in: an ignored test that writes
//! PNGs only when `CAMCRAFT_ADAPTIVE3D_SHOTS_OUT` names a folder.
//!
//! Provenance: our own test rig, on the pattern of `gpu_render`'s docs
//! frames; nothing here runs in the app path.

use std::path::PathBuf;

use camcraft_app::commands::{AddTool, CreateOperation, GenerateOperation, ImportModel, SetStock};
use camcraft_app::geometry::{IDENTITY_Q, Mesh, Point3, Triangle, transform_point};
use camcraft_app::links::Links;
use camcraft_app::machining3d::Entry3D;
use camcraft_app::operation::{Height, OpParams, SrcRef};
use camcraft_app::schema::Location;
use camcraft_app::stock::StockShape;
use camcraft_app::{model, setup, setup_align};
use camcraft_ui::interact;
use camcraft_ui::state::{DisplayMode, State};
use camcraft_ui::viewport::{Camera, GpuPart, ProjectionMode, View3D};
use egui_wgpu::wgpu;
use image::RgbaImage;

const TOOL: &str = "EM-0600-4FL";
const W: u32 = 1400;
const H: u32 = 1000;
const FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;

/// A closed frustum: a `base` square at z 0 narrowing to a `top` square at
/// height `h`, outward-wound (the app test's fixture).
fn frustum(base: f64, top: f64, h: f64) -> Mesh {
    let (b, t) = (base * 0.5, top * 0.5);
    let lo = [Point3::new(-b, -b, 0.0), Point3::new(b, -b, 0.0), Point3::new(b, b, 0.0), Point3::new(-b, b, 0.0)];
    let hi = [Point3::new(-t, -t, h), Point3::new(t, -t, h), Point3::new(t, t, h), Point3::new(-t, t, h)];
    let mut f = vec![
        Triangle::new(lo[0], lo[2], lo[1]),
        Triangle::new(lo[0], lo[3], lo[2]),
        Triangle::new(hi[0], hi[1], hi[2]),
        Triangle::new(hi[0], hi[2], hi[3]),
    ];
    for i in 0..4 {
        let j = (i + 1) % 4;
        f.push(Triangle::new(lo[i], lo[j], hi[j]));
        f.push(Triangle::new(lo[i], hi[j], hi[i]));
    }
    Mesh::from_facets(f)
}

fn params() -> OpParams {
    OpParams::Adaptive3D {
        tune: Default::default(),
        links: Links::PLANAR,
        stepover: 1.0,
        stock_to_leave: 0.3,
        axial_stock_to_leave: 0.1,
        clearance_z: Height::fixed(30.0),
        retract_z: Some(Height::fixed(25.0)),
        top_z: Height::fixed(20.0),
        bottom_z: Height::fixed(0.0),
        stepdown: 10.0,
        fine_stepdown: 2.5,
        feed: 800.0,
        plunge_feed: 200.0,
        climb: true,
        entry: Entry3D::Helix,
        helix_radius: 1.0,
        optimal_load: camcraft_app::load::DEFAULT_OPTIMAL_LOAD,
        pass_start: Default::default(),
        loops: Default::default(),
    }
}

fn ftoz(v: f64) -> f32 {
    if v.is_finite() { v as f32 } else { 0.0 }
}

fn soup(state: &State, entity: &flecs_ecs::prelude::Entity) -> Vec<[f32; 3]> {
    let tris = model::facets_of(&state.world, entity).unwrap_or_default();
    let loc = setup_align::view_pose(&state.world, entity).unwrap_or_default();
    tris.iter()
        .flat_map(|t| [t.a, t.b, t.c])
        .map(|p| transform_point(p, loc.pos, loc.rot))
        .map(|p| [ftoz(p.x), ftoz(p.y), ftoz(p.z)])
        .collect()
}

fn part(verts: Vec<[f32; 3]>, stock: bool) -> GpuPart {
    GpuPart { source: None, verts, selected: false, stock, fill: false, classes: Vec::new() }
}

fn models(state: &State) -> Vec<GpuPart> {
    model::model_entities(&state.world).into_iter().map(|(_, e)| part(soup(state, &e), false)).collect()
}

fn stock_block(state: &State) -> Option<GpuPart> {
    let name = setup::stock_entity_name(&state.world, setup::active(&state.world).as_deref());
    let e = model::find_by_name(&state.world, &name)?;
    model::is_stock(&state.world, &e).then(|| part(soup(state, &e), true))
}

fn frame(device: &wgpu::Device, queue: &wgpu::Queue, parts: &[GpuPart], paths: Option<&interact::PathOverlay>, cam: &Camera) -> Option<RgbaImage> {
    let mut view = View3D::new(device, FORMAT, W, H);
    view.set_document(device, queue, parts);
    if let Some(p) = paths {
        view.set_overlay(device, queue, &p.lines.flat());
        view.set_arrows(device, queue, &p.arrows.flat());
        view.set_marks(device, queue, &p.marks.flat());
    }
    let mvp = cam.mvp(f64::from(W) / f64::from(H));
    let mut enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("adaptive3d-evidence") });
    view.render(queue, &mut enc, &mvp, cam.eye_f32(), DisplayMode::ShadedEdges);
    queue.submit([enc.finish()]);
    let (rgba, w, h) = view.snapshot_rgba(device, queue)?;
    RgbaImage::from_raw(w, h, rgba)
}

fn cam(yaw: f64, pitch: f64, dist: f64) -> Camera {
    Camera {
        target: [0.0, 0.0, 8.0],
        yaw,
        pitch,
        dist,
        projection: ProjectionMode::Perspective,
        frame: camcraft_ui::view_frame::ViewFrame::Mill,
    }
}

#[test]
#[ignore = "evidence generator: opt-in with CAMCRAFT_ADAPTIVE3D_SHOTS_OUT"]
fn render_adaptive3d_toolpath_evidence() {
    let Some(out) = std::env::var_os("CAMCRAFT_ADAPTIVE3D_SHOTS_OUT").map(PathBuf::from) else { return };
    let _ = std::fs::create_dir_all(&out);
    let mut state = State::new();
    {
        let st = &mut state;
        let w = &st.world;
        let loc = Location { pos: Point3::ZERO, rot: IDENTITY_Q };
        st.history.execute(w, ImportModel::from_mesh("frustum", frustum(30.0, 10.0, 20.0)));
        st.history.execute(w, SetStock::new(w, StockShape::Box { dx: 44.0, dy: 44.0, dz: 20.0 }, loc).expect("stock"));
        let t = camcraft_app::tools::catalog().into_iter().find(|(n, _)| *n == TOOL).map(|(_, t)| t).expect("catalog");
        st.history.execute(w, AddTool::new(w, TOOL, t).expect("tool"));
        st.history.execute(w, CreateOperation::new(w, "3D Adaptive1", TOOL, SrcRef::Entity("frustum".into()), params()).expect("create"));
        st.history.execute(w, GenerateOperation::new(w, "3D Adaptive1").expect("generate"));
        st.doc_version += 1;
    }
    let op = model::find_by_name(&state.world, "3D Adaptive1").expect("op");
    let path = model::toolpath_of(&state.world, &op).expect("generated");
    println!("generated {} moves, {} warnings", path.path.moves.len(), path.warnings.len());
    state.show_all_paths = true;
    let paths = interact::toolpath_overlay(&state);
    assert!(!paths.lines.is_empty(), "the path draws");

    let Some(gpu) = camcraft_ui::headless_gpu::device_for_test("adaptive3d_render").expect("gpu") else {
        eprintln!("no usable GPU adapter - skipping");
        return;
    };
    let (device, queue) = (&gpu.device, &gpu.queue);
    let mut with_stock = models(&state);
    with_stock.extend(stock_block(&state));
    let shots: Vec<(&str, Vec<GpuPart>, bool, Camera)> = vec![
        ("adaptive3d_app_path_iso", with_stock, true, cam(0.9, 0.45, 95.0)),
        ("adaptive3d_app_path_model", models(&state), true, cam(0.6, 0.30, 80.0)),
        ("adaptive3d_app_path_top", models(&state), true, cam(0.0, 1.45, 85.0)),
    ];
    for (name, parts, show, c) in &shots {
        let img = frame(device, queue, parts, show.then_some(&paths), c).expect("readback");
        img.save(out.join(format!("{name}.png"))).expect("save");
    }
    // The machined stock the app's field view builds from the program.
    let fv = camcraft_app::stock_view::field_view_with(&state.world, 3.0e6).expect("field view");
    let tris = camcraft_app::stock_export::machined_mesh(&fv).expect("a closed shell");
    let verts: Vec<[f32; 3]> = tris.iter().flat_map(|t| [t.a, t.b, t.c].map(|p| [p.x as f32, p.y as f32, p.z as f32])).collect();
    for (name, c) in [("adaptive3d_app_machined_iso", cam(0.9, 0.45, 95.0)), ("adaptive3d_app_machined_low", cam(0.5, 0.22, 80.0))] {
        let img = frame(device, queue, &[part(verts.clone(), true)], None, &c).expect("readback");
        img.save(out.join(format!("{name}.png"))).expect("save");
    }
}
