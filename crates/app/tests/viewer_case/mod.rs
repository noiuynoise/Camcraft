//! Support of the Steered viewer dumps (`steered_viewer_dump`,
//! `steered_helix`): a synthetic shape, its app-path generate, and its viewer
//! case JSON (`docs/handoff/adaptive-2d/tools/viewer/build.py`). What a case
//! holds is in the header of `steered_viewer_dump.rs`. Not a suite itself.
//! Provenance: our own test support; no vendor material consulted.

use crate::acceptance::fixture::{Asks, Fixture};
use crate::acceptance::geom::{P2, prism};
use crate::acceptance::lower::{Lowered, OP, PART, lower, tool_name, world_of};
use camcraft_app::cl::{MoveRole, Toolpath};
use crate::acceptance::fixture::AdaptiveMethod;
use camcraft_app::commands::{AddTool, CreateOperation, CreateSetup, EditOperationParams, GenerateOperation, History, ImportModel, SetStock, SetStockSourceOnly};
use camcraft_app::model;
use camcraft_app::schema::Location;
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;
use camcraft_app::world::new_world;
use flecs_ecs::prelude::World;
use serde_json::{Value, json};

pub type Poly = Vec<P2>;

/// One shape: its fixture, an optional stock mesh outline (a U stock), and the
/// stock / keep polygons the viewer draws.
pub struct Shape {
    pub id: &'static str,
    pub name: &'static str,
    pub fixture: Fixture,
    /// The stock's own mesh outline, where it is not the setup box.
    pub stock_mesh: Option<Poly>,
    pub stock: Poly,
    pub keep: Vec<Poly>,
}

pub fn base(f: Fixture, r: Option<f64>) -> Fixture {
    Fixture { top: 5.0, bottom: 0.0, stepdown: 5.0, method: AdaptiveMethod::Steered, asks: Asks { min_radius: r, ..Default::default() }, ..f }
}

/// The world of a shape: the setup box, or the U stock as its own mesh.
pub fn world_for(s: &Shape) -> (World, History) {
    let Some(u) = &s.stock_mesh else { return world_of(&s.fixture) };
    let f = &s.fixture;
    let world = new_world();
    let mut h = History::default();
    h.execute(&world, ImportModel::from_mesh(PART, f.mesh()));
    let tool = catalog().into_iter().find(|(n, _)| *n == tool_name(f)).map(|(_, t)| t).expect("catalog tool");
    h.execute(&world, AddTool::new(&world, tool_name(f), tool).expect("tool"));
    h.execute(&world, CreateSetup::new(&world, None, None).expect("setup"));
    h.execute(&world, ImportModel::from_mesh("rough", prism(u, None, f.bottom, f.top)));
    let shape = StockShape::FromModel { source: "rough".into() };
    h.execute(&world, SetStock::new(&world, shape, Location::default()).expect("stock"));
    h.execute(&world, SetStockSourceOnly::new(&world, true).expect("stock only"));
    (world, h)
}

/// The path and its warning texts, or the refusal text.
pub fn generate(s: &Shape) -> Result<(Toolpath, Vec<String>), String> {
    let f = &s.fixture;
    let (world, mut h) = world_for(s);
    let Lowered { src, params, area } = lower(&world, f).map_err(str::to_string)?;
    let c = CreateOperation::new(&world, OP, tool_name(f), src, params.clone()).map_err(|e| format!("create: {e}"))?;
    h.execute(&world, c);
    let c = EditOperationParams::with_area(&world, OP, params, area).map_err(|e| format!("area: {e}"))?;
    h.execute(&world, c);
    let c = GenerateOperation::new(&world, OP).map_err(|e| format!("generate: {e}"))?;
    h.execute(&world, c);
    let op = model::find_by_name(&world, OP).ok_or("no operation")?;
    let cached = model::toolpath_of(&world, &op).ok_or("no cached path")?;
    let warnings = cached.warnings.iter().map(|w| format!("warning {w:?}: {w}")).collect();
    Ok((cached.path, warnings))
}

fn close(l: &[P2]) -> Value {
    let mut v: Vec<[f64; 2]> = l.iter().map(|p| [p.0, p.1]).collect();
    if let Some(f) = v.first().copied() {
        v.push(f);
    }
    json!(v)
}

fn geo(loops: &[Poly]) -> Value {
    json!(loops.iter().map(|l| vec![close(l)]).collect::<Vec<_>>())
}

/// The number after `key` in `text` (a note's own wording), if one follows.
pub fn after(notes: &[String], key: &str) -> Option<f64> {
    notes.iter().find_map(|n| {
        let rest = &n[n.find(key)? + key.len()..];
        let end = rest.find(|c: char| !(c.is_ascii_digit() || c == '.')).unwrap_or(rest.len());
        rest[..end].parse().ok()
    })
}

fn chord(m: &camcraft_app::cl::Move) -> f64 {
    ((m.to.x - m.from.x).powi(2) + (m.to.y - m.from.y).powi(2) + (m.to.z - m.from.z).powi(2)).sqrt()
}

pub fn case(s: &Shape, res: &Result<(Toolpath, Vec<String>), String>) -> Value {
    let mut c = json!({"id": s.id, "name": s.name, "method": "Steered", "stock": geo(std::slice::from_ref(&s.stock)), "keep": geo(&s.keep), "unreach": []});
    let (p, warns) = match res {
        Ok(x) => x,
        Err(e) => {
            c["walks"] = json!([]);
            c["links"] = json!([]);
            c["refused"] = json!(e);
            c["notes"] = json!([format!("refused: {e}")]);
            return c;
        }
    };
    let (mut walks, mut links): (Vec<Value>, Vec<Value>) = (Vec::new(), Vec::new());
    let (mut cur, mut gap): (Vec<[f64; 2]>, Vec<Value>) = (Vec::new(), Vec::new());
    let (mut cut_len, mut link_len) = (0.0, 0.0);
    let flush = |cur: &mut Vec<[f64; 2]>, gap: &mut Vec<Value>, walks: &mut Vec<Value>, links: &mut Vec<Value>| {
        if cur.len() < 2 {
            cur.clear();
            return;
        }
        let n = cur.len() - 1;
        if !gap.is_empty() {
            links.push(json!({"to": walks.len(), "kind": "floor", "high": false, "legs": std::mem::take(gap)}));
        }
        walks.push(json!({"pts": std::mem::take(cur), "kind": "steer", "cut": vec![true; n], "loads": vec![0.0; n], "max_load": 0.0, "end": ""}));
    };
    for (i, m) in p.moves.iter().enumerate() {
        if p.role_of(i) == Some(MoveRole::Cut) {
            if cur.is_empty() {
                cur.push([m.from.x, m.from.y]);
            }
            cur.push([m.to.x, m.to.y]);
            cut_len += chord(m);
        } else {
            flush(&mut cur, &mut gap, &mut walks, &mut links);
            link_len += chord(m);
            gap.push(json!([m.from.x, m.from.y, m.from.z, m.to.x, m.to.y, m.to.z, chord(m)]));
        }
    }
    flush(&mut cur, &mut gap, &mut walks, &mut links);
    let mut notes: Vec<String> = p.notes.clone();
    notes.extend(warns.iter().cloned());
    notes.push(format!("app path: {} moves, {} walks; loads not read (0)", p.moves.len(), walks.len()));
    let (worst, limit) = (after(&notes, "worst load ").unwrap_or(0.0), after(&notes, "(limit ").unwrap_or(0.0));
    let rest = after(&notes, "rest ").unwrap_or(0.0);
    c["stats"] = json!({"passes": walks.len(), "links": links.len(), "worst": worst, "limit": limit, "rest_pct": rest, "cut_len": cut_len, "air_len": 0.0, "link_len": link_len});
    c["walks"] = json!(walks);
    c["links"] = json!(links);
    c["notes"] = json!(notes);
    c
}

