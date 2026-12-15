//! Dump of the app-path Steered plans of ACC-2, S, T and Q as viewer case
//! JSON (`docs/handoff/adaptive-2d/tools/viewer/build.py`), to set beside the
//! planner-test dumps. `#[ignore]`: it writes files.
//!
//! Run in release (the name filter is needed: the acceptance module's own
//! tests are compiled in too):
//!   VIEWER_OUT=/workspace/viewer-data cargo test --release --locked -p
//!   camcraft-app --test steered_viewer_dump -- --ignored --nocapture dump
//! `VIEWER_OUT` is the PARENT dir: the files go to `$VIEWER_OUT/app-r0/` (no
//! minimum radius) and `$VIEWER_OUT/app-r2/` (2 mm), one `<id>.json` each
//! (`acc-2`, `s`, `t`, `q`) holding `{"cases": [case], "tool_r": 5}`.
//!
//! What a case holds, and where it comes from:
//! - walks: each run of `MoveRole::Cut` moves is one walk; every segment is
//!   marked cut. `loads` are NOT read: they are 0 for each segment (the app
//!   path keeps no per-move load), so the viewer's load colouring is flat.
//! - links: the moves between two walks (FloorLink, AwayLink, Descent,
//!   rapids, leads) as 3D legs `[x0,y0,z0,x1,y1,z1,len]`, filed before the
//!   next walk. Moves after the last walk (the retract) are not drawn.
//! - stats: `cut_len` and `link_len` are summed from the toolpath (3D chord;
//!   link = every non-Cut move between walks); `air_len` is 0 (the walks are
//!   Cut moves only). `worst`, `limit` and `rest_pct` are read from the plan
//!   notes only when a note carries "worst load X (limit Y)" or "rest P %",
//!   else 0. The path's own notes and warnings go in `notes`.
//! - stock / keep: the synthetic polygons of the shapes (keep = the part
//!   inside the stock), not read back from the world.
//! - a refused case is `{"refused": text}` with the same stock/keep.
//!
//! One Z level: top 5, bottom 0, step 5. Tool d 10 (EM-1000-4FL).
//! Provenance: our own synthetic fixtures; no user part, no vendor material.

mod acceptance;

use acceptance::fixture::{Asks, Fixture, acc2};
use acceptance::geom::{P2, prism, rect};
use acceptance::lower::{Lowered, OP, PART, lower, tool_name, world_of};
use acceptance::run::Outcome;
use camcraft_app::cl::{MoveRole, Toolpath};
use camcraft_app::commands::{AddTool, CreateOperation, CreateSetup, EditOperationParams, GenerateOperation, History, ImportModel, SetStock, SetStockSourceOnly};
use camcraft_app::machining2d::AdaptiveMethod;
use camcraft_app::model;
use camcraft_app::schema::Location;
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;
use camcraft_app::world::new_world;
use flecs_ecs::prelude::World;
use serde_json::{Value, json};

#[allow(dead_code, unused_imports)]
use acceptance::check::Check::{self, *};

#[allow(dead_code)]
const CLEARS: &[Check] = &[PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const LOAD: &[Check] = CLEARS;
#[allow(dead_code)]
const AIR: &[Check] = CLEARS;
#[allow(dead_code)]
const POSTS: &[Check] = CLEARS;
#[allow(dead_code)]
const LINKS: &[Check] = &[LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const LEADS: &[Check] = &[LeadIn, LeadOut, LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const RADIUS: &[Check] = &[MinRadius, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const FEEDS: &[Check] = &[Feeds, LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const NONE: Asks = Asks { lead_in: None, lead_out: None, rise_in: None, rise_out: None, min_radius: None, link_feed: None };
#[allow(dead_code)]
const ARCS: Asks = Asks { lead_in: Some(3.0), lead_out: Some(3.0), rise_in: Some(1.0), rise_out: Some(1.0), ..NONE };
#[allow(dead_code)]
const BOTH: Asks = Asks { min_radius: Some(2.0), lead_in: Some(1.8), lead_out: Some(1.8), ..ARCS };
#[allow(dead_code)]
const FAST: Asks = Asks { link_feed: Some(3000.0), ..NONE };
#[allow(dead_code)]
const ALL: Asks = Asks { link_feed: FAST.link_feed, ..BOTH };

type Poly = Vec<P2>;

/// One shape: its fixture, an optional stock mesh outline (a U stock), and the
/// stock / keep polygons the viewer draws.
struct Shape {
    id: &'static str,
    name: &'static str,
    fixture: Fixture,
    /// The stock's own mesh outline, where it is not the setup box.
    stock_mesh: Option<Poly>,
    stock: Poly,
    keep: Vec<Poly>,
}

fn base(f: Fixture, r: Option<f64>) -> Fixture {
    Fixture { top: 5.0, bottom: 0.0, stepdown: 5.0, method: AdaptiveMethod::Steered, asks: Asks { min_radius: r, ..Default::default() }, ..f }
}

fn shapes(r: Option<f64>) -> Vec<Shape> {
    let hept = acc2();
    let hept_wall = hept.part.wall.clone();
    let acc = Shape { id: "ACC-2", name: "Seven-sided part in a square block", stock: rect(-44.0, -44.0, 44.0, 44.0), keep: vec![hept_wall], stock_mesh: None, fixture: base(hept, r) };

    let boss = rect(-15.0, -22.0, 15.0, 0.0);
    let mut sf = acc2();
    sf.part.wall = boss.clone();
    sf.stock = ((-35.0, -35.0), (35.0, 35.0));
    let u: Poly = vec![(-35.0, -35.0), (35.0, -35.0), (35.0, 35.0), (12.0, 35.0), (12.0, 12.0), (-12.0, 12.0), (-12.0, 35.0), (-35.0, 35.0)];
    let s = Shape { id: "S", name: "concave (U) stock round a boss", fixture: base(sf, r), stock_mesh: Some(u.clone()), stock: u, keep: vec![boss] };

    let diamond: Poly = vec![(35.0, 0.0), (15.0, 20.0), (-5.0, 0.0), (15.0, -20.0)];
    let mut tf = acc2();
    tf.part.wall = diamond.clone();
    tf.stock = ((-35.0, -35.0), (35.0, 35.0));
    let t = Shape { id: "T", name: "diamond touching +X stock edge at a point", fixture: base(tf, r), stock_mesh: None, stock: rect(-35.0, -35.0, 35.0, 35.0), keep: vec![diamond] };

    // Q: a slab larger than the stock with a through channel (14 wide) that
    // runs past both stock ends; the channel (the hole, Inside) is machined.
    let mut qf = acc2();
    qf.part.wall = rect(-90.0, -30.0, 90.0, 30.0);
    qf.part.hole = Some(rect(-80.0, -7.0, 80.0, 7.0)); // ends 20 mm past the stock, so a start clears it
    qf.picks = vec![acceptance::fixture::LoopPick { at: acceptance::fixture::Loop::Hole, side: acceptance::fixture::MachiningSide::Inside }];
    qf.helix_radius = 1.0;
    qf.stock = ((-60.0, -25.0), (60.0, 25.0));
    let q = Shape {
        id: "Q",
        name: "long 14 wide channel, open at both ends",
        fixture: base(qf, r),
        stock_mesh: None,
        stock: rect(-60.0, -25.0, 60.0, 25.0),
        keep: vec![rect(-60.0, -25.0, 60.0, -7.0), rect(-60.0, 7.0, 60.0, 25.0)],
    };
    vec![acc, s, t, q]
}

/// The world of a shape: the setup box, or the U stock as its own mesh.
fn world_for(s: &Shape) -> (World, History) {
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
fn generate(s: &Shape) -> Result<(Toolpath, Vec<String>), String> {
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
fn after(notes: &[String], key: &str) -> Option<f64> {
    notes.iter().find_map(|n| {
        let rest = &n[n.find(key)? + key.len()..];
        let end = rest.find(|c: char| !(c.is_ascii_digit() || c == '.')).unwrap_or(rest.len());
        rest[..end].parse().ok()
    })
}

fn chord(m: &camcraft_app::cl::Move) -> f64 {
    ((m.to.x - m.from.x).powi(2) + (m.to.y - m.from.y).powi(2) + (m.to.z - m.from.z).powi(2)).sqrt()
}

fn case(s: &Shape, res: &Result<(Toolpath, Vec<String>), String>) -> Value {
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

#[test]
#[ignore = "writes the viewer dumps under $VIEWER_OUT"]
fn dump_app_steered_plans() {
    let Ok(out) = std::env::var("VIEWER_OUT") else { panic!("set VIEWER_OUT to the parent dir of app-r0 and app-r2") };
    for (dir, r) in [("app-r0", None), ("app-r2", Some(2.0))] {
        let d = std::path::Path::new(&out).join(dir);
        std::fs::create_dir_all(&d).expect("out dir");
        for s in shapes(r) {
            let res = generate(&s);
            let c = case(&s, &res);
            match &res {
                Ok((p, _)) => println!("{dir} {}: moves {}, cut {:.1} mm, link {:.1} mm, walks {}", s.id, p.moves.len(), c["stats"]["cut_len"].as_f64().unwrap_or(0.0), c["stats"]["link_len"].as_f64().unwrap_or(0.0), c["walks"].as_array().map_or(0, Vec::len)),
                Err(e) => println!("{dir} {}: REFUSED {e}", s.id),
            }
            let doc = json!({"cases": [c], "tool_r": 5.0});
            let name = format!("{}.json", s.id.to_lowercase());
            std::fs::write(d.join(name), serde_json::to_string(&doc).expect("json")).expect("write");
        }
    }
}

// `Outcome` is part of the acceptance module's surface; keep the import used.
#[allow(dead_code)]
fn _outcome(_: Outcome) {}
