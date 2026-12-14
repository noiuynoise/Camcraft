//! One fixture through the product: create the operation, generate it as
//! the Generate button does, read the warnings and roles the document
//! keeps, and ask the post gate for the program. The result is plain data.
//! Provenance: our own test support; no vendor material consulted.

use super::fixture::Fixture;
use super::geom::P2;
use super::lower::{Lowered, OP, lower, tool_name, world_of};
use camcraft_app::cl::Toolpath;
use camcraft_app::commands::{CreateOperation, EditOperationParams, GenerateOperation};
use camcraft_app::model;
use flecs_ecs::prelude::World;

/// A block of the posted program that moves the tool.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NcMove {
    pub to: [f64; 3],
    pub rapid: bool,
    /// The modal feed there.
    pub feed: f64,
    /// An arc's centre; the flag says counter-clockwise (G3).
    pub arc: Option<(P2, bool)>,
}

/// A straight lead as the product's warning names it: which end of a walk,
/// which part, and where (any point of it will do).
#[derive(Clone, Debug, PartialEq)]
pub struct Named {
    pub onto: bool,
    pub upright: bool,
    pub at: P2,
    /// Why the arc does not fit, in the product's words.
    pub why: String,
}

#[derive(Clone, Debug)]
pub struct Made {
    pub path: Toolpath,
    /// Each verify warning: its variant and text, and whether it holds the post.
    pub warnings: Vec<(String, bool)>,
    /// The straight leads the warnings name.
    pub named: Vec<Named>,
    /// The posted program's moves, or why the post gate refused.
    pub post: Result<Vec<NcMove>, String>,
}

/// What became of a fixture.
#[derive(Clone, Debug)]
pub enum Outcome {
    /// The product has no field for it (`lower`).
    Unsupported(&'static str),
    /// The product refused it by name.
    Refused(String),
    Made(Box<Made>),
}

/// The fixture as the user would do it.
pub fn run(f: &Fixture) -> Outcome {
    run_by(f, lower)
}

/// The fixture by another lowering (`probes`).
pub fn run_by(f: &Fixture, by: impl Fn(&World, &Fixture) -> Result<Lowered, &'static str>) -> Outcome {
    let (world, mut h) = world_of(f);
    let Lowered { src, params, area } = match by(&world, f) {
        Ok(l) => l,
        Err(why) => return Outcome::Unsupported(why),
    };
    let refused = |step: &str, e: &dyn std::fmt::Display| Outcome::Refused(format!("{step}: {e}"));
    match CreateOperation::new(&world, OP, tool_name(f), src, params.clone()) {
        Ok(c) => h.execute(&world, c),
        Err(e) => return refused("create", &e),
    }
    match EditOperationParams::with_area(&world, OP, params, area) {
        Ok(c) => h.execute(&world, c),
        Err(e) => return refused("area", &e),
    }
    match GenerateOperation::new(&world, OP) {
        Ok(c) => h.execute(&world, c),
        Err(e) => return refused("generate", &e),
    }
    let op = model::find_by_name(&world, OP).expect("the operation");
    let cached = model::toolpath_of(&world, &op).expect("a cached path");
    let warnings = cached.warnings.iter().map(|w| (format!("{w:?}: {w}"), w.blocks_post())).collect();
    let post = camcraft_app::posting::post_setup_unwritten(&world).map(|p| nc_moves(&p.program, &p.line_pos));
    let named = named(&cached.warnings);
    if std::env::var("ACC_DUMP").is_ok_and(|v| v == f.id) {
        if let Ok(p) = camcraft_app::posting::post_setup_unwritten(&world) {
            let l: Vec<&str> = p.program.lines().collect();
            println!("DUMP {}\n...\n{}", l[..l.len().min(60)].join("\n"), l[l.len().saturating_sub(15)..].join("\n"));
            for (i, m) in cached.path.moves.iter().enumerate().take(40) {
                println!("DUMP mv {i} {:?} {:?} {:?} f{:?} {:?}", cached.path.role_of(i), m.kind, m.to, m.feed, m.arc.map(|a| (a.center, a.ccw)));
            }
        }
    }
    Outcome::Made(Box::new(Made { path: cached.path, warnings, named, post }))
}

/// Each straight lead that a typed warning names (DF). The product has no
/// such warning yet: the phase that adds it (P2) maps it here, one entry for
/// each place it gives. Until then every straight lead is an unnamed one.
fn named(_: &[camcraft_app::verify::Warning]) -> Vec<Named> {
    Vec::new()
}

/// The moves of `program`: the post says which line writes which position;
/// the motion word and the feed are read off the text, both modal.
fn nc_moves(program: &str, at: &[Option<[f64; 3]>]) -> Vec<NcMove> {
    let (mut rapid, mut feed) = (true, 0.0);
    let mut turn: Option<bool> = None;
    let mut last = [0.0; 3];
    let mut out = Vec::new();
    for (line, pos) in program.lines().zip(at) {
        let code = line.split('(').next().unwrap_or("");
        let mut ij = (0.0, 0.0);
        for w in code.split_whitespace() {
            let (letter, rest) = w.split_at(w.chars().next().map_or(0, char::len_utf8));
            match (letter, rest.parse::<f64>()) {
                ("G", Ok(0.0)) => (rapid, turn) = (true, None),
                ("G", Ok(1.0)) => (rapid, turn) = (false, None),
                ("G", Ok(g)) if g == 2.0 || g == 3.0 => (rapid, turn) = (false, Some(g > 2.5)),
                ("I", Ok(v)) => ij.0 = v,
                ("J", Ok(v)) => ij.1 = v,
                ("F", Ok(v)) => feed = v,
                _ => {}
            }
        }
        if let Some(to) = *pos {
            // I and J run from the start of the arc.
            let arc = turn.map(|ccw| ((last[0] + ij.0, last[1] + ij.1), ccw));
            out.push(NcMove { to, rapid, feed, arc });
            last = to;
        }
    }
    out
}
