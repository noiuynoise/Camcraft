//! A steered plan's state written out as JSON for the phase-3 study (stock
//! model design): the stock, the reach, the walks, the starts, the stock the
//! arc front holds at the end, and why the start finder found nothing. Only
//! where `CAMCRAFT_STEER_DIAG_DIR` names a folder; writes files and changes
//! nothing in the plan. Ours.

use std::cell::Cell;
use std::path::PathBuf;

use serde_json::{Value, json};

use crate::geo2d::{Point2, Region};

use super::arcfront::{ArcFront, Geom};

thread_local! {
    static SEQ: Cell<usize> = const { Cell::new(0) };
}

/// The folder the plans are written to, if any.
pub(super) fn dir() -> Option<PathBuf> {
    std::env::var_os("CAMCRAFT_STEER_DIAG_DIR").filter(|v| !v.is_empty()).map(PathBuf::from)
}

pub(super) fn pt(p: Point2) -> Value {
    json!([p.x, p.y])
}

pub(super) fn pts(ps: &[Point2]) -> Value {
    Value::Array(ps.iter().map(|&p| pt(p)).collect())
}

pub(super) fn region(r: &Region) -> Value {
    Value::Array(r.loops().iter().map(|l| pts(l.points())).collect())
}

/// The front's live pieces: `["s", ax, ay, bx, by, left]` or
/// `["a", cx, cy, r, t0, t1, left]`, `left` the side the stock is on.
pub(super) fn front(f: &ArcFront) -> Value {
    Value::Array(
        f.pieces()
            .map(|p| match p.geom {
                Geom::Seg { a, b } => json!(["s", a.x, a.y, b.x, b.y, p.stock_left]),
                Geom::Arc { c, r, t0, t1 } => json!(["a", c.x, c.y, r, t0, t1, p.stock_left]),
            })
            .collect(),
    )
}

/// Write `v` as the next plan of this thread, named by `tag`; a failure is
/// printed and otherwise ignored (the study only).
pub(super) fn write(tag: &str, v: &Value) {
    let Some(d) = dir() else { return };
    let n = SEQ.with(|s| {
        let n = s.get();
        s.set(n + 1);
        n
    });
    let path = d.join(format!("plan_{n:03}_{tag}.json"));
    if let Err(e) = std::fs::create_dir_all(&d).and_then(|()| std::fs::write(&path, v.to_string())) {
        eprintln!("steer diag: could not write {}: {e}", path.display());
    }
}
