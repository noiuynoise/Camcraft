//! Phase 1 picture data: each test part's schedule, keep-outs, areas and
//! the stock each fine level receives after the passes below it (cut here by
//! the ring stand-in, not the real planner), dumped as JSON for
//! `tools/adaptive3d-plots/render_phase1.py`. Ours.
//!
//! `ADAPTIVE3D_PLOT_JSON=/tmp/a3d/phase1.json cargo test -p camcraft-motion
//! --lib adaptive3d::plots -- --ignored`

use serde_json::{json, Value};

use super::fake::rings;
use super::fixtures::{block, mushroom, pyramid, stock_for, wedge};
use super::levels::schedule;
use super::region::{area_at, keep_out, stock_with_part};
use super::stock::{band_worth_cutting, cleared};
use crate::geo2d::Region;
use crate::geometry::Triangle;
use crate::machining2d::GenError;

const R: f64 = 3.0;

pub(super) fn loops(r: &Region) -> Value {
    Value::Array(r.loops().iter().map(|l| Value::Array(l.points().iter().map(|p| json!([p.x, p.y])).collect())).collect())
}

pub(super) fn mesh(part: &[Triangle]) -> Value {
    Value::Array(part.iter().map(|t| json!([[t.a.x, t.a.y, t.a.z], [t.b.x, t.b.y, t.b.z], [t.c.x, t.c.y, t.c.z]])).collect())
}

fn case(name: &str, part: &[Triangle], top: f64, coarse: f64, fine: f64) -> Result<Value, GenError> {
    let bodies: [&[Triangle]; 1] = [part];
    let stock = stock_for(part);
    let mut passes = Vec::new();
    let mut below = Region::empty();
    for p in schedule(top, 0.0, coarse, fine)? {
        if !p.fine {
            below = Region::empty();
        }
        let keep = keep_out(&bodies, p.z, 0.0)?;
        let area = area_at(&stock, &keep)?;
        let given = stock_with_part(&if below.is_empty() { stock.clone() } else { stock.difference(&below)? }, &keep)?;
        let worth = !p.fine || band_worth_cutting(&area, &given, R, 0.0)?;
        let swept = if worth { cleared(&rings(&area, &given, p.z, R, 0.0, top + 5.0, None)?, p.z, R)? } else { Region::empty() };
        let section = crate::geometry::slice::material_above(part, p.z).unwrap_or_else(|_| Region::empty());
        passes.push(json!({
            "section": loops(&section),
            "z": p.z, "slab_top": p.slab_top, "fine": p.fine, "skipped": !worth,
            "keep": loops(&keep), "area": loops(&area), "stock": loops(&given),
            "below": loops(&below), "swept": loops(&swept),
        }));
        below = if below.is_empty() { swept } else { below.union(&swept)? };
    }
    Ok(json!({
        "name": name, "top": top, "bottom": 0.0, "coarse": coarse, "fine": fine, "r": R,
        "stock": loops(&stock), "mesh": mesh(part), "passes": passes,
    }))
}

#[test]
#[ignore = "picture data: set ADAPTIVE3D_PLOT_JSON"]
fn dump_phase1() {
    let Ok(out) = std::env::var("ADAPTIVE3D_PLOT_JSON") else { return };
    let cases: Vec<Value> = [
        ("wedge", wedge(), 20.0, 10.0, 2.5),
        ("pyramid", pyramid(), 28.0, 10.0, 2.5),
        ("mushroom", mushroom(), 22.0, 10.0, 2.5),
        ("block", block(), 20.0, 10.0, 2.5),
    ]
    .into_iter()
    .map(|(n, part, top, c, f)| match case(n, &part, top, c, f) {
        Ok(v) => v,
        Err(e) => panic!("{n}: {e}"),
    })
    .collect();
    if let Err(e) = std::fs::write(&out, json!({ "cases": cases }).to_string()) {
        panic!("{out}: {e}");
    }
}
