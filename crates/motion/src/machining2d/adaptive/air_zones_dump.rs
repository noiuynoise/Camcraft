//! The zone plan of each prototype fixture dumped as JSON, in the schema
//! of the prototype's `algo.json` (cases[].fixture / stock / area / keep /
//! remove / spiral / troch / unreach / edges / moves / notes / stats), for
//! its plan-view renderer. Ours.

use serde_json::{Value, json};

use super::air_zones;
use super::air_zones_tests::{LOAD, ask_at, fixtures};
use super::lift_link::legs;
use super::zones::pieces;
use crate::geo2d::{Point2, Region};

/// Heights of the dump's moves (mm): clearance, top of stock, floor.
const CLEAR: f64 = 15.0;
const TOP: f64 = 10.0;

/// A load under this is a graze (`adaptive::BITE_LOAD`).
const CUT: f64 = super::BITE_LOAD;

fn geo(reg: &Region) -> Value {
    let Ok(ps) = pieces(reg) else { return json!([]) };
    Value::Array(
        ps.iter()
            .map(|p| {
                Value::Array(
                    p.loops()
                        .iter()
                        .map(|l| {
                            let mut pts: Vec<Value> = l.points().iter().map(|q| json!([q.x, q.y])).collect();
                            if let Some(f) = pts.first().cloned() {
                                pts.push(f);
                            }
                            Value::Array(pts)
                        })
                        .collect(),
                )
            })
            .collect(),
    )
}

fn mv(k: &str, a: (Point2, f64), b: (Point2, f64), cut: bool, tag: &str) -> Value {
    json!({"k": k, "a": [a.0.x, a.0.y, a.1], "b": [b.0.x, b.0.y, b.1], "arc": null, "tag": tag, "cut": cut})
}

/// Dump every fixture's plan to `CAMCRAFT_ZONES_JSON` (default
/// `/tmp/air-algo/zones.json`), at the load `ZONES_LOAD` (default the
/// fixtures' 0.5).
#[test]
#[ignore = "writes the zone plans as JSON for the prototype's renderer"]
fn dump_zone_plans() {
    let load = std::env::var("ZONES_LOAD").ok().and_then(|v| v.parse().ok()).unwrap_or(LOAD);
    let a = ask_at(load);
    let mut cases = Vec::new();
    let only = std::env::var("ZONES_ONLY").unwrap_or_default();
    for (name, area, stock) in fixtures() {
        if !only.is_empty() && !only.contains(&name[..1]) {
            continue;
        }
        let mut case = json!({"fixture": name, "stock": geo(&stock), "area": geo(&area)});
        let z = match air_zones(&area, &stock, &a) {
            Ok(z) => z,
            Err(e) => {
                let Ok(map) = super::zones::Map::new(&area, &stock, &a) else { continue };
                case["keep"] = geo(&map.keep);
                case["remove"] = geo(&stock.intersect(&area).unwrap_or_default());
                case["spiral"] = json!([]);
                case["troch"] = json!([]);
                case["unreach"] = json!([]);
                case["edges"] = json!([]);
                case["moves"] = json!([]);
                case["notes"] = json!([format!("refused: {e}")]);
                case["stats"] = json!({"worst": 0.0, "at": null, "cut_len": 0.0, "air_len": 0.0, "left_pct": 100.0});
                cases.push(case);
                continue;
            }
        };
        let m = &z.map;
        let mut moves = Vec::new();
        // The descent: a rapid over the spot, the helix down to the floor.
        let (s, hr) = (z.spot, a.helix_r);
        let on = |t: f64| Point2::new(s.x - hr * t.cos(), s.y - hr * t.sin());
        moves.push(mv("rapid", (on(0.0), CLEAR), (on(0.0), TOP + 1.0), false, "entry"));
        let n = 144;
        for i in 0..n {
            let (t0, t1) = (i as f64 / 48.0 * std::f64::consts::TAU, (i + 1) as f64 / 48.0 * std::f64::consts::TAU);
            let (z0, z1) = ((TOP + 1.0) * (1.0 - i as f64 / n as f64), (TOP + 1.0) * (1.0 - (i + 1) as f64 / n as f64));
            moves.push(mv("plunge", (on(t0), z0), (on(t1), z1), false, "entry"));
        }
        let (mut cut_len, mut air_len) = (0.0, 0.0);
        // Per walk: [cut, air, link] (mm).
        let mut per = Vec::with_capacity(z.walks.len());
        for (k, w) in z.walks.iter().enumerate() {
            let mut row = [0.0f64; 3];
            if let (Some(Some(ret)), Some(from)) = (z.joins.get(k), k.checked_sub(1).and_then(|j| z.walks[j].last())) {
                for l in legs(*from, ret) {
                    row[2] += (l.1.x - l.0.x).hypot(l.1.y - l.0.y);
                    moves.push(mv("feed", (l.0, l.2), (l.1, l.3), false, "link"));
                }
            }
            for (i, seg) in w.windows(2).enumerate() {
                let cut = z.marks.get(k).and_then(|mk| mk.get(i)).is_some_and(|&x| x > CUT);
                let len = (seg[1].x - seg[0].x).hypot(seg[1].y - seg[0].y);
                if cut { cut_len += len } else { air_len += len }
                row[usize::from(!cut)] += len;
                moves.push(mv("feed", (seg[0], 0.0), (seg[1], 0.0), cut, "pass"));
            }
            per.push(row);
        }
        case["walk_stats"] = json!(per);
        case["walks"] = json!(z.walks.iter().map(|w| w.iter().map(|p| [p.x, p.y]).collect::<Vec<_>>()).collect::<Vec<_>>());
        case["links"] = json!(z.walks.iter().enumerate().map(|(k, _)| match (z.joins.get(k), k.checked_sub(1).and_then(|j| z.walks[j].last())) {
            (Some(Some(ret)), Some(from)) => legs(*from, ret).iter().flat_map(|l| [[l.0.x, l.0.y], [l.1.x, l.1.y]]).collect::<Vec<_>>(),
            _ => Vec::new(),
        }).collect::<Vec<_>>());
        case["left"] = json!(z.left.iter().map(|p| [p.x, p.y]).collect::<Vec<_>>());
        if let Some(&e) = z.walks.last().and_then(|w| w.last()) {
            moves.push(mv("rapid", (e, 0.0), (e, CLEAR), false, "exit"));
        }
        let edges: Vec<Value> = m
            .edges(&stock)
            .unwrap_or_default()
            .iter()
            .map(|e| {
                let segs = |v: &[[Point2; 2]]| Value::Array(v.iter().map(|s| json!([[s[0].x, s[0].y], [s[1].x, s[1].y]])).collect());
                json!({"zone": if e.troch { "trochoidal" } else { "spiral" }, "wall": segs(&e.wall), "open": segs(&e.open), "bridge": segs(&e.bridge)})
            })
            .collect();
        case["keep"] = geo(&m.keep);
        let remove = stock.intersect(&area).unwrap_or_default();
        case["remove"] = geo(&remove);
        case["spiral"] = Value::Array(m.spiral.iter().map(geo).collect());
        case["troch"] = Value::Array(m.troch.iter().map(geo).collect());
        case["unreach"] = geo(&remove.difference(&m.reach).map(|u| u.without_slivers(1e-3)).unwrap_or_default());
        case["edges"] = Value::Array(edges);
        case["moves"] = Value::Array(moves);
        case["notes"] = json!(z.notes);
        case["passes"] = json!(z.walks.len());
        case["stats"] = json!({
            "worst": z.worst.0, "at": [z.worst.1.x, z.worst.1.y], "cut_len": cut_len, "air_len": air_len,
            "left_pct": z.rest * 100.0, "lift_len": z.travel.lift, "air_share": z.air_share(),
        });
        cases.push(case);
    }
    let out = std::env::var("CAMCRAFT_ZONES_JSON").unwrap_or_else(|_| "/tmp/air-algo/zones.json".into());
    let doc = json!({"cases": cases, "tool_r": a.r, "top_z": TOP, "load": load, "subtitle": format!("CamCraft zone plan (adaptive::zones), load {load:.3}, read on the planner stock")});
    if let Err(e) = std::fs::write(&out, doc.to_string()) {
        panic!("write {out}: {e}");
    }
}
