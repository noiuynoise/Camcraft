//! The zone plan of each prototype fixture dumped as JSON, in the schema
//! of the prototype's `algo.json` (cases[].fixture / stock / area / keep /
//! remove / spiral / troch / unreach / edges / moves / notes / stats), for
//! its plan-view renderer. Ours.

use serde_json::{Value, json};

use super::air_zones;
use super::air_zones_fixtures::{sheet_fixtures, walk_kinds};
use super::air_zones_tests::{LOAD, ask_at, fixtures, rect};
use super::lift_link::legs;
use super::raster::Raster;
use super::zones::{Ask, Loops, Map, pieces};
use super::{BITE_LOAD, GRID_PER_D, boundary_dist};
use crate::adaptive_tune::AdaptiveTune;
use crate::geo2d::{Point2, Region};

/// Heights of the dump's moves (mm): clearance, top of stock, floor.
const CLEAR: f64 = 15.0;
const TOP: f64 = 10.0;

/// A load under this is a graze (`adaptive::BITE_LOAD`).
const CUT: f64 = super::BITE_LOAD;

fn geo(reg: &Region) -> Value {
    let Ok(ps) = pieces(reg) else {
        // The raw loops where the region has no pieces (a refused map's).
        return json!([reg.loops().iter().map(|l| l.points().iter().map(|q| [q.x, q.y]).collect::<Vec<_>>()).collect::<Vec<_>>()]);
    };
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

fn len(a: Point2, b: Point2) -> f64 {
    (b.x - a.x).hypot(b.y - a.y)
}

fn segs(v: &[[Point2; 2]]) -> Value {
    json!(v.iter().map(|s| [[s[0].x, s[0].y], [s[1].x, s[1].y]]).collect::<Vec<_>>())
}

fn edges_json(m: &Map, stock: &Region) -> Value {
    Value::Array(m.edges(stock).unwrap_or_default().iter().map(|e| json!({"troch": e.troch, "wall": segs(&e.wall), "open": segs(&e.open), "bridge": segs(&e.bridge)})).collect())
}

/// The map's layers of a (refused or planned) case.
fn map_json(case: &mut Value, m: &Map, stock: &Region, remove: &Region) {
    case["keep"] = geo(&m.keep);
    case["spiral"] = Value::Array(m.spiral.iter().map(geo).collect());
    case["troch"] = Value::Array(m.troch.iter().map(geo).collect());
    case["unreach"] = geo(&remove.difference(&m.reach).map(|u| u.without_slivers(1e-3)).unwrap_or_default());
    case["edges"] = edges_json(m, stock);
}

/// Dump the plan of each plot fixture (`air_zones_fixtures`) as the plot
/// sheet's JSON, for `tools/zone-plots`: each walk with its kind (spiral
/// pass, Trochoidal lane loop, neck clearing pass) and cut flags, each
/// floor link's legs read on a replay stock, the stats. `SHEET_ONLY`
/// (ids, comma separated) picks fixtures, `SHEET_JSON` the output (default
/// `/tmp/zone-plots/sheet.json`), `SHEET_MIN_RADIUS` a minimum cutting
/// radius (mm). A refused fixture is dumped with its
/// reason; some take minutes to refuse (R, J, K, O).
#[test]
#[ignore = "writes the plot sheet's JSON (tools/zone-plots)"]
fn dump_sheet_plans() {
    let only = std::env::var("SHEET_ONLY").unwrap_or_default();
    let rho = std::env::var("SHEET_MIN_RADIUS").ok().and_then(|v| v.parse::<f64>().ok());
    let mut cases = Vec::new();
    let acc = acc().into_iter().map(|(id, area, stock, load, _)| super::air_zones_fixtures::Fixture { name: id.clone(), id, area, stock, load });
    for f in sheet_fixtures().into_iter().chain(acc) {
        if !only.is_empty() && !only.split(',').any(|o| o == f.id) {
            continue;
        }
        let (id, area, stock) = (&f.id, &f.area, &f.stock);
        let a = Ask { loops: f.troch().then_some(Loops { width: None }), tune: AdaptiveTune { min_radius: rho, ..AdaptiveTune::NONE }, ..ask_at(f.load) };
        let t0 = std::time::Instant::now();
        let mut case = json!({"id": id, "name": f.name, "load": f.load, "method": if a.loops.is_some() { "Trochoidal" } else { "Spiral" }, "stock": geo(stock), "area": geo(area)});
        let remove = stock.intersect(area).unwrap_or_default();
        case["remove"] = geo(&remove);
        let res = air_zones(area, stock, &a);
        let secs = t0.elapsed().as_secs_f64();
        let z = match res {
            Ok(z) => z,
            Err(e) => {
                match Map::new(area, stock, &a) {
                    Ok(map) => map_json(&mut case, &map, stock, &remove),
                    Err(me) => {
                        case["keep"] = geo(&stock.difference(area).unwrap_or_default());
                        case["map_err"] = json!(me.to_string());
                    }
                }
                case["refused"] = json!(e);
                case["secs"] = json!(secs);
                println!("{id}: refused: {e} [{secs:.1}s]");
                cases.push(case);
                continue;
            }
        };
        let m = &z.map;
        let kinds = walk_kinds(&z);
        // A replay stock, as air_zones_with builds it, to read the link legs.
        let r = a.r;
        let dd = 2.0 * r;
        let (Some((lo, hi)), Some((rlo, rhi))) = (m.legal.bounds(), m.reach.bounds()) else { panic!("bounds") };
        let pad = (rlo.x - lo.x).max(rlo.y - lo.y).max(hi.x - rhi.x).max(hi.y - rhi.y).max(0.0) + 2.0 * r;
        let Ok(mut ras) = Raster::from_region(&m.reach, dd / GRID_PER_D, pad) else { panic!("raster") };
        let mm = pad + 2.0 * r;
        ras.open_air(&rect(rlo.x - mm, rlo.y - mm, rhi.x + mm, rhi.y + mm).difference(stock).unwrap_or_default());
        let rim = crate::quality::rim_for(dd, ras.h);
        let step = r / 10.0;
        let bite = crate::load::deg_at_rim(BITE_LOAD, dd, rim);
        let ae = |deg: f64| crate::load::load_at_rim(deg, dd, rim);
        let (mut walks_j, mut links_j) = (Vec::new(), Vec::new());
        let (mut cut_len, mut air_len, mut link_len) = (0.0, 0.0, 0.0);
        let (mut min_keep, mut min_keep_at) = (f64::INFINITY, [0.0, 0.0]);
        for (k, w) in z.walks.iter().enumerate() {
            if let (Some(Some(ret)), Some(from)) = (z.joins.get(k), k.checked_sub(1).and_then(|j| z.walks[j].last())) {
                let lg = legs(*from, ret);
                let pts: Vec<Point2> = std::iter::once(lg[0].0).chain(lg.iter().map(|l| l.1)).collect();
                let mk = ras.clone().walk_marks(&pts, (r, rim, step));
                let (mut lmax, mut lcut) = (0.0f64, 0.0);
                for (i, l) in lg.iter().enumerate() {
                    let ld = mk.get(i).copied().unwrap_or(0.0);
                    lmax = lmax.max(ld);
                    if ld > bite {
                        lcut += len(l.0, l.1);
                    }
                    link_len += len(l.0, l.1);
                }
                let legs_j: Vec<_> = lg.iter().enumerate().map(|(i, l)| [l.0.x, l.0.y, l.2, l.1.x, l.1.y, l.3, ae(mk.get(i).copied().unwrap_or(0.0))]).collect();
                links_j.push(json!({"to": k, "legs": legs_j, "max_load": ae(lmax), "max_deg": lmax, "cut_len": lcut, "high": ret.high, "lift": ret.lift}));
            }
            let mk = ras.walk_marks(w, (r, rim, step));
            let (mut cut, mut wmax) = (Vec::new(), 0.0f64);
            let seg: Vec<f64> = mk.iter().map(|l| ae(*l)).collect();
            for (s, ld) in w.windows(2).zip(mk.iter()) {
                cut.push(*ld > bite);
                wmax = wmax.max(*ld);
                if *ld > bite { cut_len += len(s[0], s[1]) } else { air_len += len(s[0], s[1]) }
            }
            for &p in w {
                let dk = if m.keep.contains(p) { -boundary_dist(&m.keep, p) } else { boundary_dist(&m.keep, p) };
                if dk < min_keep {
                    (min_keep, min_keep_at) = (dk, [p.x, p.y]);
                }
            }
            walks_j.push(json!({"pts": w.iter().map(|p| [p.x, p.y]).collect::<Vec<_>>(), "kind": kinds[k], "cut": cut, "loads": seg, "max_load": ae(wmax)}));
        }
        map_json(&mut case, m, stock, &remove);
        case["walks"] = Value::Array(walks_j);
        case["links"] = Value::Array(links_j);
        case["spot"] = json!([z.spot.x, z.spot.y]);
        case["helix_r"] = json!(a.helix_r);
        case["left"] = json!(z.left.iter().map(|p| [p.x, p.y]).collect::<Vec<_>>());
        case["notes"] = json!(z.notes);
        case["secs"] = json!(secs);
        let short_passes = z.walks.iter().filter(|w| w.windows(2).map(|s| len(s[0], s[1])).sum::<f64>() < 20.0).count();
        let links_all = case["links"].as_array().map_or(0, |v| v.len());
        let links_over = case["links"].as_array().into_iter().flatten().filter(|l| l["high"].as_bool() == Some(true)).count();
        let (mut under_half, mut at_target, mut cut_ld) = (0.0, 0.0, 0.0);
        for w in case["walks"].as_array().into_iter().flatten() {
            let (Some(p), Some(l)) = (w["pts"].as_array(), w["loads"].as_array()) else { continue };
            for (i, ld) in l.iter().enumerate() {
                let (Some(ld), Some(a), Some(b)) = (ld.as_f64(), p.get(i), p.get(i + 1)) else { continue };
                if ld <= BITE_LOAD { continue }
                let d = (b[0].as_f64().unwrap_or(0.0) - a[0].as_f64().unwrap_or(0.0)).hypot(b[1].as_f64().unwrap_or(0.0) - a[1].as_f64().unwrap_or(0.0));
                cut_ld += d;
                if ld < 0.5 * crate::load::DEFAULT_OPTIMAL_LOAD { under_half += d }
                if ld >= 0.9 * crate::load::DEFAULT_OPTIMAL_LOAD { at_target += d }
            }
        }
        case["stats"] = json!({
            "short_passes": short_passes, "links_over": links_over, "links_floor": links_all - links_over,
            "share_under_half_old": 100.0 * under_half / cut_ld.max(1e-9), "share_ge_09_old": 100.0 * at_target / cut_ld.max(1e-9),
            "passes": z.walks.len(), "links": z.joins.iter().skip(1).filter(|j| j.is_some()).count(), "hops": z.hops(),
            "rest_pct": z.rest * 100.0, "worst": z.worst.0, "worst_at": [z.worst.1.x, z.worst.1.y], "limit": a.limit,
            "cut_len": cut_len, "air_len": air_len, "link_len": link_len, "air_share": z.air_share(),
            "crossings": super::guard::crossing_pairs(&z.walks), "off_legal": super::air_zones_tests::off_legal(&z), "min_keep": min_keep, "min_keep_at": min_keep_at,
            "replay_left_cells": ras.standing(), "travel_cut": z.travel.cut, "travel_air": z.travel.air, "travel_lift": z.travel.lift, "cell": ras.h,
        });
        println!("{id}: {} passes rest {:.2}% worst {:.3} [{secs:.1}s]", z.walks.len(), z.rest * 100.0, z.worst.0);
        cases.push(case);
    }
    let out = std::env::var("SHEET_JSON").unwrap_or_else(|_| "/tmp/zone-plots/sheet.json".into());
    let doc = json!({"cases": cases, "tool_r": 5.0});
    if let Some(dir) = std::path::Path::new(&out).parent() {
        let _ = std::fs::create_dir_all(dir);
    }
    if let Err(e) = std::fs::write(&out, doc.to_string()) {
        panic!("write {out}: {e}");
    }
}

fn poly(p: &[(f64, f64)]) -> Region {
    super::air_zones_tests::poly(p)
}
use crate::load::DEFAULT_OPTIMAL_LOAD;
pub(super) fn acc() -> Vec<(String, Region, Region, f64, bool)> {
    let hept = poly(&[(30.0, 0.0), (18.0, 26.0), (-10.0, 30.0), (-30.0, 12.0), (-28.0, -16.0), (-6.0, -30.0), (20.0, -24.0)]);
    let ell = poly(&[(-30.0, -30.0), (30.0, -30.0), (30.0, -5.0), (-5.0, -5.0), (-5.0, 30.0), (-30.0, 30.0)]);
    let big = rect(-60.0, -60.0, 60.0, 60.0);
    let mut out = Vec::new();
    for (id, part, h) in [("ACC-2", &hept, 44.0), ("ACC-3b/2", &hept, 32.0), ("ACC-3b/3", &hept, 33.0), ("ACC-4", &ell, 44.0)] {
        let Ok(a) = big.difference(part) else { panic!("area") };
        out.push((id.to_string(), a, rect(-h, -h, h, h), DEFAULT_OPTIMAL_LOAD, false));
    }
    let mut w = vec![(-45.0, 35.0), (-45.0, -35.0), (-20.0, -35.0)];
    for k in 0..=24 {
        let a = (180.0 - 90.0 * k as f64 / 24.0f64).to_radians();
        w.push((-8.0 + 12.0 * a.cos(), 12.0 * a.sin()));
    }
    for k in 0..=48 {
        let a = (180.0 + 180.0 * k as f64 / 48.0f64).to_radians();
        w.push((20.0 + 8.0 * a.cos(), 12.0 + 8.0 * a.sin()));
    }
    w.extend([(45.0, 12.0), (45.0, 35.0)]);
    let Ok(a) = big.difference(&poly(&w)) else { panic!("area") };
    let Ok(a) = a.intersect(&rect(-44.0, -60.0, 60.0, 30.0)) else { panic!("area") };
    out.push(("ACC-5".into(), a, rect(-45.0, -35.0, 45.0, 35.0), DEFAULT_OPTIMAL_LOAD, false));
    // A closed pocket: stock all round the area, so the tool must enter by a helix.
    out.push(("POCKET".into(), rect(-15.0, -15.0, 15.0, 15.0), rect(-30.0, -30.0, 30.0, 30.0), DEFAULT_OPTIMAL_LOAD, false));
    out
}
