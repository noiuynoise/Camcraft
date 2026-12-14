//! The leads of each plot fixture as JSON for the before/after sheet: the
//! walks, the leads' arcs, the vertical arcs' runs, the returns, and the
//! misses, with the planned walks. Ours.

use serde_json::{Value, json};

use super::air_zones::air_zones;
use super::leads::{End, LeadAsk, LeadSpec, led};
use super::leads_tests::{fixtures, fresh, plan_of};
use super::lift_link::{Return, legs};
use super::zones::{Ask, LeadArc, Loops};
use crate::geo2d::{Point2, Region};

fn pts(p: &[Point2]) -> Value {
    json!(p.iter().map(|q| [q.x, q.y]).collect::<Vec<_>>())
}

fn loops(r: &Region) -> Value {
    json!(r.loops().iter().map(|l| pts(l.points())).collect::<Vec<_>>())
}

fn route(from: Option<&Point2>, ret: Option<&Option<Return>>) -> Value {
    let (Some(from), Some(Some(ret))) = (from, ret) else { return json!([]) };
    json!(legs(*from, ret).iter().map(|l| [l.0.x, l.0.y, l.1.x, l.1.y]).collect::<Vec<_>>())
}

/// Write the leads of the fixtures `LEADS_ONLY` (ids, comma separated) at
/// the radii 1 and 3 mm to `LEADS_JSON`.
#[test]
#[ignore = "writes the JSON of the arc-lead sheet"]
fn dump_leads() {
    let only = std::env::var("LEADS_ONLY").unwrap_or_default();
    let Ok(out) = std::env::var("LEADS_JSON") else { panic!("LEADS_JSON names the file") };
    let jobs: Vec<_> = fixtures().into_iter().filter(|f| only.is_empty() || only.split(',').any(|o| o == f.0)).collect();
    let cases: Vec<Value> = std::thread::scope(|s| {
        let hands: Vec<_> = jobs
            .iter()
            .map(|(id, area, stock, load, troch)| {
                s.spawn(move || {
                    let a = Ask { loops: troch.then_some(Loops { width: None }), ..super::air_zones_tests::ask_at(*load) };
                    let Ok(z) = air_zones(area, stock, &a) else { return Vec::new() };
                    let ras = fresh(&z, stock, a.r);
                    let one = |radius: f64| {
                        let spec = LeadSpec { arc: Some(LeadArc { radius, sweep: std::f64::consts::FRAC_PI_2 }), rise: 1.0 };
                        let l = led(&plan_of(&z, stock, &a, &ras, true), &LeadAsk { on: Some(spec), off: Some(spec) });
                        let end = |e: &End, on: bool| json!({"arc": e.arc.as_ref().map(|a| pts(&a.fan)), "free": e.arc.as_ref().map(|a| [a.free(on).x, a.free(on).y]), "rise": e.rise.as_ref().map(|r| pts(&r.points(r.radius).iter().map(|p| p.0).collect::<Vec<_>>()))});
                        let off = |k: usize| l.ends[k].off.arc.as_ref().map(|a| a.free(false)).or(l.walks[k].last().copied());
                        json!({
                            "id": id, "r": radius, "area": loops(area), "stock": loops(stock), "legal": loops(&z.map.legal),
                            "planned": z.walks.iter().map(|w| pts(w)).collect::<Vec<_>>(),
                            "planned_links": (0..z.walks.len()).map(|k| route(k.checked_sub(1).and_then(|j| z.walks[j].last()), z.joins.get(k))).collect::<Vec<_>>(),
                            "walks": l.walks.iter().map(|w| pts(w)).collect::<Vec<_>>(),
                            "links": (0..l.walks.len()).map(|k| route(k.checked_sub(1).and_then(off).as_ref(), l.joins.get(k))).collect::<Vec<_>>(),
                            "ends": l.ends.iter().map(|e| json!({"on": end(&e.on, true), "off": end(&e.off, false)})).collect::<Vec<_>>(),
                            "missed": l.missed.iter().map(|m| json!({"walk": m.walk, "on": m.onto, "at": [m.at.x, m.at.y], "why": format!("{:?}", m.why)})).collect::<Vec<_>>(),
                        })
                    };
                    vec![one(1.0), one(3.0)]
                })
            })
            .collect();
        hands.into_iter().flat_map(|h| h.join().unwrap_or_else(|_| panic!("a fixture panicked"))).collect()
    });
    assert!(!cases.is_empty(), "no fixture was planned");
    if let Some(dir) = std::path::Path::new(&out).parent() {
        let _ = std::fs::create_dir_all(dir);
    }
    if let Err(e) = std::fs::write(&out, json!({"cases": cases}).to_string()) {
        panic!("write {out}: {e}");
    }
}
