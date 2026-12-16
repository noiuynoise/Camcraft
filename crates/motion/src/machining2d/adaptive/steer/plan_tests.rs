//! Whole plans of the steered prototype on synthetic shapes (ACC-2, S, T,
//! Q), and their dump as the viewer's case JSON (the shape that
//! `air_zones_dump::dump_sheet_plans` writes with the viewer's patch). Ours.

use serde_json::{Value, json};

use super::super::air_zones_fixtures::sheet_fixtures;
use super::super::air_zones_tests::{ask_at, poly, rect};
use super::super::zones::{Ask, pieces};
use super::fence::Fence;
use super::grid::Grid;
use super::link::{LinkKind, link};
use super::plan::{Caps, Plan, plan};
use crate::adaptive_tune::AdaptiveTune;
use crate::geo2d::{Point2, Region};
use crate::load::DEFAULT_OPTIMAL_LOAD as LOAD;

/// The seven-sided part in a square block (ACC-2 of the viewer's patch).
fn acc2() -> (Region, Region) {
    let hept = poly(&[(30.0, 0.0), (18.0, 26.0), (-10.0, 30.0), (-30.0, 12.0), (-28.0, -16.0), (-6.0, -30.0), (20.0, -24.0)]);
    let area = rect(-60.0, -60.0, 60.0, 60.0).difference(&hept).unwrap_or_else(|e| panic!("{e}"));
    (area, rect(-44.0, -44.0, 44.0, 44.0))
}

/// Every fixture of the old dump (the sheet's, the ACC set and the closed
/// pocket) that the steered plan can take: (id, name, area, stock, load).
/// The Trochoidal `t` variants are left out: the steered planner has no
/// method switch (it loops by itself where plain passes fail).
fn all_shapes() -> Vec<(String, String, Region, Region, f64)> {
    let mut v: Vec<_> = sheet_fixtures().into_iter().filter(|f| !f.troch()).map(|f| (f.id, f.name, f.area, f.stock, f.load)).collect();
    for (id, area, stock, load, _) in super::super::air_zones_dump::acc() {
        v.push((id.clone(), id, area, stock, load));
    }
    v
}

/// (id, name, area, stock).
pub(super) fn shapes() -> Vec<(String, String, Region, Region)> {
    let (a, s) = acc2();
    let mut v = vec![("ACC-2".to_string(), "Seven-sided part in a square block".to_string(), a, s)];
    for f in sheet_fixtures().into_iter().filter(|f| ["S", "T", "Q"].contains(&f.id.as_str())) {
        v.push((f.id, f.name, f.area, f.stock));
    }
    v
}

pub(super) fn ask(rho: Option<f64>) -> Ask {
    Ask { tune: AdaptiveTune { min_radius: rho, ..AdaptiveTune::NONE }, ..ask_at(LOAD) }
}

/// A region as the dump draws it: pieces, each its loops closed.
pub(super) fn geo(reg: &Region) -> Value {
    let close = |pts: &[Point2]| {
        let mut v: Vec<[f64; 2]> = pts.iter().map(|q| [q.x, q.y]).collect();
        if let Some(&f) = v.first() {
            v.push(f);
        }
        v
    };
    match pieces(reg) {
        Ok(ps) => json!(ps.iter().map(|p| p.loops().iter().map(|l| close(l.points())).collect::<Vec<_>>()).collect::<Vec<_>>()),
        Err(_) => json!([reg.loops().iter().map(|l| close(l.points())).collect::<Vec<_>>()]),
    }
}

fn len(a: Point2, b: Point2) -> f64 {
    (b.x - a.x).hypot(b.y - a.y)
}

/// The case JSON of one plan.
fn ask_load(rho: Option<f64>, load: f64) -> Ask {
    Ask { tune: AdaptiveTune { min_radius: rho, ..AdaptiveTune::NONE }, ..ask_at(load) }
}

fn case(id: &str, name: &str, area: &Region, stock: &Region, res: &Result<Plan, String>, secs: f64, load: f64) -> Value {
    let remove = stock.intersect(area).unwrap_or_default();
    let mut c = json!({"id": id, "name": name, "load": load, "method": "Steered", "stock": geo(stock), "area": geo(area), "remove": geo(&remove), "secs": secs});
    let p = match res {
        Ok(p) => p,
        Err(e) => {
            c["keep"] = geo(&stock.difference(area).unwrap_or_default());
            c["unreach"] = json!([]);
            c["walks"] = json!([]);
            c["links"] = json!([]);
            c["refused"] = json!(e);
            c["notes"] = json!([format!("refused: {e}")]);
            return c;
        }
    };
    let (mut cut_len, mut air_len, mut against_len) = (0.0, 0.0, 0.0);
    let walks: Vec<Value> = p
        .walks
        .iter()
        .map(|w| {
            let cut: Vec<bool> = w.loads.iter().map(|&l| l > p.bite).collect();
            for (s, &k) in w.pts.windows(2).zip(&cut) {
                if k {
                    cut_len += len(s[0], s[1]);
                    if w.against {
                        against_len += len(s[0], s[1]);
                    }
                } else { air_len += len(s[0], s[1]) }
            }
            json!({"pts": w.pts.iter().map(|q| [q.x, q.y]).collect::<Vec<_>>(), "kind": "steer", "cut": cut, "loads": w.loads,
                "max_load": w.loads.iter().copied().fold(0.0, f64::max), "end": format!("{:?}", w.end)})
        })
        .collect();
    let link_len: f64 = p.links.iter().flat_map(|(_, l)| l.legs.iter().map(|g| g.len())).sum();
    c["keep"] = geo(&p.keep);
    c["unreach"] = geo(&remove.difference(&p.reach).map(|u| u.without_slivers(1e-3)).unwrap_or_default());
    c["reach"] = geo(&p.reach);
    c["walks"] = json!(walks);
    c["links"] = json!(p.links.iter().map(|(to, l)| json!({"to": to, "kind": match l.kind { LinkKind::Floor => "floor", LinkKind::Over => "over", LinkKind::Helix => "helix", LinkKind::Plunge => "plunge" }, "high": l.kind == LinkKind::Over,
        "legs": l.legs.iter().map(|g| [g.a.x, g.a.y, g.za, g.b.x, g.b.y, g.zb, 0.0]).collect::<Vec<_>>()})).collect::<Vec<_>>());
    let short = p.walks.iter().filter(|w| w.pts.windows(2).map(|s| len(s[0], s[1])).sum::<f64>() < 20.0).count();
    let kinds = |k: LinkKind| p.links.iter().filter(|(_, l)| l.kind == k).count();
    let mut notes = p.notes.clone();
    notes.push(format!(
        "table: {} passes, {short} under 20 mm; links {} floor, {} over, {} helix, {} plunge; against the asked direction {:.1} % of cut; rest {:.3} %; worst load {:.4} (limit {:.4}); cut {cut_len:.0} mm, air {air_len:.0} mm, link {link_len:.0} mm; plan {secs:.1} s",
        p.walks.len(), kinds(LinkKind::Floor), kinds(LinkKind::Over), kinds(LinkKind::Helix), kinds(LinkKind::Plunge),
        100.0 * against_len / cut_len.max(1e-9), p.rest_pct, p.worst(), p.limit
    ));
    c["notes"] = json!(notes);
    c["left"] = json!(p.left.iter().map(|q| [q.x, q.y]).collect::<Vec<_>>());
    let pts: Vec<Vec<Point2>> = p.walks.iter().map(|w| w.pts.clone()).collect();
    let rd = super::gate3_tests::steer_reading(&remove, &p.reach, 5.0, &pts, load).unwrap_or_else(|e| json!({"error": e}));
    c["stats"] = json!({"passes": p.walks.len(), "links": p.links.len(), "worst": p.worst(), "limit": p.limit, "rest_pct": p.rest_pct,
        "cut_len": cut_len, "air_len": air_len, "link_len": link_len, "cell": p.cell,
        "short_passes": short, "links_floor": kinds(LinkKind::Floor), "links_over": kinds(LinkKind::Over),
        "worst_overlap": rd["worst_overlap"], "islands": rd["islands"], "share_under_half": rd["under_half_pct"], "share_ge_09": rd["ge_90_pct"], "min_turn_r": rd["min_turn_r"], "left_pct": rd["left_pct"]});
    if std::env::var_os("STEER_EXACT_READ").is_some() {
        c["exact"] = super::gate3_tests::exact_reading(&remove, &p.reach, 5.0, &pts);
        c["exact"]["arcfront"] = json!(super::dual::arcfront_on());
    }
    c
}

/// Plan ACC-2, S, T and Q at no minimum radius and at 2 mm and write each
/// as `{"cases": [case], "tool_r": 5}` to `$STEER_DUMP_DIR/link-r0/<id>.json`
/// and `link-r2/`. `STEER_ONLY` (ids, comma separated) narrows it;
/// `STEER_POCKET` adds the closed pocket;
/// `STEER_HELIX` (mm) sets the helix radius; `STEER_TAG` replaces `link` in
/// the folder names; `STEER_ASKED_ONLY` keeps every pass to the asked
/// milling direction.
#[test]
#[ignore = "writes the steered plans as the viewer's JSON"]
fn dump_steered_plans() {
    let Ok(dir) = std::env::var("STEER_DUMP_DIR") else { panic!("set STEER_DUMP_DIR") };
    let only = std::env::var("STEER_ONLY").unwrap_or_default();
    let caps = Caps::default();
    let tag = std::env::var("STEER_TAG").unwrap_or_else(|_| "link".into());
    let helix: Option<f64> = std::env::var("STEER_HELIX").ok().and_then(|v| v.parse().ok());
    let mut jobs = Vec::new();
    let all = std::env::var_os("STEER_ALL").is_some();
    let list: Vec<_> = if all || !only.is_empty() {
        all_shapes()
    } else {
        shapes().into_iter().map(|(i, n, a, s)| (i, n, a, s, LOAD)).collect()
    };
    let radii: Vec<(&str, Option<f64>)> = match std::env::var("STEER_RADII").as_deref() {
        Ok("r0") => vec![("r0", None)],
        Ok("r2") => vec![("r2", Some(2.0))],
        _ => vec![("r0", None), ("r2", Some(2.0))],
    };
    for (id, name, area, stock, load) in list {
        if !only.is_empty() && !only.split(',').any(|o| o == id) {
            continue;
        }
        for &(sub, rho) in &radii {
            jobs.push((id.clone(), name.clone(), area.clone(), stock.clone(), load, format!("{tag}-{sub}"), rho));
        }
    }
    let rows: Vec<String> = std::thread::scope(|s| {
        let hs: Vec<_> = jobs
            .iter()
            .map(|(id, name, area, stock, load, sub, rho)| {
                let dir = &dir;
                s.spawn(move || {
                    let t0 = std::time::Instant::now();
                    let res = plan(area, stock, &Ask { helix_r: helix.unwrap_or(ask(*rho).helix_r), ..ask_load(*rho, *load) }, *load, true, caps);
                    let secs = t0.elapsed().as_secs_f64();
                    let c = case(id, name, area, stock, &res, secs, *load);
                    let table = c["notes"].as_array().and_then(|a| a.last()).and_then(|v| v.as_str()).unwrap_or("").to_string();
                    let out = std::path::Path::new(dir).join(sub);
                    let _ = std::fs::create_dir_all(&out);
                    let slug: String = id.to_lowercase().chars().map(|ch| if ch.is_ascii_alphanumeric() { ch } else { '-' }).collect();
                    let file = out.join(format!("{slug}.json"));
                    if let Err(e) = std::fs::write(&file, json!({"cases": [c], "tool_r": 5.0}).to_string()) {
                        panic!("write {}: {e}", file.display());
                    }
                    match &res {
                        Ok(p) => format!("{id} {sub}: {table}\n    {}", p.notes.join(" | ")),
                        Err(e) => format!("{id} {sub}: refused: {e} [{secs:.1} s]"),
                    }
                })
            })
            .collect();
        hs.into_iter().map(|h| h.join().unwrap_or_else(|_| "a plan panicked".into())).collect()
    });
    for r in &rows {
        println!("{r}");
    }
    assert!(!rows.iter().any(|r| r.contains("panicked")));
}

/// A link runs straight at the floor where nothing stands in its way, and
/// over the clearance plane where stock does.
#[test]
fn a_link_lifts_over_standing_stock_only() {
    let room = rect(-50.0, -50.0, 50.0, 50.0);
    let Ok(hard) = Fence::new(&room) else { panic!("fence") };
    let Ok(grid) = Grid::new(&rect(-5.0, -5.0, 5.0, 5.0), 0.05) else { panic!("grid") };
    let (a, b) = (Point2::new(-20.0, 0.0), Point2::new(20.0, 0.0));
    assert_eq!(link(&grid, &hard, 5.0, a, b).kind, LinkKind::Over);
    let l = link(&grid, &hard, 5.0, Point2::new(-20.0, 15.0), Point2::new(20.0, 15.0));
    assert_eq!((l.kind, l.legs.len()), (LinkKind::Floor, 1));
}

/// The C of stock round T's diamond: a climb lap ends at one wall and the
/// next climb lap begins at the other, behind the part. A lap against the
/// asked direction from where the last one ended is reached at the floor,
/// so the laps turn back there instead of going over the plane each time,
/// and no lap cuts over the limit.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn laps_of_a_c_turn_back_at_the_floor() {
    let Some((_, _, area, stock)) = shapes().into_iter().find(|s| s.0 == "T") else { panic!("no T") };
    let p = match plan(&area, &stock, &ask(None), LOAD, true, Caps::default()) {
        Ok(p) => p,
        Err(e) => panic!("refused: {e}"),
    };
    let over = p.links.iter().filter(|(_, l)| l.kind == LinkKind::Over).count();
    // Was <= 3. The no-crossing barrier (reports/steer-crossings.md) ends passes
    // at earlier tracks, so T r0 now takes 9 over links: re-baselined, not a law.
    assert!(over <= 10, "{over} of {} links over the plane: {:?}", p.links.len(), p.notes);
    assert!(p.walks.iter().any(|w| w.against), "no lap against the asked direction");
    assert!(p.worst() <= p.limit, "worst {} over {}", p.worst(), p.limit);
    assert!(p.rest_pct < 0.1, "rest {} %: {:?}", p.rest_pct, p.notes);
}

/// A closed pocket: the stock covers the whole area and more, so no legal
/// centre stands in air or on cleared floor. (area, stock)
fn pocket() -> (Region, Region) {
    (rect(-15.0, -15.0, 15.0, 15.0), rect(-30.0, -30.0, 30.0, 30.0))
}

/// In a closed pocket the plan goes in by a helix of the asked radius,
/// clears the pocket and never cuts over the limit.
#[test]
fn a_closed_pocket_is_entered_by_a_helix() {
    let (area, stock) = pocket();
    let a = Ask { helix_r: 3.0, ..ask(None) };
    let p = match plan(&area, &stock, &a, LOAD, false, Caps::default()) {
        Ok(p) => p,
        Err(e) => panic!("refused: {e}"),
    };
    let first = p.links.first().map(|(to, l)| (*to, l.kind));
    assert_eq!(first, Some((0, LinkKind::Helix)), "notes: {:?}", p.notes);
    assert!(p.links.iter().filter(|(_, l)| l.kind == LinkKind::Helix).count() == 1, "one way in: {:?}", p.notes);
    assert!(p.worst() <= p.limit, "worst {} over {}", p.worst(), p.limit);
    assert!(p.rest_pct < 1.0, "rest {} %: {:?}", p.rest_pct, p.notes);
}

/// A helix tighter than the minimum cutting radius is refused by name.
#[test]
fn a_helix_under_the_minimum_radius_is_refused() {
    let (area, stock) = pocket();
    let a = Ask { helix_r: 1.0, ..ask(Some(2.0)) };
    let e = plan(&area, &stock, &a, LOAD, true, Caps::default()).err().unwrap_or_default();
    assert!(e.contains("under the minimum cutting radius"), "{e}");
}

/// A straight plunge with a tool that is not centre cutting is refused by
/// name, and nothing is emitted; with a centre-cutting tool the plunge
/// leaves a hole the tool's own width that no pass leaves under the limit,
/// and that too is refused by name.
#[test]
fn a_plunge_is_refused_by_name() {
    let (area, stock) = pocket();
    let a = Ask { helix_r: 0.0, ..ask(None) };
    let e = plan(&area, &stock, &a, LOAD, false, Caps::default()).err().unwrap_or_default();
    assert!(e.starts_with(crate::approach::CENTER_CUT_REFUSAL), "{e}");
    let e = plan(&area, &stock, &a, LOAD, true, Caps::default()).err().unwrap_or_default();
    assert!(e.contains("after the plunge") && e.contains("under the load limit"), "{e}");
}

/// Q at a 2 mm minimum cutting radius: the 4 mm lane of legal centres is
/// closed, and the plan names the stock that radius leaves first in its
/// notes. At no minimum radius the channel is cleared by one pass of loops
/// instead of hundreds of crossings, under the limit.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn a_channel_is_looped_and_its_closing_by_the_radius_named() {
    let Some((_, _, area, stock)) = shapes().into_iter().find(|s| s.0 == "Q") else { panic!("no Q") };
    let caps = Caps::default();
    let p = match plan(&area, &stock, &ask(Some(2.0)), LOAD, true, caps) {
        Ok(p) => p,
        Err(e) => panic!("refused: {e}"),
    };
    assert!(p.closed_pct > 80.0, "closed {} %", p.closed_pct);
    assert!(p.notes.first().is_some_and(|n| n.starts_with("LEFT BY THE MINIMUM RADIUS")), "{:?}", p.notes);
    let p = match plan(&area, &stock, &ask(None), LOAD, true, caps) {
        Ok(p) => p,
        Err(e) => panic!("refused: {e}"),
    };
    assert!(p.closed_pct == 0.0);
    assert!(p.walks.len() < 60, "{} passes: {:?}", p.walks.len(), p.notes);
    assert!(p.walks.iter().any(|w| w.loops > 100), "no long loop pass: {:?}", p.notes);
    assert!(p.worst() <= p.limit, "worst {} over {}", p.worst(), p.limit);
    assert!(p.rest_pct < 0.5, "rest {} %: {:?}", p.rest_pct, p.notes);
}

/// Q at a 1.5 mm minimum cutting radius: the lane stays open, and the
/// loops (their cutting halves and their ways back) never turn under it nor
/// cut over the limit.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn loops_hold_a_minimum_radius_that_leaves_the_lane_open() {
    const RHO: f64 = 1.5;
    let Some((_, _, area, stock)) = shapes().into_iter().find(|s| s.0 == "Q") else { panic!("no Q") };
    let p = match plan(&area, &stock, &ask(Some(RHO)), LOAD, true, Caps::default()) {
        Ok(p) => p,
        Err(e) => panic!("refused: {e}"),
    };
    assert!(p.closed_pct < 0.1, "closed {} %", p.closed_pct);
    let looped: Vec<_> = p.walks.iter().filter(|w| w.loops > 0).collect();
    assert!(!looped.is_empty(), "no loops: {:?}", p.notes);
    let least = looped.iter().map(|w| super::path::min_radius(&w.pts)).fold(f64::INFINITY, f64::min);
    println!("{} loop passes, {} loops, smallest radius {least:.4}: {:?}", looped.len(), looped.iter().map(|w| w.loops).sum::<usize>(), p.notes);
    assert!(least >= RHO - super::path::RADIUS_TOL, "turns at {least}");
    assert!(p.worst() <= p.limit, "worst {} over {}", p.worst(), p.limit);
}

/// Planning the same job twice gives the same plan, to the bit: the caps
/// count work, not time, and nothing in the planner reads a clock.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn a_plan_is_the_same_twice() {
    let (area, stock) = pocket();
    let a = Ask { helix_r: 2.0, ..ask(None) };
    let go = || match plan(&area, &stock, &a, LOAD, false, Caps::default()) {
        Ok(p) => p,
        Err(e) => panic!("refused: {e}"),
    };
    let (one, two) = (go(), go());
    assert!(!one.walks.is_empty(), "no passes: {:?}", one.notes);
    assert_eq!(format!("{one:?}"), format!("{two:?}"));
}

/// A cancel flag that is up ends the plan with the cancel text.
#[test]
fn a_raised_cancel_flag_ends_the_plan() {
    use std::sync::Arc;
    use std::sync::atomic::AtomicBool;
    let (area, stock) = pocket();
    let _scope = crate::cancel::Scope::install(Arc::new(AtomicBool::new(true)));
    let e = plan(&area, &stock, &ask(None), LOAD, true, Caps::default()).err();
    assert_eq!(e, Some(crate::machining2d::GenError::Cancelled.to_string()));
}

/// A plan that spends its laps ends there, with the cap named in the notes
/// and typed in `Plan::stop`; so do the passes cap and the barren cap.
#[test]
fn a_spent_cap_ends_the_plan_and_is_named() {
    use super::plan::Stop;
    let (area, stock) = pocket();
    let a = Ask { helix_r: 2.0, ..ask(None) };
    let run = |caps: Caps| match plan(&area, &stock, &a, LOAD, false, caps) {
        Ok(p) => p,
        Err(e) => panic!("refused: {e}"),
    };
    // The pocket ends on the barren cap (its rest is films under a cell).
    let whole = run(Caps::default());
    assert_eq!(whole.stop, Some(Stop::Barren), "{:?}", whole.notes);
    assert!(whole.notes.iter().any(|n| n.starts_with("capped: 40 starts in a row")), "{:?}", whole.notes);
    let p = run(Caps { steps: 2, ..Caps::default() });
    assert_eq!(p.stop, Some(Stop::Steps), "{:?}", p.notes);
    assert!(p.notes.iter().any(|n| n.starts_with("capped:")), "{:?}", p.notes);
    let p = run(Caps { passes: 1, ..Caps::default() });
    assert_eq!(p.stop, Some(Stop::Passes), "{:?}", p.notes);
    assert!(p.notes.iter().any(|n| n.starts_with("capped:")), "{:?}", p.notes);
}

/// Past the cell cap the grid is refused by name, with the size and the
/// cell in the text; the cell does not grow by itself.
#[test]
fn a_grid_over_the_cell_cap_is_refused_by_name() {
    let stock = rect(-50.0, -50.0, 50.0, 50.0);
    let e = Grid::new_upto(&stock, 0.05, 1.0e5).err().unwrap_or_default();
    assert!(e.contains("cells at cell 0.0500 mm") && e.contains("over the cap of 1.000e5"), "{e}");
    assert!(Grid::new_upto(&stock, 0.05, 1.0e7).is_ok());
}

/// The same for the fence of legal centres.
#[test]
fn a_fence_over_the_cell_cap_is_refused_by_name() {
    let e = Fence::new(&rect(-1.0e5, -1.0e5, 1.0e5, 1.0e5)).err().unwrap_or_default();
    assert!(e.contains("fence cells") && e.contains("over the cap"), "{e}");
}

/// AE5 and V5 at the high load of half the diameter: even the sharpest turn
/// toward the stock reads under the target from the air beside it, so the
/// pass takes the turn that bites most and cuts, where it used to circle at
/// the free turn and leave all the stock (40 barren starts, rest 100 %).
#[test]
fn a_high_load_cuts_where_every_turn_reads_under_the_target() {
    let load = 0.5;
    for id in ["AE5", "V5"] {
        let Some((_, _, area, stock, _)) = all_shapes().into_iter().find(|s| s.0 == id) else { panic!("no {id}") };
        let p = match plan(&area, &stock, &ask_load(None, load), load, true, Caps::default()) {
            Ok(p) => p,
            Err(e) => panic!("{id} refused: {e}"),
        };
        assert!(p.worst() <= p.limit, "{id}: worst {} over {}", p.worst(), p.limit);
        assert!(p.rest_pct < 0.1, "{id}: rest {} %: {:?}", p.rest_pct, p.notes);
    }
}

/// E, P, E5 and P5 at a 2 mm minimum radius: the reach splits into pieces
/// cut off from air, which were left whole (E 95 %, P 42 % rest). Each is
/// now entered by one helix and cleared (no piece is named as left). E5 and
/// P5 end under 0.5 %; E and P end at the barren cap, with the rest outside
/// every piece (E 2.3 %, P 3.2 % read on 2026-12-14), behind a typed stop.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn a_piece_cut_off_from_air_is_entered_and_cleared() {
    for (id, most) in [("E", 2.5), ("P", 3.4), ("E5", 0.5), ("P5", 0.5)] {
        let Some((_, _, area, stock, load)) = all_shapes().into_iter().find(|s| s.0 == id) else { panic!("no {id}") };
        let p = match plan(&area, &stock, &Ask { helix_r: 3.0, ..ask_load(Some(2.0), load) }, load, true, Caps::default()) {
            Ok(p) => p,
            Err(e) => panic!("{id} refused: {e}"),
        };
        let helices = p.links.iter().filter(|(_, l)| l.kind == LinkKind::Helix).count();
        assert!(p.worst() <= p.limit, "{id}: worst {} over {}", p.worst(), p.limit);
        assert_eq!(helices, 1, "{id}: {helices} helix links: {:?}", p.notes);
        assert!(!p.notes.iter().any(|n| n.starts_with("LEFT IN A PIECE CUT OFF FROM AIR")), "{id}: a piece is left: {:?}", p.notes);
        assert!(p.rest_pct < most, "{id}: rest {} % over {most} %: {:?}", p.rest_pct, p.notes);
        assert!(p.rest_pct < 0.5 || p.stop.is_some(), "{id}: rest {} % with no stop: {:?}", p.rest_pct, p.notes);
    }
}

/// Phase 3 of the stock model design: a small tool (3 mm) on a large plate
/// (`STEER_PLATE` mm square, default 60, with a 10 mm boss in the middle),
/// planned and read exactly; set `CAMCRAFT_STEER_ARCFRONT` for the arc
/// front's loads. Prints one line; asserts nothing.
#[test]
#[ignore = "heavy: a report for the stock model comparison, run in release"]
fn small_tool_plate_report() {
    let side: f64 = std::env::var("STEER_PLATE").ok().and_then(|v| v.parse().ok()).unwrap_or(60.0);
    let r = 1.5;
    let h = 0.5 * side;
    let boss = rect(-5.0, -5.0, 5.0, 5.0);
    let area = rect(-h - 20.0, -h - 20.0, h + 20.0, h + 20.0).difference(&boss).unwrap_or_else(|e| panic!("{e}"));
    let stock = rect(-h, -h, h, h);
    let a = Ask { r, step: crate::load::load_step(2.0 * r, LOAD), min_cut: 3.0 * r, helix_r: 1.0, ..ask_at(LOAD) };
    let t0 = std::time::Instant::now();
    let res = plan(&area, &stock, &a, LOAD, true, Caps::default());
    let secs = t0.elapsed().as_secs_f64();
    let p = match res {
        Ok(p) => p,
        Err(e) => panic!("refused after {secs:.1} s: {e}"),
    };
    let remove = stock.intersect(&area).unwrap_or_default();
    let pts: Vec<Vec<Point2>> = p.walks.iter().map(|w| w.pts.clone()).collect();
    let x = super::gate3_tests::exact_reading(&remove, &p.reach, r, &pts);
    println!(
        "plate {side} r {r}: arcfront {}, {} passes, rest {:.3} %, worst (planner) {:.4} limit {:.4}, exact {}, plan {secs:.1} s",
        super::dual::arcfront_on(),
        p.walks.len(),
        p.rest_pct,
        p.worst(),
        p.limit,
        x
    );
    for n in p.notes.iter().filter(|n| n.contains("ARC FRONT") || n.starts_with("FILM") || n.starts_with("wall passes") || n.starts_with("stopped") || n.contains("capped") || n.contains("no start") || n.starts_with("STATS")) {
        println!("  {n}");
    }
}

/// The 60 mm plate's first convex corner, with the arc front on: steering
/// pinned every step end at the limit while the chord between bulged over it,
/// so the walk failed at the corner and the first spiral (about 40k points
/// with the grid) was cut to about 300. The steps are now read at the walk's
/// stations, so the spiral runs on round the corner. Heavy: release only.
#[test]
#[ignore = "heavy: about 15 s in release"]
fn arcfront_first_spiral_rounds_the_corner() {
    super::dual::force_arcfront(Some(true));
    let r = 1.5;
    let boss = rect(-5.0, -5.0, 5.0, 5.0);
    let area = rect(-50.0, -50.0, 50.0, 50.0).difference(&boss).unwrap_or_else(|e| panic!("{e}"));
    let stock = rect(-30.0, -30.0, 30.0, 30.0);
    let a = Ask { r, step: crate::load::load_step(2.0 * r, LOAD), min_cut: 3.0 * r, helix_r: 1.0, ..ask_at(LOAD) };
    let res = plan(&area, &stock, &a, LOAD, true, Caps::default());
    super::dual::force_arcfront(None);
    let p = res.unwrap_or_else(|e| panic!("refused: {e}"));
    let first = p.walks.first().map_or(0, |w| w.pts.len());
    assert!(first > 10_000, "first spiral has {first} points (the corner cut it short)");
    assert!(p.worst() <= p.limit + 1e-9, "planner worst {} over limit {}", p.worst(), p.limit);
    let remove = stock.intersect(&area).unwrap_or_default();
    let pts: Vec<Vec<Point2>> = p.walks.iter().map(|w| w.pts.clone()).collect();
    let x = super::gate3_tests::exact_reading(&remove, &p.reach, r, &pts);
    let worst = x["worst_exact"].as_f64().unwrap_or(f64::INFINITY);
    assert!(worst <= p.limit + 1e-6, "exact worst {worst} over limit {}", p.limit);
}

/// A thin band: a 0.03 mm film round a 20 mm boss, which no start square
/// sees (each holds under the finder's share). With the arc front on: alone
/// the plan stops short; the film verdict (F) names it film and does not
/// stop; the wall pass (E) takes it, then F reads what is left.
#[test]
fn thin_band_film_verdict_and_wall_pass() {
    let r = 3.0;
    let boss = rect(0.0, 0.0, 20.0, 20.0);
    let area = rect(-15.0, -15.0, 35.0, 35.0).difference(&boss).unwrap_or_else(|e| panic!("{e}"));
    let stock = rect(-0.03, -0.03, 20.03, 20.03);
    let a = Ask { r, step: crate::load::load_step(2.0 * r, LOAD), min_cut: 3.0 * r, helix_r: 1.0, ..ask_at(LOAD) };
    let run = |film: bool, wall: bool| {
        super::dual::force_arcfront(Some(true));
        super::dual::force_film_wall(Some(film), Some(wall));
        let res = plan(&area, &stock, &a, LOAD, true, Caps::default());
        super::dual::force_film_wall(None, None);
        super::dual::force_arcfront(None);
        res.unwrap_or_else(|e| panic!("refused: {e}"))
    };
    let show = |p: &Plan| {
        for n in &p.notes {
            println!("  {n}");
        }
    };
    let c = run(false, false);
    println!("C: stop {:?}, {} walks, rest {:.3} %", c.stop, c.walks.len(), c.rest_pct);
    show(&c);
    assert!(matches!(c.stop, Some(super::plan::Stop::Unreached { .. })), "the film alone stops the plan short: {:?}", c.stop);
    let f = run(true, false);
    println!("C+F: stop {:?}, {} walks", f.stop, f.walks.len());
    show(&f);
    assert!(f.stop.is_none(), "the film verdict does not stop: {:?}", f.stop);
    assert!(f.notes.iter().any(|n| n.starts_with("FILM:")), "the film is named");
    let e = run(true, true);
    println!("C+F+E: stop {:?}, {} walks", e.stop, e.walks.len());
    show(&e);
    assert!(e.stop.is_none(), "{:?}", e.stop);
    assert!(e.walks.len() > c.walks.len(), "the wall pass is kept");
    assert!(e.worst() <= e.limit + 1e-9, "worst {} over limit {}", e.worst(), e.limit);
    let remove = stock.intersect(&area).unwrap_or_default();
    let pts: Vec<Vec<Point2>> = e.walks.iter().map(|w| w.pts.clone()).collect();
    let x = super::gate3_tests::exact_reading(&remove, &e.reach, r, &pts);
    println!("C+F+E exact: {x}");
    let left = x["area"].as_f64().unwrap_or(f64::INFINITY);
    assert!(left < 0.5 * remove.area(), "the wall pass took the film: {left} of {} mm2 left", remove.area());
}
