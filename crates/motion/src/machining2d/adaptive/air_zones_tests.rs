//! The zone plan on the prototype's fixtures (#5568): a 70 x 70 stock,
//! a 10 mm tool at a load of 0.5 (and the default load where named).
//! Ours.

use super::air_zones::AirZones;
use super::lift_link::legs;
use super::zones::{Ask, Loops};
use super::{air_zones, boundary_dist, first_crossing};
use crate::machining2d::pocket_hsm::{HSM_REST_MAX, over_budget};
use crate::machining2d::pocket_hsm::PLAN_TOL as PLAN_TOL_ZONES;
use crate::geo2d::{Loop, Point2, Region};
use crate::load::DEFAULT_OPTIMAL_LOAD;

const R: f64 = 5.0;
pub(super) const LOAD: f64 = 0.5;

pub(crate) fn poly(p: &[(f64, f64)]) -> Region {
    let Ok(l) = Loop::new(p.iter().map(|&(x, y)| Point2::new(x, y)).collect()) else { panic!("loop") };
    let Ok(r) = Region::new(vec![l]) else { panic!("region") };
    r
}

pub(crate) fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    poly(&[(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
}

/// The prototype's fixtures A-G: (name, area, stock).
pub(super) fn fixtures() -> Vec<(&'static str, Region, Region)> {
    let stock = rect(-35.0, -35.0, 35.0, 35.0);
    let k = 30f64.to_radians().tan();
    let oblique = poly(&[(-35.0, -35.0), (35.0 - 35.0 * k, -35.0), (35.0 + 35.0 * k, 35.0), (-35.0, 35.0)]);
    let Ok(narrow) = rect(0.0, -12.0, 24.0, 12.0).union(&rect(23.0, -6.0, 45.0, 6.0)) else { panic!("union") };
    let Ok(g) = rect(-48.0, -48.0, 48.0, 48.0).difference(&rect(-15.0, -10.0, 15.0, 10.0)) else { panic!("difference") };
    vec![
        ("A. slot ending on the stock edge (40 wide)", rect(0.0, -20.0, 35.0, 20.0), stock.clone()),
        ("B. open bay past the stock edge", rect(0.0, -20.0, 48.0, 20.0), stock.clone()),
        ("C. corner notch open on two edges", rect(10.0, 10.0, 35.0, 35.0), stock.clone()),
        ("D. 16 wide slot, stock edge at 30 deg", rect(0.0, -8.0, 42.0, 8.0), oblique),
        ("E. narrow mouth (12 wide) to a 24 bay", narrow, stock.clone()),
        ("F. closed pocket (control)", rect(-15.0, -15.0, 15.0, 15.0), stock.clone()),
        ("G. clear around a boss (open on all sides)", g, stock),
    ]
}

pub(super) fn ask() -> Ask {
    ask_at(LOAD)
}

/// The ask at `load` (ae/D).
pub(super) fn ask_at(load: f64) -> Ask {
    Ask { r: R, leave: 0.0, step: crate::load::load_step(2.0 * R, load), limit: load * (1.0 + PLAN_TOL_ZONES), bite: super::BITE_LOAD, min_cut: 3.0 * R, helix_r: 2.0, gap: 0.005, climb: true, loops: None, tune: crate::adaptive_tune::AdaptiveTune::NONE }
}

/// The length of the walks outside the legal centres (mm).
pub(super) fn off_legal(z: &AirZones) -> f64 {
    z.walks.iter().map(|w| outside(&z.map.legal, w)).sum()
}

/// The length of `pts` outside `reg` (mm).
fn outside(reg: &Region, pts: &[Point2]) -> f64 {
    let Ok(out) = reg.clip_polyline(pts, false) else { return f64::INFINITY };
    out.iter().map(|s| s.windows(2).map(|p| (p[1].x - p[0].x).hypot(p[1].y - p[0].y)).sum::<f64>()).sum()
}

/// The 2D safety checks on any plan of `stock`: no crossing, every walk in
/// the legal centres and out of the keep (a tool radius off it), every link
/// leg in the legal centres, the descent in the air clear of the stock.
/// The first failure, or `None`.
pub(super) fn unsafe_plan(stock: &Region, z: &AirZones, a: &Ask) -> Option<String> {
    if first_crossing(&z.walks).is_some() {
        return Some(format!("a crossing: {:?}", first_crossing(&z.walks)));
    }
    for w in &z.walks {
        if outside(&z.map.legal, w) > 1e-6 {
            return Some("a walk leaves the legal centres".into());
        }
        for &p in w {
            if z.map.keep.contains(p) || boundary_dist(&z.map.keep, p) < R - 1e-3 {
                return Some(format!("a walk in the keep at {p:?}"));
            }
        }
    }
    for (k, j) in z.joins.iter().enumerate() {
        let (Some(ret), Some(&from)) = (j, k.checked_sub(1).and_then(|i| z.walks.get(i)).and_then(|w| w.last())) else { continue };
        // The chords the crossing law read are the chords posted.
        let (land, start) = (legs(from, ret).last().map(|l| l.1), z.walks[k].first().copied());
        if land != start {
            return Some(format!("a link lands at {land:?}, its walk starts at {start:?}"));
        }
        for (p, q, _, _) in legs(from, ret) {
            if outside(&z.map.legal, &[p, q]) > 1e-6 {
                return Some(format!("a link leg leaves the legal centres at {p:?}"));
            }
        }
    }
    let s = z.spot;
    if stock.contains(s) || boundary_dist(stock, s) < R + a.helix_r + a.gap {
        return Some(format!("the descent at {s:?} is not in the air"));
    }
    None
}

/// [`unsafe_plan`], as a panic naming `name`.
pub(super) fn safe(name: &str, stock: &Region, z: &AirZones, a: &Ask) {
    if let Some(why) = unsafe_plan(stock, z, a) {
        panic!("{name}: {why}");
    }
}

/// The zone plan of fixture `tag` (its first letter), held to the
/// pocket's gates and the keep law: every walk and every link leg in the
/// legal centres (out of the keep grown by the tool), the descent in the
/// air clear of the stock; every run reached by a floor link (none left
/// standing for later passes).
fn gated(tag: &str) -> AirZones {
    gated_at(tag, LOAD)
}

/// The plan of fixture `tag` at `load`.
fn planned(tag: &str, load: f64) -> (&'static str, Region, Result<AirZones, String>) {
    let Some((name, area, stock)) = fixtures().into_iter().find(|f| f.0.starts_with(tag)) else { panic!("no fixture {tag}") };
    let z = air_zones(&area, &stock, &ask_at(load));
    (name, stock, z)
}

/// [`gated`] at `load`.
fn gated_at(tag: &str, load: f64) -> AirZones {
    let (name, stock, z) = planned(tag, load);
    let a = ask_at(load);
    let z = match z {
        Ok(z) => z,
        Err(e) => panic!("{name}: {e}"),
    };
    assert!(z.worst.0 <= a.limit, "{name}: load {:.3} at {:?}", z.worst.0, z.worst.1);
    assert!(z.rest <= HSM_REST_MAX, "{name}: rest {:.4}", z.rest);
    safe(name, &stock, &z, &a);
    assert_eq!(over_budget(&z.travel, 1), None, "{name}: {:?}", z.travel);
    assert_eq!(z.hops(), 0, "{name}: hops");
    assert!(!z.notes.iter().any(|n| n.contains("left standing")), "{name}: {:?}", z.notes);
    let s = z.spot;
    assert_eq!(z.walks.first().and_then(|w| w.first()).copied(), Some(Point2::new(s.x - a.helix_r, s.y)), "{name}: the first walk leaves the helix");
    z
}

/// Pin of the share of the walks that cuts nothing (ours, measured).
fn air_share_is(z: &AirZones, share: f64) {
    assert!((z.air_share() - share).abs() <= 0.005, "air share {:.4}, pinned {share}", z.air_share());
}

#[test]
fn a_slot_ending_on_the_stock_edge() {
    air_share_is(&gated("A"), 0.094);
}

#[test]
fn an_open_bay_past_the_stock_edge_plans_as_the_slot() {
    let z = gated("B");
    air_share_is(&z, 0.094);
    // The air past the stock is no material: the same plan as A.
    assert_eq!(z.walks, gated("A").walks);
}

#[test]
fn a_corner_notch_open_on_two_edges() {
    air_share_is(&gated("C"), 0.164);
}

/// At the default load the corner notch's one-way passes run an L each
/// and return round it; the returns climb and land along the chord where
/// that is shorter than along the pass's air (the non-cut gate holds).
#[test]
fn a_corner_notch_at_the_default_load() {
    air_share_is(&gated_at("C", DEFAULT_OPTIMAL_LOAD), 0.199);
}

/// At the default load the 16 wide slot's end corners are cleared by
/// passes a few hundredths of a millimetre deep into the concave front
/// the bigger fillets leave (the rest gate holds).
#[test]
fn the_30_degree_slot_at_the_default_load() {
    air_share_is(&gated_at("D", DEFAULT_OPTIMAL_LOAD), 0.179);
}

#[test]
fn a_slot_whose_stock_edge_runs_at_30_degrees() {
    air_share_is(&gated("D"), 0.200);
}

#[test]
fn a_narrow_mouth_to_a_bay_clears_the_neck_then_the_bay() {
    let z = gated("E");
    air_share_is(&z, 0.258);
    assert!(z.notes.iter().any(|n| n.starts_with("trochoidal zone")), "{:?}", z.notes);
}

#[test]
fn around_a_boss_open_on_all_sides() {
    air_share_is(&gated("G"), 0.0755);
}

/// A run no link reaches (each link of it and of its landings on the lead
/// refused, and the return over the plane) is neither walked on the plan's stock nor
/// taken from its standing material: the passes after it read their load
/// with its material standing. The plan's own stock and a fresh one
/// walking only the posted walks agree to the cell, worst and all.
#[test]
fn a_run_no_link_reaches_leaves_its_material_for_the_passes_after_it() {
    let Some((_, area, stock)) = fixtures().into_iter().find(|f| f.0.starts_with('A')) else { panic!("no A") };
    let a = ask();
    let z = match super::air_zones::air_zones_with(&area, &stock, &a, 10..24) {
        Ok(z) => z,
        Err(e) => panic!("{e}"),
    };
    assert!(z.notes.iter().any(|n| n.contains("left standing")), "{:?}", z.notes);
    let [(planned, standing), (replayed, fresh)] = z.stocks;
    assert_eq!(standing, fresh, "the plan's stock walked a run it did not post");
    assert_eq!(planned.to_bits(), replayed.to_bits(), "the plan read {planned}, a fresh stock {replayed}");
    assert!(z.worst.0 <= a.limit && z.rest <= HSM_REST_MAX, "load {:.3}, rest {:.4}", z.worst.0, z.rest);
}

/// A router that lands no link at all, and no return over the plane, spends
/// its budget and is not left to search on: the plan ends, says what it left
/// standing, and leaves more than the pocket's rest gate takes.
#[test]
fn a_plan_whose_links_all_miss_ends_and_leaves_more_than_the_rest_gate_takes() {
    let Some((_, area, stock)) = fixtures().into_iter().find(|f| f.0.starts_with('A')) else { panic!("no A") };
    match super::air_zones::air_zones_with(&area, &stock, &ask(), 0..usize::MAX) {
        Ok(z) => {
            assert!(z.notes.iter().any(|n| n.contains("runs no link reaches are left standing")), "{:?}", z.notes);
            assert!(z.rest > HSM_REST_MAX, "rest {:.4}", z.rest);
        }
        Err(e) => panic!("refused for its misses, not for what it leaves: {e}"),
    }
}

/// The diamond that touches the stock edge (T) spends its search for routes
/// on the way: it is cut whole all the same, a pass no lifted link reaches
/// returned to over the retract plane. The one run skipped starts in stock
/// beside the tip, its lead on a posted walk: the passes after it cut it.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn the_diamond_on_the_stock_edge_is_cut_whole_past_its_route_budget() {
    let Some(f) = super::air_zones_fixtures::sheet_fixtures().into_iter().find(|f| f.id == "T") else { panic!("no T") };
    let a = ask_at(f.load);
    let z = match air_zones(&f.area, &f.stock, &a) {
        Ok(z) => z,
        Err(e) => panic!("T: {e}"),
    };
    safe("T", &f.stock, &z, &a);
    assert!(z.worst.0 <= a.limit && z.hops() == 0, "load {:.3}, hops {}", z.worst.0, z.hops());
    let skipped: Vec<_> = z.notes.iter().filter(|n| n.contains("left standing")).collect();
    assert!(skipped.iter().all(|n| n.starts_with("1 runs")), "{skipped:?}");
    assert!(z.rest < 0.001, "rest {:.4}", z.rest);
}

/// At the default load the 12 wide neck stalls: a pass into its concave
/// front reads over the load at the depth floor, the spots held close its
/// 2 mm band of centres, and the bay behind it is refused by name.
#[test]
fn the_narrow_mouth_at_the_default_load_is_refused_by_name() {
    match planned("E", DEFAULT_OPTIMAL_LOAD).2 {
        Err(e) => assert!(e.contains("cannot reach spiral zone 3 from cleared space"), "{e}"),
        Ok(_) => panic!("the narrow mouth planned at the default load"),
    }
}

/// A closed pocket has no air to descend in: the zone plan refuses it
/// by name (the pocket keeps its old plan, `pocket_air_seat`'s pin).
#[test]
fn a_closed_pocket_is_refused() {
    let Some((_, area, stock)) = fixtures().into_iter().find(|f| f.0.starts_with('F')) else { panic!("no F") };
    match air_zones(&area, &stock, &ask()) {
        Err(e) => assert!(e.contains("no room for a descent in the air"), "{e}"),
        Ok(_) => panic!("a closed pocket planned from the air"),
    }
}

/// A 15 mm channel 200 mm long, open to the air at one end only: the
/// zone plan's front (a 4 mm tool at the default load) takes a sliver a
/// pass, so the 400-pass cap would leave over half of it (58%, read
/// without the projection; the rest gate refuses that). It is refused by
/// name after a few passes, not walked to the cap (the plan of a ring
/// round an island on a DXF drawing ran for minutes, #6102).
#[test]
fn a_channel_entered_from_its_end_that_would_outlast_the_pass_cap_is_refused_by_name() {
    let (area, stock) = (rect(0.0, -7.5, 200.0, 7.5), rect(0.0, -50.0, 250.0, 50.0));
    let a = Ask { r: 2.0, step: crate::load::load_step(4.0, DEFAULT_OPTIMAL_LOAD), limit: DEFAULT_OPTIMAL_LOAD * (1.0 + PLAN_TOL_ZONES), helix_r: 1.0, min_cut: 6.0, ..ask() };
    match air_zones(&area, &stock, &a) {
        Err(e) => assert!(e.contains("passes to clear spiral zone 1, over 1.5 x its cap of 400"), "{e}"),
        Ok(z) => panic!("the channel planned: rest {:.4}, {} walks", z.rest, z.walks.len()),
    }
}

#[test]
#[ignore = "scratch readings"]
fn readings() {
    let only = std::env::var("ZONES_ONLY").unwrap_or_default();
    for f in super::air_zones_fixtures::sheet_fixtures() {
        if !only.split(',').any(|o| o == f.id) {
            continue;
        }
        let (name, area, stock) = (format!("{} {}", f.id, f.name), f.area, f.stock);
        let t = std::time::Instant::now();
        let load = f.load;
        match air_zones(&area, &stock, &ask_at(load)) {
            Ok(z) => println!(
                "{name}: worst {:.3} at ({:.2}, {:.2}) rest {:.2}% cut {:.0} air {:.0} lift {:.0} noncut {:.2} air-share {:.3} hops {} walks {} crossings {} first {:?} off-legal {:.4} [{:.1}s] {:?}",
                z.worst.0, z.worst.1.x, z.worst.1.y, z.rest * 100.0, z.travel.cut, z.travel.air, z.travel.lift,
                (z.travel.air + z.travel.lift) / z.travel.cut.max(1e-9), z.air_share(), z.hops(), z.walks.len(), super::guard::crossing_pairs(&z.walks).len(), first_crossing(&z.walks), off_legal(&z), t.elapsed().as_secs_f64(), z.notes
            ),
            Err(e) => println!("{name}: refused: {e} [{:.1}s]", t.elapsed().as_secs_f64()),
        }
    }
}

/// The 2D safety law on every sheet fixture that plans (A-AO and the 5 and
/// t variants): a planned one must be [`safe`]; a refused one is visible,
/// so it passes here. Skipped by name: the slow router-cap fixtures J, K,
/// O, R, Rt, Jt (they refuse; their ignored pins cover them), and the
/// fixtures that take over about 60 s in debug: H, I, L, M, S, U, Pt, Mt,
/// Qt, Q5t. Covered: A-G, N, P, Q, T, V-AO, E5, H5, P5, V5, AE5, Et, E5t,
/// P5t.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn every_planned_sheet_fixture_is_safe() {
    planned_sheet_fixtures_are_safe(|id| !SLOW_SHEET.contains(&id));
}

/// The fixtures [`every_planned_sheet_fixture_is_safe`] skips for time.
const SLOW_SHEET: [&str; 16] = ["J", "K", "O", "R", "Rt", "Jt", "H", "I", "L", "M", "S", "U", "Pt", "Mt", "Qt", "Q5t"];

/// The same law on the slow fixtures (S plans and passes every caller
/// gate, so it would ship). About 25 min in debug; run it in release:
/// `cargo test -p camcraft-motion --lib --release slow_planned_sheet -- --ignored`.
#[test]
#[ignore = "slow in debug (router-cap fixtures); run in release"]
fn every_slow_planned_sheet_fixture_is_safe() {
    planned_sheet_fixtures_are_safe(|id| SLOW_SHEET.contains(&id));
}

fn planned_sheet_fixtures_are_safe(pick: impl Fn(&str) -> bool) {
    use super::air_zones_fixtures::sheet_fixtures;
    for f in sheet_fixtures() {
        if !pick(f.id.as_str()) {
            continue;
        }
        let a = Ask { loops: f.troch().then_some(Loops { width: None }), ..ask_at(f.load) };
        if let Ok(z) = air_zones(&f.area, &f.stock, &a) {
            safe(&f.id, &f.stock, &z, &a);
        }
    }
}
