//! Pins of the posted arc leads of 2D Adaptive on the zone plan's fixtures
//! (R = 5, two levels): each lead is one true arc at the cut, level and
//! tangent with the pass and with the vertical arc beside it; what did not
//! fit is counted in the notes; off, the path is the one before. Ours.

use super::*;
use crate::cl::{Move, Toolpath};
use crate::entry::Entry3D;
use crate::geo2d::Loop;
use crate::load::DEFAULT_OPTIMAL_LOAD;
use crate::machining2d::{CornerRelief, PassStart, PocketStrategy, StartSide, adaptive_op_spiral};

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let Ok(l) = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]) else { panic!("loop") };
    let Ok(r) = Region::new(vec![l]) else { panic!("region") };
    r
}

/// The half open to the right, the corner open on two sides, and the
/// closed pocket.
fn areas() -> [(&'static str, Region); 3] {
    [("A", rect(0.0, -20.0, 35.0, 20.0)), ("C", rect(10.0, 10.0, 35.0, 35.0)), ("F", rect(-15.0, -15.0, 15.0, 15.0))]
}

fn params(climb: bool) -> PocketParams {
    let mut links = crate::links::Links::PLANAR;
    (links.approach.arc_xy, links.approach.arc_radius) = (true, 3.0);
    (links.approach.arc_out, links.approach.arc_out_radius) = (true, 2.0);
    PocketParams {
        blend_radius: None,
        tool_diameter: 10.0,
        stepover: 4.0,
        stock_to_leave: 0.0,
        clearance_z: 40.0,
        retract_z: None,
        top_z: 10.0,
        bottom_z: 0.0,
        stepdown: 5.0,
        feed: 1200.0,
        plunge_feed: 300.0,
        climb,
        strategy: PocketStrategy::Adaptive,
        entry: Entry3D::Helix,
        helix_radius: 2.0,
        optimal_load: DEFAULT_OPTIMAL_LOAD,
        blend_turns: false,
        links,
    }
}

fn made(area: &Region, p: &PocketParams) -> Toolpath {
    let side = StartSide { start: PassStart::Auto, stock: None, around_part: false };
    match adaptive_op_spiral(area, p, &[], &CornerRelief::default(), &side, Some(&rect(-35.0, -35.0, 35.0, 35.0))) {
        Ok((t, _)) => t,
        Err(e) => panic!("{e}"),
    }
}

/// The unit direction of `m` at its start or its end.
fn way(m: &Move, end: bool) -> [f64; 3] {
    let v = match m.arc {
        Some(a) => {
            let at = if end { m.to } else { m.from };
            let (x, y) = (at.x - a.center.x, at.y - a.center.y);
            if a.ccw { [-y, x, 0.0] } else { [y, -x, 0.0] }
        }
        None => [m.to.x - m.from.x, m.to.y - m.from.y, m.to.z - m.from.z],
    };
    let n = v.iter().map(|c| c * c).sum::<f64>().sqrt();
    v.map(|c| c / n)
}

/// The angle between the end of `a` and the start of `b`, in degrees.
fn kink(a: &Move, b: &Move) -> f64 {
    let (u, v) = (way(a, true), way(b, false));
    u.iter().zip(v).map(|(x, y)| x * y).sum::<f64>().clamp(-1.0, 1.0).acos().to_degrees()
}

/// The leads of `t` in path order: the move's place, and is it a lead-in.
fn leads(t: &Toolpath) -> Vec<(usize, bool)> {
    let cut = |i: Option<usize>| i.is_some_and(|i| t.role_of(i) == Some(MoveRole::Cut));
    (0..t.moves.len())
        .filter(|&i| t.role_of(i) == Some(MoveRole::Lead))
        .map(|i| {
            assert!(cut(Some(i + 1)) != cut(i.checked_sub(1)), "lead {i} stands at one end of a cut");
            (i, cut(Some(i + 1)))
        })
        .collect()
}

/// The runs of cut moves of `t`: the walks.
fn walks(t: &Toolpath) -> usize {
    (0..t.moves.len()).filter(|&i| t.role_of(i) == Some(MoveRole::Cut) && i.checked_sub(1).is_none_or(|j| t.role_of(j) != Some(MoveRole::Cut))).count()
}

#[test]
fn each_lead_is_one_level_arc_tangent_at_both_ends() {
    let (mut pass, mut rise, mut both) = (0.0f64, 0.0f64, [0usize; 2]);
    for climb in [true, false] {
        for (id, area) in areas() {
            let t = made(&area, &params(climb));
            let mut bare = 0usize;
            for (i, on) in leads(&t) {
                let m = &t.moves[i];
                let Some(a) = m.arc else { panic!("{id}: lead {i} is an arc") };
                let rho = (m.from.x - a.center.x).hypot(m.from.y - a.center.y);
                assert!((rho - if on { 3.0 } else { 2.0 }).abs() < 2e-3, "{id}: lead {i} has radius {rho}");
                assert!(m.from.z == m.to.z && [5.0, 0.0].contains(&m.to.z), "{id}: lead {i} runs at the cut");
                both[usize::from(on)] += 1;
                let (cut, z) = if on { (kink(m, &t.moves[i + 1]), i.checked_sub(1)) } else { (kink(&t.moves[i - 1], m), Some(i + 1)) };
                pass = pass.max(cut);
                // The Z part beside it, where it has its vertical arc; the
                // plain descents and lifts are counted in the notes.
                let arc = z.filter(|&z| t.role_of(z) == Some(super::super::move_role::Z_ARC));
                bare += usize::from(arc.is_none());
                if let Some(v) = arc.map(|z| &t.moves[z]).filter(|v| (v.from.x - v.to.x).hypot(v.from.y - v.to.y) > 1e-6 && v.from.z != v.to.z) {
                    assert!(v.arc.is_none(), "{id}: an oblique vertical arc is posted as lines, never as a plane's arc");
                    rise = rise.max(if on { kink(v, m) } else { kink(m, v) });
                    let free = if on { v.from.z } else { v.to.z };
                    assert!(free > m.to.z, "{id}: the Z part stands over the cut");
                }
            }
            let (_, plain) = plain_leads(&t.notes);
            // The notes count a level, the path has two.
            assert!(bare <= 2 * plain, "{id}: {bare} arcs stand beside a plain descent or lift, {plain} are named");
        }
    }
    println!("LEADS|{both:?}|kink pass {pass:.3}|kink rise {rise:.3}");
    assert!(both[0] > 20 && both[1] > 20, "{both:?}");
    assert!(pass < 3.0, "a kink of {pass} degrees onto a pass");
    // Half a chord of a 1 mm arc at its sagitta.
    assert!(rise < 6.0, "a kink of {rise} degrees onto a vertical arc");
}

/// Before a lead-in the tool is at the cut already, and the vertical part
/// carries a role the stock laws hold clear.
#[test]
fn the_z_part_is_never_a_lead_nor_a_cut() {
    for (id, area) in areas() {
        let t = made(&area, &params(true));
        for (i, m) in t.moves.iter().enumerate().filter(|(_, m)| m.from.z != m.to.z && m.kind != MoveKind::Rapid) {
            assert_ne!(t.role_of(i), Some(MoveRole::Lead), "{id}: move {i}");
            if t.role_of(i) == Some(MoveRole::Cut) {
                panic!("{id}: move {i} cuts while it goes down: {m:?}");
            }
        }
    }
}

/// A link feed is the links' alone: the vertical arc of a lead-out, like
/// the lead-in's, keeps the cutting feed (DD6).
#[test]
fn the_vertical_arcs_keep_the_cutting_feed() {
    let (id, area) = &areas()[0];
    let mut p = params(true);
    p.links.tune.link_feed = Some(3000.0);
    let mut t = made(area, &p);
    p.links.tune.feed_links(&mut t, p.feed);
    let (mut up, mut links) = (0usize, 0usize);
    for (i, m) in t.moves.iter().enumerate().filter(|(_, m)| m.kind != MoveKind::Rapid) {
        if t.role_of(i) == Some(super::super::move_role::Z_ARC) && m.to.z > m.from.z {
            up += 1;
            assert_eq!(m.feed, Some(p.feed), "{id}: move {i}");
        }
        links += usize::from(t.role_of(i) == Some(MoveRole::FloorLink) && m.feed == Some(3000.0));
    }
    assert!(up > 20 && links > 20, "{up} lines up, {links} links");
}

/// Every walk either has its arc or is in the count of the notes.
#[test]
fn the_notes_count_each_straight_lead() {
    for (id, area) in areas() {
        let t = made(&area, &params(true));
        let (n, arcs) = (walks(&t), leads(&t));
        let (straight, plain) = plain_leads(&t.notes);
        println!("LEADS|{id}|walks {n}|on {}|off {}|straight {straight}|plain {plain}|{:?}", arcs.iter().filter(|l| l.1).count(), arcs.iter().filter(|l| !l.1).count(), t.notes);
        // Two levels; a closed pocket's first walk of a level owes no lead-in.
        let owed = 2 * n - if id == "F" { 2 } else { 0 };
        assert_eq!(arcs.len() + 2 * straight, owed, "{id}: each lead is an arc or is counted");
    }
}

/// The arc numbers alone, with the leads off, change nothing.
#[test]
fn leads_that_are_off_change_no_move() {
    for (id, area) in areas() {
        let mut off = params(true);
        (off.links.approach.arc_xy, off.links.approach.arc_out) = (false, false);
        let bare = PocketParams { links: crate::links::Links::PLANAR, ..params(true) };
        let (a, b) = (made(&area, &off), made(&area, &bare));
        assert!(format!("{:?}", a.moves) == format!("{:?}", b.moves), "{id}");
        assert!(leads(&a).is_empty() && plain_leads(&a.notes) == (0, 0), "{id}");
    }
}

#[test]
fn the_counts_are_read_off_the_notes() {
    let notes = [format!("{STRAIGHT} at 3 leads a level - x"), format!("{PLAIN} at 2 leads a level - x"), none_taken("Offset rings", 7), "other".to_owned()];
    assert_eq!(plain_leads(&notes), (10, 2));
}

/// The verifier's findings of `t`, by kind.
fn found(area: &Region, t: &Toolpath, top: f64) -> Vec<(String, Option<MoveRole>, usize)> {
    use crate::verify::{Mode, ToolGeom, VerifyContext, verify};
    let tool = ToolGeom { radius: 5.0, nose_radius: 0.0, flute_len: 30.0, shank_radius: 5.0, shank_len: 40.0, holder_radius: 20.0, holder_len: 60.0 };
    let stock = rect(-35.0, -35.0, 35.0, 35.0);
    // Past the stock the tool may stand: the part ends with it there.
    let Ok(open) = rect(-70.0, -70.0, 70.0, 70.0).difference(&stock).and_then(|o| o.union(area)) else { panic!("open") };
    let cx = VerifyContext { region: &open, stock: Some(&stock), tool: &tool, mode: Mode::Area, stock_top_z: top, clearance_z: 40.0, gouge_tol: 0.01, z_tol: 1e-6, ..Default::default() };
    let kind = |w: &crate::verify::Warning| format!("{w:?}").split(' ').next().unwrap_or_default().to_owned();
    let mut n: std::collections::BTreeMap<String, (Option<MoveRole>, usize)> = std::collections::BTreeMap::new();
    for w in &verify(t, &cx) {
        let role = if let crate::verify::Warning::FeedLinkInStock { at, .. } = w { t.role_of(*at) } else { None };
        n.entry(format!("{} {role:?}", kind(w))).or_insert((role, 0)).1 += 1;
    }
    n.into_iter().map(|(k, (r, n))| (k, r, n)).collect()
}

/// Against the verifier, also over a thin skin of floor: the leads bring no
/// finding that the same plan without them has not. A level lead may cut
/// within the load (DD2); law V1 of this tree reads a lead as a link that
/// may not, so those findings alone are left to the law that reads the load.
#[test]
fn the_verifier_finds_nothing_new_in_a_led_path() {
    for climb in [true, false] {
        for (id, area) in areas() {
            for (what, top) in [("two levels", 10.0), ("a skin of floor", 0.2)] {
                let on = PocketParams { top_z: top, ..params(climb) };
                let off = PocketParams { links: crate::links::Links::PLANAR, ..on };
                let (led, bare) = (found(&area, &made(&area, &on), top), found(&area, &made(&area, &off), top));
                println!("LAWS|{id}|{climb}|{what}|led {led:?}|bare {bare:?}");
                for (kind, _, n) in led.iter().filter(|f| f.1 != Some(MoveRole::Lead)) {
                    let had = bare.iter().find(|b| b.0 == *kind).map_or(0, |b| b.2);
                    assert!(*n <= had, "{id} {climb}, {what}: {kind} {n} times, {had} without leads");
                }
            }
        }
    }
}

/// Under a minimum cutting radius the Auto sizes are its own, and no lead
/// is refused by a wall (DG).
#[test]
fn under_a_minimum_radius_no_wall_refuses_a_lead() {
    for climb in [true, false] {
        for (id, area) in areas() {
            let mut p = params(climb);
            p.links.tune.min_radius = Some(2.0);
            (p.links.approach.arc_radius, p.links.approach.arc_out_radius) = (0.0, 0.0);
            let t = made(&area, &p);
            for (i, _) in leads(&t) {
                let (m, Some(a)) = (&t.moves[i], t.moves[i].arc) else { panic!("{id}: lead {i} is an arc") };
                let rho = (m.from.x - a.center.x).hypot(m.from.y - a.center.y);
                assert!((rho - 1.8).abs() < 2e-3, "{id}: {rho}");
            }
            let wall: Vec<&String> = t.notes.iter().filter(|n| n.contains(why(LeadMiss::Wall))).collect();
            assert!(wall.is_empty(), "{id}: {wall:?}");
        }
    }
}
