//! The checker (A10): what the posted path of a fixture must hold, each law
//! a named check with a verdict of its own. It reads the fixture's polygons
//! and the moves, never the planner's regions, raster or notes (but for the
//! one check that asks which strategy ran).
//! Provenance: our own acceptance laws, 2D Adaptive plan A10, A6, DA, DB.

use super::cut::{self, CutLog, Use};
use super::fixture::Fixture;
use super::geom::{P2, edges, seg_seg};
use super::lead_law;
use super::leads::{self, Want};
use super::run::{Made, NcMove};
use super::shape;
use super::stock::{CELL, Z_EPS};
use camcraft_app::cl::{MoveRole, Toolpath};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Check {
    /// No cutter centre within r of the part, none under the floor.
    PartClear,
    /// Reachable stock left is under the D3 floor.
    AreaLeft,
    /// The Adaptive plan cut it, not the Offset rings.
    Strategy,
    /// Sustained engagement at or under the target and its margin.
    Load,
    /// The Z part (a descent, a landing, a lift) meets no stock, but for
    /// the one way into a closed pocket's level (DD1, A6).
    DescentInAir,
    /// No stock under a link or a rapid, and no cut that is called a lead.
    LinkClear,
    /// A tangent arc onto each walk that owes one, engaged from nothing up
    /// to the target at most (DD2), and the upright arc before it (DD6).
    LeadIn,
    /// The same off each walk, read backwards (DD4).
    LeadOut,
    /// No pass turns tighter than the setting; a lead has its own radius.
    MinRadius,
    /// Cuts at the cut feed, links at the link feed.
    Feeds,
    /// Nothing holds the post, and it writes the path's own moves.
    Post,
}

pub const CHECKS: [Check; 11] = [
    Check::PartClear,
    Check::AreaLeft,
    Check::Strategy,
    Check::Load,
    Check::DescentInAir,
    Check::LinkClear,
    Check::LeadIn,
    Check::LeadOut,
    Check::MinRadius,
    Check::Feeds,
    Check::Post,
];

#[derive(Clone, Debug, PartialEq)]
pub enum Verdict {
    /// Holds; what was measured, so that an empty reading shows.
    Pass(String),
    Fail(String),
    /// The path or the fixture gives nothing to judge it by.
    NotJudged(String),
}

/// What a stretch may read over the target load: the planner's own margin
/// (`machining2d::PLAN_TOL`, 5% of the target) and one grid cell of rim.
pub fn load_limit(f: &Fixture) -> f64 {
    f.target() * 1.05 + CELL / f.tool_d
}

/// "Sustained" (mm): a quarter of the diameter. A shorter stretch is the
/// rim sample crossing a facet or a scallop of the pass before.
pub fn sustained(f: &Fixture) -> f64 {
    0.25 * f.tool_d
}

/// The overload no cut may read however short: the planner's own cap, 2.0
/// times the target (`OVERLOAD_CAP`, decision D5), and the cell.
fn peak_limit(f: &Fixture) -> f64 {
    2.0 * f.target() + CELL / f.tool_d
}

fn want(f: &Fixture, onto: bool) -> Want {
    let (radius, rise) = if onto { (f.asks.lead_in, f.asks.rise_in) } else { (f.asks.lead_out, f.asks.rise_out) };
    Want { radius, straight: lead_law::straight(radius, f.asks.min_radius), rise, limit: load_limit(f), none: CELL / f.tool_d, widest: f.tool_d }
}

/// The D3 floor (mm^2) for `reachable` mm^2: 1 mm^2 or 0.1%, the larger.
pub fn left_floor(reachable: f64) -> f64 {
    (0.001 * reachable).max(1.0)
}

/// Position slack (mm) at the wall: the verifier's gouge tolerance 0.01 mm
/// and the micron lattice of the posted words.
const WALL_TOL: f64 = 0.012;

/// Every verdict on `m`, in [`CHECKS`]' order.
pub fn judge(f: &Fixture, m: &Made) -> Vec<(Check, Verdict)> {
    let path = &m.path;
    let uses = cut::uses(path);
    let log = cut::run(f, path, load_limit(f));
    let [on, off] = [true, false].map(|onto| leads::read(path, &uses, &log, onto, &want(f, onto)));
    // An arc is let off the least turn only where a lead radius is asked,
    // and then only the one arc at a walk's end that is that lead.
    let mut leads = Vec::new();
    for (r, asked) in [(&on, f.asks.lead_in), (&off, f.asks.lead_out)] {
        leads.extend(r.flat.iter().filter(|_| asked.is_some()).copied());
    }
    CHECKS
        .iter()
        .map(|&c| {
            let v = match c {
                Check::PartClear => part_clear(f, path, &uses),
                Check::AreaLeft => area_left(f, &log),
                Check::Strategy => strategy(m),
                Check::Load => load(f, &log),
                Check::DescentInAir => descents(&log, &uses),
                Check::LinkClear => links(path, &log, &uses, &[&on.arcs[..], &off.arcs[..]].concat()),
                Check::LeadIn => lead_law::judge(&on, &want(f, true), &m.named, true),
                Check::LeadOut => lead_law::judge(&off, &want(f, false), &m.named, false),
                Check::MinRadius => min_radius(f, path, &uses, &leads),
                Check::Feeds => feeds(f, path, &uses, &[&on.upright[..], &off.upright[..]].concat()),
                Check::Post => post(m),
            };
            (c, v)
        })
        .collect()
}

fn place(p: P2) -> String {
    format!("X{:.2} Y{:.2}", p.0, p.1)
}

fn part_clear(f: &Fixture, path: &Toolpath, uses: &[Use]) -> Verdict {
    if !uses.contains(&Use::Cut) {
        return Verdict::Fail("no cutting move".into());
    }
    let (mut worst, mut low) = ((f64::INFINITY, 0usize, (0.0, 0.0)), None);
    for (i, m) in path.moves.iter().enumerate() {
        if m.to.z < f.bottom - 1e-6 {
            low.get_or_insert((i, m.to.z));
        }
        if m.from.z.min(m.to.z) >= f.top - 1e-9 {
            continue;
        }
        for (a, b) in m.segments3(0.002) {
            let (a, b) = ((a.x, a.y), (b.x, b.y));
            let d = f.walls().into_iter().flat_map(edges).map(|(p, q)| seg_seg(a, b, p, q)).fold(f64::INFINITY, f64::min);
            let d = if f.in_wall(a) { 0.0 } else { d };
            if d < worst.0 {
                worst = (d, i, a);
            }
        }
    }
    if let Some((i, z)) = low {
        return Verdict::Fail(format!("move {i} goes to Z{z:.3}, under the floor Z{:.3}", f.bottom));
    }
    let (d, i, p) = worst;
    let said = format!("nearest centre {d:.3} mm off the part (r {:.3}), move {i} at {}", f.r(), place(p));
    if d < f.r() - WALL_TOL { Verdict::Fail(said) } else { Verdict::Pass(said) }
}

fn area_left(f: &Fixture, log: &CutLog) -> Verdict {
    let s = &log.stock;
    let reach = s.reach(f, f.r(), f.asks.min_radius);
    let outline = f.stock_outline();
    let asked: Vec<usize> = (0..s.cells())
        .filter(|&i| reach[i] && !f.in_wall(s.center(i)) && f.picked(s.center(i)) && super::geom::inside(&outline, s.center(i)))
        .collect();
    let left: Vec<usize> = asked.iter().copied().filter(|&i| s.top(i) > f.bottom + Z_EPS && !log.floored[i]).collect();
    let mm2 = |n: usize| n as f64 * CELL * CELL;
    let (all, rest) = (mm2(asked.len()), mm2(left.len()));
    let floor = left_floor(all);
    let mid = left.iter().map(|&i| s.center(i)).fold((0.0, 0.0), |c, p| (c.0 + p.0, c.1 + p.1));
    let n = left.len().max(1) as f64;
    let near = left.iter().map(|&i| s.center(i)).min_by(|a, b| {
        let d = |p: &P2| (p.0 - mid.0 / n).hypot(p.1 - mid.1 / n);
        d(a).total_cmp(&d(b))
    });
    let said = format!(
        "{rest:.2} of {all:.0} mm2 reachable stock left ({:.2}%, floor {floor:.2} mm2){}",
        100.0 * rest / all.max(1e-9),
        near.map(|p| format!(", about {}", place(p))).unwrap_or_default()
    );
    if all <= 0.0 || rest > floor { Verdict::Fail(said) } else { Verdict::Pass(said) }
}

fn strategy(m: &Made) -> Verdict {
    let n = camcraft_app::machining2d::rings_fallbacks(&m.path.notes);
    let why = m.path.notes.iter().find(|n| n.contains(camcraft_app::machining2d::RINGS_FALLBACK));
    match (n, m.warnings.iter().find(|(w, _)| w.starts_with("StrategyFallback"))) {
        (0, None) => Verdict::Pass("the Adaptive plan".into()),
        (_, w) => Verdict::Fail(format!("Offset rings fallback: {}", why.or(w.map(|(w, _)| w)).cloned().unwrap_or_default())),
    }
}

fn load(f: &Fixture, log: &CutLog) -> Verdict {
    let (limit, cap) = (load_limit(f), peak_limit(f));
    let long: Vec<_> = log.over.iter().filter(|o| o.length > sustained(f)).collect();
    let head = format!("target {:.1}% D, peak {:.1}%, {:.0} mm in cut", 100.0 * f.target(), 100.0 * log.peak, log.cut_length);
    if log.cut_length <= 0.0 {
        return Verdict::NotJudged("nothing cuts".into());
    }
    let worst = long.iter().copied().chain(log.over.iter().filter(|o| o.load > cap)).max_by(|a, b| a.load.total_cmp(&b.load));
    match worst {
        Some(o) => Verdict::Fail(format!(
            "{head}; {} stretch(es) over {:.1}% for over {:.1} mm ({:.0} mm in all); the worst {:.1}% for {:.1} mm, move {} at {}",
            long.len(),
            100.0 * limit,
            sustained(f),
            long.iter().fold(0.0, |s, o| s + o.length),
            100.0 * o.load,
            o.length,
            o.at,
            place(o.p)
        )),
        None => Verdict::Pass(head),
    }
}

fn descents(log: &CutLog, uses: &[Use]) -> Verdict {
    let bad: Vec<_> = log.descents.iter().filter(|b| !log.entries.contains(&b.at)).collect();
    let n = uses.iter().filter(|u| matches!(u, Use::Descent | Use::Lift)).count();
    match bad.first() {
        Some(b) => Verdict::Fail(format!("{} of {n} descent and lift moves meet stock; move {} meets {:.2} mm of it, {:.2} mm in from the rim, at {}", bad.len(), b.at, b.over, b.into, place(b.p))),
        None if n == 0 => Verdict::NotJudged("no Z part on this path".into()),
        None => Verdict::Pass(format!("{n} descent and lift moves, {} the way into a closed pocket", log.entries.len())),
    }
}

fn links(path: &Toolpath, log: &CutLog, uses: &[Use], arcs: &[usize]) -> Verdict {
    if path.roles.is_empty() {
        return Verdict::NotJudged("the path states no roles: a link cannot be told from a cut".into());
    }
    let called = path.roles.iter().filter(|s| s.role == MoveRole::Lead).flat_map(|s| s.first..=s.last);
    let lie = |&i: &usize| uses[i] == Use::Cut && !arcs.contains(&i) && log.loads[i].iter().any(|&l| l > 0.01);
    if let Some(i) = called.clone().find(lie) {
        return Verdict::Fail(format!("{} cuts are called leads, the first: move {i}", called.filter(lie).count()));
    }
    let n = uses.iter().filter(|u| **u == Use::Link).count();
    match log.links.iter().max_by(|a, b| a.into.total_cmp(&b.into)) {
        Some(b) => Verdict::Fail(format!("{} links or rapids meet stock; the worst {:.2} mm in from the rim and {:.2} mm tall, move {} ({:?}) at {}", log.links.len(), b.into, b.over, b.at, uses[b.at], place(b.p))),
        None => Verdict::Pass(format!("{n} link moves; a film reaches {:.3} mm into one at most", log.skim)),
    }
}

fn min_radius(f: &Fixture, path: &Toolpath, uses: &[Use], leads: &[usize]) -> Verdict {
    let Some((r, i)) = shape::tightest(path, uses, leads) else { return Verdict::NotJudged("nothing turns".into()) };
    let said = format!("the tightest turn has radius {r:.3} mm, move {i}");
    match f.asks.min_radius {
        None => Verdict::NotJudged(format!("no radius asked; {said}")),
        // 5%: the chord a turn is read on, on micron words.
        Some(want) if r < 0.95 * want => Verdict::Fail(format!("{said}, {want:.3} asked")),
        Some(want) => Verdict::Pass(format!("{said}, {want:.3} asked")),
    }
}

fn feeds(f: &Fixture, path: &Toolpath, uses: &[Use], upright: &[usize]) -> Verdict {
    let wrong = |u: Use, want: f64| {
        path.moves.iter().zip(uses).enumerate().filter(|(_, (_, x))| **x == u).find(|(_, (m, _))| m.feed.is_none_or(|v| (v - want).abs() > 0.5)).map(|(i, (m, _))| (i, m.feed))
    };
    if let Some((i, v)) = wrong(Use::Cut, f.feed) {
        return Verdict::Fail(format!("cut move {i} at {v:?} mm/min, {:.0} asked", f.feed));
    }
    // The upright arc runs at the cut feed (DD6).
    if let Some(&i) = upright.iter().find(|&&i| path.moves[i].feed.is_none_or(|v| (v - f.feed).abs() > 0.5)) {
        return Verdict::Fail(format!("upright arc move {i} at {:?} mm/min, {:.0} asked", path.moves[i].feed, f.feed));
    }
    let links = uses.iter().filter(|u| **u == Use::Link).count();
    let Some(want) = f.asks.link_feed else { return Verdict::NotJudged(format!("no link feed asked; {links} feed links, cuts at {:.0}", f.feed)) };
    match wrong(Use::Link, want) {
        _ if path.roles.is_empty() => Verdict::NotJudged("the path states no roles".into()),
        Some((i, v)) => Verdict::Fail(format!("link move {i} at {v:?} mm/min, {want:.0} asked")),
        None => Verdict::Pass(format!("{links} links at {want:.0}, cuts at {:.0}", f.feed)),
    }
}

fn post(m: &Made) -> Verdict {
    let held: Vec<&String> = m.warnings.iter().filter(|(_, b)| *b).map(|(w, _)| w).collect();
    match (&m.post, held.first()) {
        (_, Some(w)) => Verdict::Fail(format!("{} warnings hold the post, the first: {w}", held.len())),
        (Err(why), None) => Verdict::Fail(format!("the post gate refuses: {}", why.lines().next().unwrap_or(""))),
        (Ok(nc), None) => match nc_fault(&m.path, nc) {
            Some(why) => Verdict::Fail(why),
            None => Verdict::Pass(format!("{} posted moves are the path's own", nc.len())),
        },
    }
}

/// Where the posted program leaves the path: each feed of `path` must be a
/// posted feed move to that point at that feed, in order.
pub fn nc_fault(path: &Toolpath, nc: &[NcMove]) -> Option<String> {
    let mut at = 0;
    for (i, m) in path.moves.iter().enumerate().filter(|(_, m)| m.kind != camcraft_app::cl::MoveKind::Rapid) {
        let near = |n: &NcMove| !n.rapid && (n.to[0] - m.to.x).hypot(n.to[1] - m.to.y).max((n.to[2] - m.to.z).abs()) < 0.002 && m.feed.is_some_and(|f| (f - n.feed).abs() < 0.5);
        match nc[at..].iter().position(near) {
            Some(k) => at += k + 1,
            None => return Some(format!("path move {i} to {} Z{:.3} at {:?} mm/min is not in the posted program", place((m.to.x, m.to.y)), m.to.z, m.feed)),
        }
    }
    None
}
