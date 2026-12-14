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
use super::post;
use super::run::Made;
use super::shape;
use super::stock::{CELL, Z_EPS};
use camcraft_app::cl::{MoveKind, MoveRole, Toolpath};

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
    Want { radius, rise, limit: load_limit(f), none: CELL / f.tool_d, widest: f.tool_d }
}

/// The D3 floor (mm^2) for `reachable` mm^2: 1 mm^2 or 0.1%, the larger.
pub fn left_floor(reachable: f64) -> f64 {
    (0.001 * reachable).max(1.0)
}

/// Position slack (mm) at the wall: the verifier's gouge tolerance 0.01 mm
/// and the micron lattice of the posted words.
pub const WALL_TOL: f64 = 0.012;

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
                Check::DescentInAir => descents(path, &log, &uses),
                Check::LinkClear => links(f, path, &log, &uses, &[&on.arcs[..], &off.arcs[..]].concat()),
                Check::LeadIn => lead_law::judge(f, &on, &want(f, true), &m.named, true),
                Check::LeadOut => lead_law::judge(f, &off, &want(f, false), &m.named, false),
                Check::MinRadius => min_radius(f, path, &uses, &leads),
                Check::Feeds => feeds(f, path, &uses, &[&on.upright[..], &off.upright[..]].concat()),
                Check::Post => post::judge(f, m),
            };
            (c, v)
        })
        .collect()
}

pub fn place(p: P2) -> String {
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
        for (a, b) in m.segments3(0.002) {
            // Only the stretch of it under the part's top.
            let under = |z: f64| f.top - 1e-9 - z;
            let (ua, ub) = (under(a.z), under(b.z));
            if ua <= 0.0 && ub <= 0.0 {
                continue;
            }
            let at = |t: f64| (a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
            let cross = ua / (ua - ub);
            let (a, b) = (at(if ua < 0.0 { cross } else { 0.0 }), at(if ub < 0.0 { cross } else { 1.0 }));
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
    let said = format!("nearest centre {d:.3} mm off the part ({:.3} asked), move {i} at {}", f.off(), place(p));
    if d < f.off() - WALL_TOL { Verdict::Fail(said) } else { Verdict::Pass(said) }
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
    if let Some(b) = log.deepest {
        return Verdict::Fail(format!("{head}; {} pieces of cut in stock taller than the stepdown {:.2}, the first: {:.2} mm, move {} at {}", log.deep, f.stepdown, b.over, b.at, place(b.p)));
    }
    if log.against > AGAINST * log.cut_length {
        return Verdict::Fail(format!("{head}; {:.0} mm cut the other way, {} asked", log.against, if f.climb { "climb" } else { "conventional" }));
    }
    let all = log.over.iter().fold(0.0, |s, o| s + o.length);
    let head = format!("{head}, {all:.1} mm over {:.1}% in all, {:.1} mm cut the other way", 100.0 * limit, log.against);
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
        None if all > (OVER * log.cut_length).max(sustained(f)) => Verdict::Fail(format!("{head}; {} short stretches, {:.1} mm allowed", log.over.len(), (OVER * log.cut_length).max(sustained(f)))),
        None => Verdict::Pass(head),
    }
}

/// The share of the cut that may read over the limit in short stretches,
/// and the share that may be cut the other way than asked (the ends of a
/// pass, where the stock wraps round the cutter).
const OVER: f64 = 0.005;
const AGAINST: f64 = 0.05;

fn descents(path: &Toolpath, log: &CutLog, uses: &[Use]) -> Verdict {
    // A feed cuts on from where a rapid ends: the rapid came down to it.
    let dives = |i: &usize| uses[*i] == Use::Rapid && path.moves[*i].to.z < path.moves[*i].from.z - 1e-9 && uses.get(i + 1) == Some(&Use::Cut);
    if let Some(i) = (0..uses.len()).find(dives) {
        return Verdict::Fail(format!("rapid move {i} goes down to the height of the cut, Z{:.3}", path.moves[i].to.z));
    }
    let bad: Vec<_> = log.descents.iter().filter(|b| !log.entries.contains(&b.at)).collect();
    let n = uses.iter().filter(|u| matches!(u, Use::Descent | Use::Lift)).count();
    match bad.first() {
        Some(b) => Verdict::Fail(format!("{} of {n} descent and lift moves meet stock; move {} meets {:.2} mm of it, {:.2} mm in from the rim, at {}", bad.len(), b.at, b.over, b.into, place(b.p))),
        None if n == 0 => Verdict::NotJudged("no Z part on this path".into()),
        None => Verdict::Pass(format!("{n} descent and lift moves, {} the way into a closed pocket", log.entries.len())),
    }
}

fn links(f: &Fixture, path: &Toolpath, log: &CutLog, uses: &[Use], arcs: &[usize]) -> Verdict {
    if path.roles.is_empty() {
        return Verdict::NotJudged("the path states no roles: a link cannot be told from a cut".into());
    }
    let mut bare = path.moves.iter().enumerate().filter(|(i, m)| m.kind != MoveKind::Rapid && path.role_of(*i).is_none());
    if let Some((i, _)) = bare.next() {
        return Verdict::Fail(format!("{} feed moves have no role, the first: move {i}", 1 + bare.count()));
    }
    let turns = [f.asks.min_radius, f.asks.lead_in, f.asks.lead_out].into_iter().flatten().fold(f64::INFINITY, f64::min);
    let sharp = if turns.is_finite() { 0.95 * turns } else { leads::SHARP };
    let idle = leads::idle(path, uses, log, CELL / f.tool_d, f.r(), sharp);
    if let Some((i, len)) = idle.first() {
        return Verdict::Fail(format!("{} links are called cuts, the first: {len:.1} mm with a corner that cut nothing, up to move {i}", idle.len()));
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

/// The radius a path is read up to where none is asked (mm).
const READ_TO: f64 = 2.0;

fn min_radius(f: &Fixture, path: &Toolpath, uses: &[Use], leads: &[usize]) -> Verdict {
    let found = shape::tightest(path, uses, leads, f.asks.min_radius.unwrap_or(READ_TO));
    let said = found.map(|(r, i)| format!("the tightest turn has radius {r:.3} mm, move {i}"));
    match (f.asks.min_radius, said) {
        (None, said) => Verdict::NotJudged(format!("no radius asked; {}", said.unwrap_or_else(|| format!("no turn under {READ_TO} mm")))),
        // 5%: what the stretches and the chords of a turn at the limit err.
        (Some(want), Some(said)) if found.is_some_and(|(r, _)| r < 0.95 * want) => Verdict::Fail(format!("{said}, {want:.3} asked")),
        (Some(want), said) => Verdict::Pass(format!("{}, {want:.3} asked", said.unwrap_or_else(|| "no tighter turn".into()))),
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
    let ramp = |m: &camcraft_app::cl::Move| m.from.z - m.to.z <= super::cut::STEEPEST * (m.to.x - m.from.x).hypot(m.to.y - m.from.y);
    // Every other Z part: down at the plunge feed, up at any feed asked.
    for (i, m) in path.moves.iter().enumerate().filter(|(i, _)| !upright.contains(i)) {
        let ok: &[Option<f64>] = match uses[i] {
            // A ramp (the entry slope rule) with no ramp feed asked runs at the cut feed.
            Use::Descent if ramp(m) => &[Some(f.plunge_feed), Some(f.feed)],
            Use::Descent => &[Some(f.plunge_feed)],
            Use::Lift => &[Some(f.plunge_feed), Some(f.feed), f.asks.link_feed],
            _ => continue,
        };
        if !ok.iter().flatten().any(|v| m.feed.is_some_and(|w| (v - w).abs() < 0.5)) {
            return Verdict::Fail(format!("Z move {i} ({:?}) at {:?} mm/min, {:.0} asked", uses[i], m.feed, f.plunge_feed));
        }
    }
    let links = uses.iter().filter(|u| **u == Use::Link).count();
    let Some(want) = f.asks.link_feed else { return Verdict::NotJudged(format!("no link feed asked; {links} feed links, cuts at {:.0}", f.feed)) };
    match wrong(Use::Link, want) {
        _ if path.roles.is_empty() => Verdict::NotJudged("the path states no roles".into()),
        Some((i, v)) => Verdict::Fail(format!("link move {i} at {v:?} mm/min, {want:.0} asked")),
        None => Verdict::Pass(format!("{links} links at {want:.0}, cuts at {:.0}", f.feed)),
    }
}
