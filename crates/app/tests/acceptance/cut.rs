//! One pass over the moves, in order, on the checker's own stock: what each
//! move meets the instant before it cuts. Descents, links and leads are
//! read as swept discs, cuts as the engagement on the cutter's rim.
//! Provenance: the engagement angle of peripheral milling (Altintas,
//! *Manufacturing Automation*, ch. 2), read on a column stock; ours.

use super::fixture::Fixture;
use super::geom::P2;
use super::stock::{CELL, Is, Stock};
use camcraft_app::cl::{Move, MoveKind, MoveRole, Toolpath};

/// How far (mm) stock may reach into the disc of a move that cuts nothing:
/// the film this checker never calls stock ([`FILM`]). The columns are
/// exact at their centres, so the grid adds nothing. The verifier's V1
/// gives 0.02 mm of depth but only its gouge tolerance, 0.01 mm, sideways:
/// what it convicts beyond this shows in the check of the post.
const SKIM: f64 = FILM;

/// A cell this near the disc's edge counts as cut (mm): the gouge tolerance
/// 0.01 mm, the arc fit's and the chords' sagitta, and room for a scallop
/// the next pass cannot see. No stock this thin is "left".
pub const FILM: f64 = 0.05;

/// The longest piece a move is read in (mm), and the most one that also
/// goes along may fall: a piece cuts at its higher end, and stock under
/// this height over a tip is the reading's own stair, not a bite.
const STEP: f64 = 0.25;
const FALL: f64 = 0.005;

/// What a move does, by its shape. The one thing taken from its role is
/// that a level feed is a link; a link that cuts is then a fault, and a
/// cut that is called a lead or nothing at all is still a cut.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Use {
    /// A level feed, its leads included.
    Cut,
    /// A level feed link, on the floor or lifted.
    Link,
    /// A feed that goes down, or up, whatever it is called: the Z part.
    Descent,
    Lift,
    Rapid,
}

pub fn uses(path: &Toolpath) -> Vec<Use> {
    let mut roles = vec![None; path.moves.len()];
    for s in &path.roles {
        roles[s.first..=s.last].fill(Some(s.role));
    }
    path.moves
        .iter()
        .zip(roles)
        .map(|(m, role)| match role {
            _ if m.kind == MoveKind::Rapid => Use::Rapid,
            _ if m.to.z < m.from.z - 1e-9 => Use::Descent,
            _ if m.to.z > m.from.z + 1e-9 => Use::Lift,
            Some(MoveRole::FloorLink | MoveRole::AwayLink) => Use::Link,
            _ => Use::Cut,
        })
        .collect()
}

/// Stock that a move met and should not have, or (a descent) may have.
#[derive(Clone, Copy, Debug)]
pub struct Bite {
    pub at: usize,
    pub p: P2,
    /// How far it stands over the move's lowest tip, and reaches in from
    /// the rim.
    pub over: f64,
    pub into: f64,
}

/// An engagement over the limit, over a contiguous length of cut.
#[derive(Clone, Copy, Debug)]
pub struct Over {
    pub at: usize,
    pub p: P2,
    pub length: f64,
    /// The worst load in it, ae/D.
    pub load: f64,
}

pub struct CutLog {
    /// Links and rapids that met stock, worst sample of each.
    pub links: Vec<Bite>,
    /// The furthest a film under [`SKIM`] reached into one of them (mm).
    pub skim: f64,
    /// Descents and lifts that met stock.
    pub descents: Vec<Bite>,
    /// The descents of `descents` that had no other way in (A6): in a
    /// closed pocket, before anything is cut at that height or under it.
    pub entries: Vec<usize>,
    /// Per move: the engagement of each piece of a cut, in order.
    pub loads: Vec<Vec<f64>>,
    /// Every contiguous stretch over the limit.
    pub over: Vec<Over>,
    pub peak: f64,
    pub cut_length: f64,
    /// Per cell: a feed at the floor passed within r + [`FILM`].
    pub floored: Vec<bool>,
    pub stock: Stock,
    /// Cuts in stock that stands over the stepdown: how many, the first
    /// place, and how tall it stands there.
    pub deep: usize,
    pub deepest: Option<Bite>,
    /// Per move: does the disc stand clear of all stock at its start? One
    /// more for the end of the path.
    pub clear: Vec<bool>,
    /// The length cut with the stock on the right hand, and on the left
    /// only (a climb cut has it on the right).
    pub climb: f64,
    pub against: f64,
}

/// `m` as straight pieces of at most [`STEP`].
pub fn pieces(m: &Move) -> Vec<([f64; 3], [f64; 3])> {
    let mut out = Vec::new();
    for (a, b) in m.segments3(0.002) {
        let (along, fall) = ((b.x - a.x).hypot(b.y - a.y), (b.z - a.z).abs());
        let stairs = if along > 1e-9 { fall / FALL } else { 0.0 };
        let n = (along.max(fall) / STEP).max(stairs).ceil().max(1.0);
        let on = |k: f64| [a.x + (b.x - a.x) * k / n, a.y + (b.y - a.y) * k / n, a.z + (b.z - a.z) * k / n];
        out.extend((0..n as usize).map(|k| (on(k as f64), on(k as f64 + 1.0))));
    }
    out
}

/// The load (ae/D) at `p`, heading `dir`, at plane `z`: the arcs of the
/// front half of the rim that stand in stock. The part beside a strip
/// of stock carries the arc on to the cutter's side, as the wall the strip
/// stands on does; the part alone loads nothing.
pub fn load_at(s: &Stock, p: P2, dir: P2, z: f64, r: f64) -> f64 {
    const N: usize = 360;
    let rim = r + CELL;
    let base = dir.1.atan2(dir.0) - std::f64::consts::FRAC_PI_2;
    let on: Vec<Is> = (0..N)
        .map(|k| {
            let a = base + (k as f64 + 0.5) * std::f64::consts::PI / N as f64;
            s.at((p.0 + rim * a.cos(), p.1 + rim * a.sin()), z)
        })
        .collect();
    // The load of an arc of `n` samples; two arcs, on both sides, add up.
    let of = |n: usize| {
        let phi = n as f64 * std::f64::consts::PI / N as f64;
        ((r - rim * phi.cos()) / (2.0 * r)).max(0.0)
    };
    let (mut sum, mut k) = (0.0, 0usize);
    while k < N {
        if on[k] == Is::Open {
            k += 1;
            continue;
        }
        let end = (k..N).find(|&i| on[i] == Is::Open).unwrap_or(N);
        let run = &on[k..end];
        if let (Some(a), Some(b)) = (run.iter().position(|&i| i == Is::Stock), run.iter().rposition(|&i| i == Is::Stock)) {
            let a = if k == 0 { 0 } else { a };
            let b = if end == N { run.len() - 1 } else { b };
            sum += of(b - a + 1);
        }
        k = end;
    }
    sum.min(1.0)
}

/// The stock on the right and on the left of a cut (ae/D).
fn hands(s: &Stock, p: P2, dir: P2, z: f64, r: f64) -> (f64, f64) {
    let base = dir.1.atan2(dir.0) - std::f64::consts::FRAC_PI_2;
    let on = |k: usize| {
        let a = base + (k as f64 + 0.5) * std::f64::consts::PI / 60.0;
        s.at((p.0 + (r + CELL) * a.cos(), p.1 + (r + CELL) * a.sin()), z) == Is::Stock
    };
    let count = |it: &mut dyn Iterator<Item = usize>| it.filter(|&k| on(k)).count() as f64 / 30.0;
    (count(&mut (0..30)), count(&mut (30..60)))
}

/// The steepest way down in stock: the helix law of one turn for each
/// helix diameter of drop, 1 in pi (17.7 deg), whatever the radius.
const STEEPEST: f64 = std::f64::consts::FRAC_1_PI + 0.002;

/// Is `m`, which goes down in the stock of a closed pocket, a helix or ramp
/// as asked for: not steep, and all of it within the helix's diameter of
/// `way`, where the way in starts? Its orbit, if it has one.
#[allow(clippy::option_option)]
fn entry(f: &Fixture, m: &Move, way: P2) -> Option<Option<(P2, f64)>> {
    let segs = m.segments3(0.0005);
    let along: f64 = segs.iter().map(|(a, b)| (b.x - a.x).hypot(b.y - a.y)).sum();
    let far = |p: &camcraft_app::geometry::Point3| (p.x - way.0).hypot(p.y - way.1) > 2.0 * f.helix_radius + 0.02;
    if m.from.z - m.to.z > STEEPEST * along || segs.iter().any(|(a, b)| far(a) || far(b)) {
        return None;
    }
    let orbit = m.arc.map(|a| ((a.center.x, a.center.y), (m.from.x - a.center.x).hypot(m.from.y - a.center.y)));
    orbit.is_none_or(|(_, r)| r <= f.helix_radius + 0.01).then_some(orbit)
}

/// Run `path` through the stock of `f`; `limit` is the load (ae/D) a
/// stretch of cut is recorded over.
pub fn run(f: &Fixture, path: &Toolpath, limit: f64) -> CutLog {
    let r = f.r();
    let stock = Stock::of(f);
    let floored = vec![false; stock.cells()];
    let mut log = CutLog { links: Vec::new(), skim: 0.0, descents: Vec::new(), entries: Vec::new(), loads: vec![Vec::new(); path.moves.len()], over: Vec::new(), peak: 0.0, cut_length: 0.0, floored, stock, deep: 0, deepest: None, clear: Vec::new(), climb: 0.0, against: 0.0 };
    let sustained = 0.25 * f.tool_d;
    let mut gap = 0.0;
    let uses = uses(path);
    // A bore's own orbit: a helix in stock loads the whole rim by design.
    // It ends with its level, and is no wider than the helix asked for.
    let mut bores: Vec<(P2, f64, f64)> = Vec::new();
    // The lowest cut made so far inside the closed pocket.
    let mut opened = f64::INFINITY;
    let mut way: Option<P2> = None;
    let mut stretch: Option<Over> = None;
    for (i, (m, u)) in path.moves.iter().zip(&uses).enumerate() {
        let mut bite: Option<Bite> = None;
        let start = (m.from.x, m.from.y);
        log.clear.push(log.stock.met(start, start, r, m.from.z + FALL).is_none_or(|s| s.into <= SKIM));
        let floor = m.from.z.min(m.to.z);
        for ([ax, ay, az], [bx, by, bz]) in pieces(m) {
            let (a, b, low) = ((ax, ay), (bx, by), az.min(bz));
            if low > f.top {
                continue;
            }
            if *u == Use::Cut {
                let (mid, dir) = ((0.5 * (ax + bx), 0.5 * (ay + by)), (bx - ax, by - ay));
                let len = dir.0.hypot(dir.1);
                let bored = bores.iter().any(|&(c, rr, z)| (z - low).abs() < 1e-6 && (mid.0 - c.0).hypot(mid.1 - c.1) <= rr + 1e-6);
                let load = if len > 1e-9 && !bored { load_at(&log.stock, mid, dir, low, r) } else { 0.0 };
                log.peak = log.peak.max(load);
                log.loads[i].push(load);
                if (load > 0.0 || bored) && !f.air_owed(mid) {
                    opened = opened.min(low);
                    way = None;
                }
                log.cut_length += if load > 0.0 { len } else { 0.0 };
                if let Some(m) = log.stock.met(a, b, r, low + f.stepdown + 0.01).filter(|m| m.into > CELL) {
                    log.deep += 1;
                    log.deepest.get_or_insert(Bite { at: i, p: m.p, over: m.over + f.stepdown + 0.01, into: m.into });
                }
                if load > 0.0 {
                    let (on, from) = (hands(&log.stock, mid, dir, low, r), CELL / f.tool_d);
                    log.climb += if on.0 > from { len } else { 0.0 };
                    log.against += if on.0 <= from && on.1 > from { len } else { 0.0 };
                }
                if load > limit {
                    gap = 0.0;
                    let s = stretch.get_or_insert(Over { at: i, p: mid, length: 0.0, load });
                    s.length += len;
                    if load > s.load {
                        (s.at, s.p, s.load) = (i, mid, load);
                    }
                } else {
                    // A short drop under the limit does not end a stretch.
                    gap += len;
                    if gap >= sustained {
                        log.over.extend(stretch.take());
                    }
                }
            } else if let Some(m) = log.stock.met(a, b, r, low + FALL) {
                let over = m.over + low + FALL - floor;
                if m.into <= SKIM {
                    log.skim = if *u == Use::Link { log.skim.max(m.into) } else { log.skim };
                } else if bite.is_none_or(|w| if matches!(u, Use::Descent | Use::Lift) { over > w.over } else { (m.into, over) > (w.into, w.over) }) {
                    bite = Some(Bite { at: i, p: m.p, over, into: m.into });
                }
            }
            if *u != Use::Rapid {
                // Straight down, the disc at the lower end is exact.
                let depth = if a == b { low } else { az.max(bz) };
                log.stock.cut(a, b, r, depth);
                if depth <= f.bottom + 1e-6 {
                    let mut runs = Vec::new();
                    log.stock.swept(a, b, r + FILM, |c| runs.push(c));
                    runs.into_iter().for_each(|c| log.floored[c].fill(true));
                }
            }
        }
        if *u != Use::Cut {
            log.over.extend(stretch.take());
        }
        match (u, bite) {
            (Use::Descent | Use::Lift, Some(b)) => {
                log.descents.push(b);
                if *u == Use::Lift || f.air_owed(b.p) || opened <= m.to.z + 1e-6 {
                    continue;
                }
                let from = *way.get_or_insert(start);
                if let Some(orbit) = entry(f, m, from) {
                    log.entries.push(i);
                    bores.extend(orbit.map(|(c, rr)| (c, rr, m.to.z)));
                }
            }
            (_, Some(b)) => log.links.push(b),
            (_, None) => {}
        }
    }
    log.over.extend(stretch);
    let end = path.moves.last().map_or((0.0, 0.0, f.top), |m| (m.to.x, m.to.y, m.to.z));
    log.clear.push(log.stock.met((end.0, end.1), (end.0, end.1), r, end.2 + FALL).is_none_or(|s| s.into <= SKIM));
    log
}
