//! The posted 2D Adaptive level, read back (2D Adaptive plan 3.7, F27-F29):
//! the path the operation posts - after the arcs, the smoothing and the
//! links - is walked again on a fresh stock, for its worst radial load, and
//! swept exactly, for the reachable stock it leaves. Both are named as
//! advisory warnings; the path is never changed. Provenance: our own
//! design; the contact-angle law of `crate::quality`, the Minkowski sweep
//! of `geo2d::sweep`.
//!
//! The first level is read, and each other one whose walks differ from it;
//! a level nothing walks is a cut too deep at the next. Roles are not read:
//! a link that says it is a cut is measured like one. The work is bounded by counts ([`SAMPLES_MAX`],
//! [`CELLS_MAX`], [`CHORDS_MAX`]), never by a clock; past a bound the
//! reading is named as not made, never passed in silence.

use crate::cl::{Move, MoveKind, MoveRole, Toolpath};
use crate::geo2d::{Point2, Region};
use crate::geometry::Point3;
use crate::quality::{QualitySpec, measure, stock_for};
use crate::verify::{LoadPlace, Warning};

use super::pocket::PocketParams;
use super::pocket_hsm::PLAN_TOL;

/// The most samples the load reading walks (each reads the whole rim).
const SAMPLES_MAX: usize = 150_000;
/// The most cells its stock has.
const CELLS_MAX: f64 = 4e6;
/// The grids tried, in cells a tool diameter, finest first.
const GRIDS: [f64; 3] = [80.0, 60.0, 40.0];
/// The most chords the exact sweep of one level joins.
const CHORDS_MAX: usize = 60_000;
/// The reachable stock left that is named (decision D3): more than both this
/// area (mm2) and this share of the reachable stock. Less is dust of the
/// tessellation and of the arc fit.
const LEFT_AREA: f64 = 1.0;
const LEFT_SHARE: f64 = 1e-3;
/// A strip thinner than this (mm, each side) beside the cut is the arc fit's
/// and the sweep's own chord error, not stock left: `REST_STOCK_FILM`.
const FILM: f64 = super::REST_STOCK_FILM;
/// Arc chord sagitta of the exact sweep (mm), well under [`FILM`].
const SAG: f64 = 0.002;

/// What the operation asked of the level.
#[derive(Clone, Copy, Debug)]
pub struct LevelAsk {
    pub params: PocketParams,
    /// The Trochoidal method's engagement limit (degrees); `None`: the
    /// Spiral's, by `params.optimal_load`.
    pub limit_deg: Option<f64>,
    /// "Do not touch" items cut the area back: what they keep is not stock
    /// left by the plan, so only the load is read.
    pub keep_out: bool,
}

impl LevelAsk {
    /// The side cut, ae/D, the verifier allows a lead of this operation:
    /// the load asked, with the planner's own tolerance.
    #[must_use]
    pub fn lead_load(&self) -> f64 {
        limit_of(self) * (1.0 + PLAN_TOL)
    }
}

/// Every reading of a posted 2D Adaptive `path`: the warning of Auto's descent
/// past the stock, then those of the level `ask` names (`None`: not an op
/// whose level is read).
#[must_use]
pub fn adaptive_readings(path: &Toolpath, region: &Region, stock: Option<&Region>, ask: Option<&LevelAsk>) -> Vec<Warning> {
    let mut out: Vec<Warning> = auto_descent_past_stock(path).into_iter().collect();
    out.extend(ask.into_iter().flat_map(|a| posted_level_warnings(path, region, stock, a)));
    out
}

/// 2D Adaptive plan D10: "Pass starts at" Auto planned from the air past the
/// stock, as its note says ([`super::AUTO_FROM_AIR`]): the advisory warning,
/// at the first descent stated in the air (else the first feed).
fn auto_descent_past_stock(path: &Toolpath) -> Option<Warning> {
    if !path.notes.iter().any(|n| n.contains(super::AUTO_FROM_AIR)) {
        return None;
    }
    let feed = |i: &usize| path.moves.get(*i).is_some_and(|m| m.kind != MoveKind::Rapid);
    let air = |i: &usize| path.role_of(*i) == Some(MoveRole::Descent { in_air: true });
    let n = 0..path.moves.len();
    let at = n.clone().find(|i| feed(i) && air(i)).or_else(|| n.clone().find(feed)).unwrap_or(0);
    Some(Warning::AutoDescentPastStock { at })
}

/// The advisory warnings of the posted level of a 2D Adaptive `path` cut in
/// `region` (the region the verdicts read: with the air of a zone plan) on
/// `stock` (its outline; `None`: the region is all stock).
fn posted_level_warnings(path: &Toolpath, region: &Region, stock: Option<&Region>, ask: &LevelAsk) -> Vec<Warning> {
    let p = &ask.params;
    let at = path.moves.iter().position(|m| m.kind != MoveKind::Rapid).unwrap_or(0);
    let unread = |load: bool, u: Unread| Warning::LevelNotMeasured { at, load, work: u.work, most: u.most };
    let failed = || vec![unread(true, FAILED), unread(false, FAILED)];
    let Ok(zs) = super::equal_steps::cut_levels_for(p.top_z, &p.links.approach, p.bottom_z, p.stepdown) else { return failed() };
    let mat = match stock.filter(|s| !s.is_empty()) {
        Some(s) => region.intersect(s),
        None => Ok(region.clone()),
    };
    let Ok(mat) = mat else { return failed() };
    if mat.is_empty() || zs.is_empty() {
        return Vec::new();
    }
    let mut out: Vec<Warning> = too_deep(path, p.top_z, &zs).into_iter().collect();
    // A level that walks what the first one read does is the same reading;
    // any other (moves lost, moved or relabelled on it) is read itself.
    let mut spent = Spent::default();
    let mut read: Option<Vec<Vec<Point2>>> = None;
    let mut top = p.top_z;
    let (mut stands, mut over, mut unread_left, mut unread_load) = (None, None, None, None);
    for &z in &zs {
        let level = level_moves(path, z, top);
        let above = std::mem::replace(&mut top, z);
        let walks = floor_walks(&level, z);
        if !walks.iter().any(|w| w.len() > 1) {
            continue; // not cut: `too_deep` reads the next one
        }
        if read.as_ref().is_some_and(|r| same_walks(r, &walks)) {
            continue;
        }
        if !ask.keep_out && stands.is_none() && unread_left.is_none() {
            match left(&level, &walks, region, &mat, z, p, &mut spent) {
                Ok(w) => stands = w,
                Err(u) => unread_left = Some(u),
            }
        }
        if over.is_none() && unread_load.is_none() {
            match overload(&level, &mat, (above, z), ask, &mut spent) {
                Ok(o) => over = o,
                Err(u) => unread_load = Some(u),
            }
        }
        read.get_or_insert(walks);
    }
    out.extend(stands);
    out.extend(over.map(|(at, deg, q, load)| {
        let limit = limit_of(ask);
        let limit_deg = ask.limit_deg.unwrap_or_else(|| crate::load::degrees_of_load(limit));
        Warning::EngagementExceeded { at, measured_deg: deg, limit_deg, place: Some(LoadPlace { x_mm: q.x, y_mm: q.y, load, limit }) }
    }));
    out.extend(unread_left.map(|u| unread(false, u)));
    out.extend(unread_load.map(|u| unread(true, u)));
    out
}

/// The work done so far, over all levels read: the budgets are the path's.
#[derive(Default)]
struct Spent {
    samples: usize,
    chords: usize,
}

/// The first place the path goes down by more than a planned level at once:
/// a level of the ladder `zs` that no level feed walks is taken by the next.
fn too_deep(path: &Toolpath, top: f64, zs: &[f64]) -> Option<Warning> {
    let eps = 1e-6;
    let mut above = top;
    let limit = zs.iter().fold(0.0f64, |most, &z| most.max(std::mem::replace(&mut above, z) - z));
    let mut above = top;
    for &z in zs {
        let walked = |m: &Move| m.kind == MoveKind::Feed && (m.from.z - z).abs() <= eps && (m.to.z - z).abs() <= eps;
        let Some(at) = path.moves.iter().position(walked) else { continue };
        if above - z > limit + eps {
            return Some(Warning::CutTooDeep { at, depth_mm: above - z, limit_mm: limit });
        }
        above = z;
    }
    None
}

/// How far (mm) two levels' walks may differ and be the same: the output
/// lattice, each level snapped on its own.
const SAME: f64 = 1e-5;

/// Do `a` and `b` walk the same points in the same order?
fn same_walks(a: &[Vec<Point2>], b: &[Vec<Point2>]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(a, b)| a.len() == b.len() && a.iter().zip(b).all(|(p, q)| (p.x - q.x).hypot(p.y - q.y) <= SAME))
}

/// Why a level was not read: the work it asks for and the most allowed
/// (`0, 0`: its geometry failed).
struct Unread {
    work: usize,
    most: usize,
}

const FAILED: Unread = Unread { work: 0, most: 0 };

/// The moves that cut the level with the floor `z` under `above`: `(index,
/// move)`. A move wholly over it runs on floor cut before; one that goes
/// under it is on its way to a deeper level.
fn level_moves(path: &Toolpath, z: f64, above: f64) -> Vec<(usize, Move)> {
    let eps = 1e-6;
    path.moves
        .iter()
        .enumerate()
        .filter(|(_, m)| {
            let low = m.from.z.min(m.to.z);
            low >= z - eps && low < above - eps
        })
        .map(|(i, m)| (i, *m))
        .collect()
}

/// The load asked (ae/D): the Trochoidal limit's straight wall, or the
/// Spiral's optimal load.
fn limit_of(ask: &LevelAsk) -> f64 {
    ask.limit_deg.map_or(ask.params.optimal_load, |deg| crate::load::load_at_rim(deg, ask.params.tool_diameter, 0.5 * ask.params.tool_diameter))
}

/// The worst load of the level past what was asked: `(move, degrees,
/// place, ae/D)`. It is past it only by more than the reading resolves:
/// the planner's own tolerance ([`PLAN_TOL`]) and one cell of the grid.
fn overload(level: &[(usize, Move)], mat: &Region, (top, z): (f64, f64), ask: &LevelAsk, spent: &mut Spent) -> Result<Option<(usize, f64, Point3, f64)>, Unread> {
    let p = &ask.params;
    let d = p.tool_diameter;
    let Some((lo, hi)) = mat.bounds() else { return Ok(None) };
    let cells = |per: f64| ((hi.x - lo.x + 2.0 * d) * per / d) * ((hi.y - lo.y + 2.0 * d) * per / d);
    let Some(per) = GRIDS.into_iter().find(|&g| cells(g) <= CELLS_MAX) else {
        return Err(Unread { work: cells(GRIDS[2]) as usize, most: CELLS_MAX as usize });
    };
    let spec = QualitySpec { cell: d / per, ..QualitySpec::new(d) };
    let step = (d / 20.0).max(spec.cell);
    // As `measure` steps: every chord of the walk at least once.
    let per_chord = |a: Point3, b: Point3| ((b.x - a.x).hypot(b.y - a.y).hypot(b.z - a.z) / step).ceil().max(1.0) as usize;
    let samples = level
        .iter()
        .filter(|(_, m)| m.kind != MoveKind::Rapid)
        .flat_map(|(_, m)| m.segments3(super::PLAN_SAG))
        .fold(0usize, |n, (a, b)| n.saturating_add(per_chord(a, b)));
    spent.samples = spent.samples.saturating_add(samples);
    if spent.samples > SAMPLES_MAX {
        return Err(Unread { work: spent.samples, most: SAMPLES_MAX });
    }
    let one = Toolpath { moves: level.iter().map(|(_, m)| *m).collect(), ..Toolpath::default() };
    let mut dex = stock_for(mat, top, z, d, &spec).map_err(|_| FAILED)?;
    let q = measure(&one, &mut dex, &spec).map_err(|_| FAILED)?;
    let (load, limit) = (q.max_load(), limit_of(ask));
    if load <= limit * (1.0 + PLAN_TOL) + 1.0 / per {
        return Ok(None);
    }
    // The planar feed the reading peaked on.
    let i = level
        .iter()
        .zip(&q.move_max)
        .filter(|((_, m), _)| m.kind == MoveKind::Feed && (m.from.z - m.to.z).abs() <= 1e-9)
        .find(|(_, deg)| **deg >= q.max_deg)
        .map_or(0, |((i, _), _)| *i);
    Ok(Some((i, q.max_deg, q.max_at, load)))
}

/// The reachable stock the level leaves, where it is over the floor
/// ([`LEFT_AREA`], [`LEFT_SHARE`]).
fn left(level: &[(usize, Move)], cuts: &[Vec<Point2>], region: &Region, mat: &Region, z: f64, p: &PocketParams, spent: &mut Spent) -> Result<Option<Warning>, Unread> {
    let r = 0.5 * p.tool_diameter;
    let off = r + p.stock_to_leave.max(0.0);
    let geo = |_| FAILED;
    // What a cutter centre in the region's own legal area can reach.
    let reach = region.offset(-off).map_err(geo)?.offset(r).map_err(geo)?.intersect(mat).map_err(geo)?;
    let area = reach.area();
    if area <= LEFT_AREA {
        return Ok(None);
    }
    spent.chords = spent.chords.saturating_add(cuts.iter().map(Vec::len).sum());
    if spent.chords > CHORDS_MAX {
        return Err(Unread { work: spent.chords, most: CHORDS_MAX });
    }
    let mut standing = reach;
    for walk in cuts {
        if standing.is_empty() {
            break;
        }
        standing = standing.difference(&Region::sweep(std::slice::from_ref(walk), r + FILM).map_err(geo)?).map_err(geo)?;
    }
    let mm2 = standing.area();
    if mm2 <= LEFT_AREA.max(LEFT_SHARE * area) {
        return Ok(None);
    }
    let Some(worst) = standing.loops().iter().max_by(|a, b| a.area().total_cmp(&b.area())) else { return Ok(None) };
    let at = level.iter().find(|(_, m)| m.kind != MoveKind::Rapid).map_or(0, |(i, _)| *i);
    let c = inside(worst.points());
    Ok(Some(Warning::StockLeftUncut { at, x_mm: c.x, y_mm: c.y, z_mm: z, area_mm2: mm2, share: mm2 / area, tool_mm: p.tool_diameter }))
}

/// The cutter-centre walks on the floor `z` of the level, joined where one
/// move starts on the last one's end.
fn floor_walks(level: &[(usize, Move)], z: f64) -> Vec<Vec<Point2>> {
    let mut out: Vec<Vec<Point2>> = Vec::new();
    let eps = 1e-6;
    for (_, m) in level.iter().filter(|(_, m)| m.kind != MoveKind::Rapid) {
        if m.from.z > z + eps || m.to.z > z + eps {
            // A descent clears its end's disc only.
            if m.to.z <= z + eps {
                out.push(vec![Point2::new(m.to.x, m.to.y)]);
            }
            continue;
        }
        for (a, b) in m.chords(SAG) {
            match out.last_mut() {
                Some(w) if w.last().is_some_and(|q| (q.x - a.x).hypot(q.y - a.y) <= 1e-9) => w.push(b),
                _ => out.push(vec![a, b]),
            }
        }
    }
    out
}

/// A vertex of the piece nearest its mean point: a place on the piece
/// itself, also where it is a crescent.
fn inside(pts: &[Point2]) -> Point2 {
    let n = pts.len().max(1) as f64;
    let c = Point2::new(pts.iter().map(|p| p.x).sum::<f64>() / n, pts.iter().map(|p| p.y).sum::<f64>() / n);
    pts.iter().copied().min_by(|a, b| (a.x - c.x).hypot(a.y - c.y).total_cmp(&(b.x - c.x).hypot(b.y - c.y))).unwrap_or(c)
}

#[cfg(test)]
#[path = "posted_level_tests.rs"]
mod tests;
