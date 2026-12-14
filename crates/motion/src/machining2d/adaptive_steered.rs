//! Seam-map step 4 (reports/seam-map.md §7): the steered adaptive op. The
//! `steer` planner's plan is mapped to the ladder's `Planned` (each loop's
//! cut, taper and way-back, each link a `Return`), posted through
//! `pocket_over_planned`, and gated with the steer's own gates (turn,
//! crossing, load, left stock, move budget). Refused by name where the
//! mapper has no `Return` for the plan, never emitted wrong.
//! Provenance: our own design (reports/seam-map.md, the steer planner), the
//! public machining handbooks' account of adaptive clearing and the public
//! G-code standards; no third-party code.

use crate::cl::{MoveRole, Toolpath, role_in};
use crate::entry::{Entry3D, dive_room};
use crate::geo2d::{Point2, Region};
use crate::machining3d::LevelSeam;

use super::adaptive::steer::link::LinkKind;
use super::adaptive::steer::plan::{Caps, Plan, plan};
use super::adaptive::zones::Map;
use super::adaptive::{Return, Travel, ZoneAsk, boundary_dist, first_crossing, lifts};
use super::adaptive_auto_air::WithAir;
use super::face::GenError;
use super::pass_start::{PassStart, StartSide};
use super::pocket::{PocketParams, PocketStrategy};
use super::pocket_air_seat::zone_ask;
use super::pocket_hsm::{EntryRoom, PLAN_TOL, Planned, in_air, over_budget, triangle_about};

/// The share of the plan's walks the steer planner stopped short of, or lanes
/// it could not open. The op still posts; the app names each as a warning.
#[derive(Clone, Debug, PartialEq)]
pub(in crate::machining2d) enum SteerStop {
    /// The plan stopped on its cap of barren starts (each cleared under
    /// 0.5 mm2): `rest_pct` of the stock stands.
    Barren { rest_pct: f64 },
    /// The minimum radius closes the lane to `share_pct` % of the stock in
    /// the area: the legal centres do not reach it.
    ClosedLane { share_pct: f64 },
}

/// The posted path, and why the plan stopped short, if it did.
#[derive(Clone, Debug)]
pub(in crate::machining2d) struct SteeredOut {
    pub path: WithAir,
    pub stops: Vec<SteerStop>,
}

fn refuse(why: impl std::fmt::Display) -> GenError {
    GenError::Invalid(format!("adaptive (steered): {why}"))
}

/// Mapped walks, a gate-by-gate `Err` text from the planner's gates.
fn gates(p: &PocketParams, walks: &[Vec<Point2>], plan: &Plan, limit: f64) -> Result<(), GenError> {
    if let Some(rho) = p.links.tune.min_radius
        && let Some(why) = super::min_turn::too_tight(walks, rho)
    {
        return Err(refuse(why));
    }
    if let Some(at) = first_crossing(walks) {
        return Err(refuse(format!("crosses itself at ({:.2}, {:.2})", at.x, at.y)));
    }
    let worst = plan.worst();
    if worst > limit {
        return Err(refuse(format!("cannot hold the load ({:.1}% of D)", worst * 100.0)));
    }
    Ok(())
}

/// The params with the entry read as a helix (so the seed descends in the
/// air for both kinds of tool), and the planner's ask.
fn prepared(p: &PocketParams) -> (PocketParams, ZoneAsk) {
    let pz = PocketParams { entry: Entry3D::Helix, ..*p };
    let helix_r = match pz.links.tune.min_radius {
        Some(rho) => 3.0_f64.max(rho),
        None => pz.helix_radius.max(0.0),
    };
    let ask = zone_ask(&pz, pz.optimal_load * (1.0 + PLAN_TOL), helix_r, None);
    (pz, ask)
}

/// The steered adaptive op: plan with `steer`, map, gate, post.
///
/// The descent is one straight run in the air at the first cut's start,
/// whatever the op's entry setting (the mapper tags it `Descent { in_air }`);
/// the entry is read as a helix on a copy so a non-centre-cutting tool keeps
/// that seat. Refused: a bad setup, no stock outline, a walk 0 in material
/// (a closed pocket), a helix or plunge restart, a plan a gate refuses, a
/// mapped link the emitter refuses.
pub(in crate::machining2d) fn adaptive_op_steered(
    region: &Region,
    p: &PocketParams,
    side: &StartSide,
    stock: &Region,
    centre_cut: bool,
) -> Result<SteeredOut, GenError> {
    p.validate()?;
    if stock.is_empty() {
        return Err(refuse("no stock outline: the plan needs the stock to find its air"));
    }
    let (pz, ask) = prepared(p);
    // The count caps; the time cap is the wall clock, so it is off.
    let caps = Caps { secs: f64::INFINITY, ..Caps::default() };
    let steered = plan(region, stock, &ask, pz.optimal_load, centre_cut, caps).map_err(refuse)?;
    post(region, &pz, side, stock, &ask, &steered)
}

/// Map, gate and post a plan: everything after the planner. `pz` has the
/// helix entry already read in (see `adaptive_op_steered`).
fn post(region: &Region, pz: &PocketParams, side: &StartSide, stock: &Region, ask: &ZoneAsk, steered: &Plan) -> Result<SteeredOut, GenError> {
    let r = 0.5 * pz.tool_diameter;
    let rho = pz.links.tune.min_radius;
    let Some(&seed) = steered.walks.first().and_then(|w| w.pts.first()) else { return Err(refuse("the plan has no walk")) };
    if !in_air(stock, seed, r) {
        return Err(refuse(format!(
            "the first cut starts in the material at ({:.2}, {:.2}) (a closed pocket): not supported yet",
            seed.x, seed.y
        )));
    }
    let map = Map::new(region, stock, ask).map_err(|e| refuse(format!("the legal centres: {e}")))?;
    let lift = pz.links.tune.lift();
    let (mut planned, _, _) = mapped(steered, &map.legal, lift, Rule::Tail).map_err(refuse)?;
    gates(pz, &planned.0, steered, ask.limit)?;
    // What the plan leaves, said as notes.
    let mut left = super::zone_left::left_uncut(region, stock, &map.legal, pz)?;
    if let Some(rho) = rho {
        let all = region.intersect(stock).map_err(|e| refuse(e))?.area();
        left.extend(super::min_turn::corner_notes(&map.corners, all, pz.bottom_z, rho)?);
    } else if let Some(n) = super::zone_left::corners_left(region, stock, &map.legal, &planned.0, pz)? {
        left.push(n);
    }
    planned.1.extend(left.into_iter().map(|n| format!("adaptive (steered): {n}")));
    let open = map.legal.clone();
    let side = StartSide { start: PassStart::Outside, stock: side.stock.clone().or_else(|| Some(stock.clone())), around_part: side.around_part };
    let path = super::pocket_over::pocket_over_planned(
        region,
        &open,
        pz,
        Vec::new(),
        false,
        &[],
        &[],
        &side,
        &LevelSeam::default(),
        Some((planned, open.clone())),
    )
    .map_err(|e| refuse(format!("the emitter refuses the mapped plan: {e}")))?;
    // Counted after the arc fit, as posted: the path holds every level.
    let t = travel(&path);
    if let Some(why) = over_budget(&t, 1) {
        return Err(refuse(why));
    }
    let mut stops = Vec::new();
    if steered.notes.iter().any(|n| n.starts_with("capped: ") && n.contains("starts in a row")) {
        stops.push(SteerStop::Barren { rest_pct: steered.rest_pct });
    }
    if steered.notes.iter().any(|n| n.starts_with("LEFT BY THE MINIMUM RADIUS")) {
        stops.push(SteerStop::ClosedLane { share_pct: steered.closed_pct });
    }
    Ok(SteeredOut { path: (path, true), stops })
}

/// The posted path's travel: cut (cut and lead moves), air + lift (the
/// links' floor and away moves), by length; every level is in the path.
fn travel(path: &Toolpath) -> Travel {
    let mut t = Travel { moves: path.moves.len(), ..Travel::default() };
    for (i, m) in path.moves.iter().enumerate() {
        let len = (m.to.x - m.from.x).hypot(m.to.y - m.from.y).hypot(m.to.z - m.from.z);
        match role_in(&path.roles, i) {
            Some(MoveRole::Cut | MoveRole::Lead) => t.cut += len,
            Some(MoveRole::FloorLink | MoveRole::AwayLink) => t.air += len,
            _ => {}
        }
    }
    t
}

/// How the mapper reached each walk: the source of every posted item.
#[derive(Clone, Debug, PartialEq)]
pub(in crate::machining2d) enum Via {
    /// Walk 0, a straight descent in the air at its first point.
    Air,
    /// A floor link lifted to rung `k` of `lifts(l)`.
    Floor(usize),
    /// A floor link that crosses an earlier link leg on every rung: high.
    FloorHigh,
    /// An over link: high, ramped down `3 l` onto the start.
    Over,
    /// A floor link whose descending run crosses an earlier link's on
    /// every free rung ([`Rule::Tail`]): high.
    TailHigh,
    /// A loop's way-back, lifted to rung `k` of `lifts(l)` (seam map §7, step 2).
    Back(usize),
    /// A loop's way-back whose run or descent crosses an earlier link's on
    /// every free rung: high.
    BackHigh,
}

/// The mapped plan, how each walk is reached, and each walk's source
/// (plan walk, loop).
pub(in crate::machining2d) type Mapped = (Planned, Vec<Via>, Vec<(usize, usize)>);

/// How a floor link's rung is chosen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::machining2d) enum Rule {
    /// Seam map §7 as first read: the first rung whose straight run crosses
    /// no earlier low run on that rung, else high.
    Chord,
    /// [`Rule::Chord`], and also the link's descending run (the last
    /// `rung * RUN_PER_RISE` of it, `microlift::profile`) crosses no
    /// earlier link's descending run on any rung: two ramps to the floor
    /// share a depth band, so law (a) pairs them whatever their rungs.
    /// Else high: a high profile the emitter rejects falls back to a
    /// lift and a plunge, where a low one refuses the op.
    Tail,
    /// Positive control for V1: [`Rule::Tail`] with every over link
    /// mapped as a floor link, so links run low through standing stock.
    OverLow,
}

type Seg = (Point2, Point2);

/// One mapped walk: a plan walk, or one loop's cutting half of a loop walk
/// (`Walk::spans`: the half and its 1 mm taper). `back` is the way-back
/// that reaches it from the loop before it: the cutting half's last point,
/// the way points, this item's first point.
struct Item {
    pts: Vec<Point2>,
    origin: (usize, usize),
    back: Option<Vec<Point2>>,
}

/// The straight XY segments of a polyline.
fn segs(poly: &[Point2]) -> Vec<Seg> {
    poly.windows(2).map(|w| (w[0], w[1])).collect()
}

/// Segments `s` and `t` cross properly (a bounding-box test first).
fn hit(s: Seg, t: Seg) -> bool {
    s.0.x.min(s.1.x) <= t.0.x.max(t.1.x)
        && t.0.x.min(t.1.x) <= s.0.x.max(s.1.x)
        && s.0.y.min(s.1.y) <= t.0.y.max(t.1.y)
        && t.0.y.min(t.1.y) <= s.0.y.max(s.1.y)
        && seg_cross(s.0, s.1, t.0, t.1)
}

/// The last `h * RUN_PER_RISE` of the polyline, as `microlift::profile`
/// descends along a traverse: its descending run.
fn tail_segs(poly: &[Point2], h: f64) -> Vec<Seg> {
    let mut left = h * super::microlift::RUN_PER_RISE;
    let mut out = Vec::new();
    for w in poly.windows(2).rev() {
        let len = dist(w[0], w[1]);
        if len <= 1e-12 {
            continue;
        }
        if len <= left {
            out.push((w[0], w[1]));
            left -= len;
        } else {
            let f = left / len;
            out.push((Point2::new(w[1].x - (w[1].x - w[0].x) * f, w[1].y - (w[1].y - w[0].y) * f), w[1]));
            break;
        }
    }
    out
}

/// The steered plan as the ladder's `Planned`, its descent seated as
/// `pocket_air_seat::seated` seats one (helix radius 0, the first point
/// kept), how each walk is reached, and where each comes from: (plan walk,
/// loop). A loop walk is one Cut walk for each loop (its cutting half and
/// taper, `Walk::spans`), joined by the loop's way-back as a lifted link
/// (seam map §7, step 2). `open`: the legal centres; `lift`: the
/// microlift's base lift. Refused by name: an empty plan, a helix or plunge
/// link (walk 0 in a closed pocket, or a later restart), a walk with no
/// link or two.
pub(in crate::machining2d) fn mapped(p: &Plan, open: &Region, lift: f64, rule: Rule) -> Result<Mapped, String> {
    let mut items: Vec<Item> = Vec::new();
    for (wi, w) in p.walks.iter().enumerate() {
        if w.spans.is_empty() {
            items.push(Item { pts: w.pts.clone(), origin: (wi, 0), back: None });
            continue;
        }
        let mut start = 0usize;
        for (k, &(cut_end, back_end)) in w.spans.iter().enumerate() {
            if start >= cut_end || cut_end > back_end || back_end >= w.pts.len() {
                return Err(format!("loop {k} of walk {wi}: span ({start}, {cut_end}, {back_end}) of {} points", w.pts.len()));
            }
            let back = (k > 0).then(|| {
                let prev = w.spans[k - 1];
                let mut v = vec![w.pts[prev.0]];
                v.extend_from_slice(&w.pts[prev.0 + 1..=start]);
                v
            });
            items.push(Item { pts: w.pts[start..=cut_end].to_vec(), origin: (wi, k), back });
            start = back_end;
        }
    }
    let n = items.len();
    let Some(&seed) = items.first().and_then(|w| w.pts.first()) else { return Err("the plan has no walk".into()) };
    let mut into = vec![None; p.walks.len()];
    for (i, l) in &p.links {
        if *i == 0 || *i >= p.walks.len() {
            return Err(format!("a {:?} link onto walk {i}: walk 0 enters from the air only here", l.kind));
        }
        if matches!(l.kind, LinkKind::Helix | LinkKind::Plunge) {
            return Err(format!("a {:?} restart onto walk {i}: no Return fits it (seam map §7, refuse by name)", l.kind));
        }
        if into[*i].replace(l).is_some() {
            return Err(format!("two links onto walk {i}"));
        }
    }
    let rungs = lifts(lift);
    // The low traverses so far: (segment, rung).
    let mut low: Vec<(Seg, usize)> = Vec::new();
    // The descending runs so far (XY), every link's.
    let mut ramps: Vec<Seg> = Vec::new();
    let mut joins = vec![None];
    let mut vias = vec![Via::Air];
    for i in 1..n {
        let (Some(&a), Some(&b)) = (items[i - 1].pts.last(), items[i].pts.first()) else { return Err(format!("walk {i} is empty")) };
        let (poly, back, kind) = match &items[i].back {
            Some(v) => (v.clone(), true, LinkKind::Floor),
            None => {
                let wi = items[i].origin.0;
                let Some(l) = into[wi] else { return Err(format!("walk {wi} has no link")) };
                let (la, lb) = match (l.legs.first(), l.legs.last()) {
                    (Some(f), Some(t)) => (f.a, t.b),
                    _ => return Err(format!("the link onto walk {wi} has no leg")),
                };
                if dist(la, a) > 1e-6 || dist(lb, b) > 1e-6 {
                    return Err(format!("the link onto walk {wi} runs ({:.3},{:.3})->({:.3},{:.3}), not from the last walk's end to the start", la.x, la.y, lb.x, lb.y));
                }
                let kind = if rule == Rule::OverLow && l.kind == LinkKind::Over { LinkKind::Floor } else { l.kind };
                (vec![a, b], false, kind)
            }
        };
        if poly.first().is_some_and(|&f| dist(f, a) > 1e-6) || poly.last().is_some_and(|&t| dist(t, b) > 1e-6) {
            return Err(format!("the way-back onto item {i} does not join the cut's end to the next start"));
        }
        let run = segs(&poly);
        let chord_free = |k: usize| !run.iter().any(|&s| low.iter().any(|&(t, j)| j == k && hit(s, t)));
        let tail_free = |k: usize| {
            rule == Rule::Chord || {
                let t = tail_segs(&poly, rungs[k]);
                !t.iter().any(|&s| ramps.iter().any(|&r| hit(s, r)))
            }
        };
        let floor_rung = (kind == LinkKind::Floor).then(|| (0..rungs.len()).find(|&k| chord_free(k) && tail_free(k))).flatten();
        let by_tail = kind == LinkKind::Floor && floor_rung.is_none() && (0..rungs.len()).any(chord_free);
        let (ret, via) = match (kind, floor_rung) {
            (LinkKind::Floor, Some(k)) => {
                low.extend(run.iter().map(|&s| (s, k)));
                ramps.extend(tail_segs(&poly, rungs[k]));
                let via = poly[1..poly.len() - 1].to_vec();
                (Return { lift: rungs[k], high: false, up: vec![], via, down: vec![b] }, if back { Via::Back(k) } else { Via::Floor(k) })
            }
            (kind, _) => {
                // `down` needs two points (`microlift::try_prof`): back off
                // along the start's heading by 3 lifts.
                let Some(&c) = items[i].pts.get(1) else { return Err(format!("walk {i} has one point")) };
                let len = dist(b, c);
                if len <= 1e-9 {
                    return Err(format!("walk {i} has no heading"));
                }
                let d0 = Point2::new(b.x - 3.0 * lift * (c.x - b.x) / len, b.y - 3.0 * lift * (c.y - b.y) / len);
                ramps.push((d0, b));
                let via = match (kind, by_tail, back) {
                    (_, _, true) => Via::BackHigh,
                    (LinkKind::Over, _, _) => Via::Over,
                    (_, true, _) => Via::TailHigh,
                    _ => Via::FloorHigh,
                };
                (Return { lift, high: true, up: vec![], via: vec![], down: vec![d0, b] }, via)
            }
        };
        joins.push(Some(ret));
        vias.push(via);
    }
    let origin: Vec<(usize, usize)> = items.iter().map(|it| it.origin).collect();
    let walks: Vec<Vec<Point2>> = items.into_iter().map(|it| it.pts).collect();
    // As `seated` builds it with a helix radius of 0: the triangle the
    // ladder's `dive_room` finds the seed in, and the room about it.
    let tess = triangle_about(seed, 0.01).map_err(|e| e.to_string())?;
    let found = dive_room(&tess, 0.0).ok_or("no dive room in the seat's triangle")?;
    if dist(found, seed) > 1e-6 {
        return Err(format!("the seat's triangle finds ({:.6},{:.6}), not the seed", found.x, found.y));
    }
    let seat = EntryRoom { seed: found, clear: boundary_dist(open, found) - 1e-6, helix_r: 0.0, tess, in_air: true };
    let mut notes = p.notes.iter().map(|s| format!("adaptive (steered): {s}")).collect::<Vec<_>>();
    notes.push(format!("adaptive (steered): descends straight in the air at ({:.2}, {:.2}) whatever the entry setting", seed.x, seed.y));
    Ok(((walks, notes, PocketStrategy::Adaptive, Some(seat), joins), vias, origin))
}

pub(in crate::machining2d) fn dist(a: Point2, b: Point2) -> f64 {
    (b.x - a.x).hypot(b.y - a.y)
}

/// A proper crossing of segments ab and cd (a shared end is no crossing).
pub(in crate::machining2d) fn seg_cross(a: Point2, b: Point2, c: Point2, d: Point2) -> bool {
    let o = |p: Point2, q: Point2, r: Point2| (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    let (d1, d2, d3, d4) = (o(c, d, a), o(c, d, b), o(a, b, c), o(a, b, d));
    let eps = 1e-9;
    ((d1 > eps && d2 < -eps) || (d1 < -eps && d2 > eps)) && ((d3 > eps && d4 < -eps) || (d3 < -eps && d4 > eps))
}

#[cfg(test)]
#[path = "adaptive_steered_tests.rs"]
mod tests;
