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

use super::adaptive::steer::grid::Grid;
use super::adaptive::steer::stock::Stock;
use super::adaptive::steer::link::{GOUGE_TOL, LINK_FIT, Leg, Link, LinkKind, SIDE_FILM};
use super::adaptive::steer::plan::{Caps, Plan, Stop, plan};
use super::adaptive::zones::Map;
use super::adaptive::{Return, Travel, ZoneAsk, boundary_dist, first_crossing, lifts};
use super::adaptive_auto_air::WithAir;
use super::face::GenError;
use super::pass_start::{PassStart, StartSide};
use super::pocket::{PocketParams, PocketStrategy};
use super::pocket_air_seat::zone_ask;
use super::vlead::{VLead, VLeads};
use super::vlead_map::{Around, Decider, cut_lead, overlaps, unit};
use super::pocket_hsm::{EntryRoom, PLAN_TOL, Planned, in_air, over_budget, triangle_about};

/// The share of the plan's walks the steer planner stopped short of, or lanes
/// it could not open. The op still posts; the app names each as a warning.
#[derive(Clone, Debug, PartialEq)]
pub enum SteerStop {
    /// The plan stopped on its cap of barren starts (each cleared under
    /// 0.5 mm2): `rest_pct` of the stock stands.
    Barren { rest_pct: f64 },
    /// The plan stopped on its cap of passes: `rest_pct` of the stock stands.
    Passes { rest_pct: f64 },
    /// The plan stopped on its cap of laps: `rest_pct` of the stock stands.
    Steps { rest_pct: f64 },
    /// The minimum radius closes the lane to `share_pct` % of the stock in
    /// the area: the legal centres do not reach it.
    ClosedLane { share_pct: f64 },
    /// No cap ended the plan, yet `rest_pct` of the stock stands: no start
    /// was found, or the way in was refused (the plan's notes say which).
    Unreached { rest_pct: f64 },
    /// `count` vertical leads did not fit and were posted as a straight descent.
    LeadStraight { count: usize },
}

/// The posted path, and why the plan stopped short, if it did.
#[derive(Clone, Debug)]
pub struct SteeredOut {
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

/// The params as the op sets them, and the planner's ask. The entry kind,
/// the helix radius and the helix angle or pitch are the op's own
/// (decisions.md, USER 2026-12-15): never picked or defaulted here.
///
/// Stock no start reaches from air is entered by the op's entry: a helix of
/// the op's radius (the op's own `helix_min_radius` stands: a helix the
/// ladder would shrink or move is refused in [`post`], never posted), or a straight plunge (the plan's plunge link; the V2 law
/// and the planner refuse it for a tool that is not centre-cutting). A ramp
/// or arc entry plans as a plunge and is refused by name in [`post`] when
/// the plan needs to enter material. The descent's feed is the plunge feed
/// (a descent in material); a helix turns the plan's way (counter-clockwise
/// for climb).
fn prepared(p: &PocketParams) -> Result<(PocketParams, ZoneAsk), GenError> {
    let mut pz = *p;
    let helix_r = match pz.entry {
        Entry3D::Helix => {
            if !(pz.helix_radius.is_finite() && pz.helix_radius > 0.0) {
                return Err(refuse(format!(
                    "the entry is a helix but its radius is {:.3} mm: set the helix radius",
                    pz.helix_radius
                )));
            }
            pz.helix_radius
        }
        Entry3D::Plunge | Entry3D::Ramp | Entry3D::Arc => 0.0,
    };
    let ap = &mut pz.links.approach;
    ap.ramp_feed = if ap.plunge_feed > 0.0 { ap.plunge_feed } else { p.plunge_feed };
    ap.helix_cw = !p.climb;
    // The steered walk is 0.2 mm steps: it posts through the smoothing fit,
    // at the op's budget or the fit's own.
    pz.links.tune.smoothing = (!p.links.tune.smoothing_off).then(|| p.links.tune.smoothing.unwrap_or(super::SMOOTH_WIDTH_ERR));
    let ask = zone_ask(&pz, pz.optimal_load * (1.0 + PLAN_TOL), helix_r, None);
    Ok((pz, ask))
}

/// The steered adaptive op: plan with `steer`, map, gate, post.
///
/// The descent is one straight run in the air at the first cut's start
/// when the plan finds air (the mapper tags it `Descent { in_air }`). Stock
/// no start reaches from air (a closed pocket at walk 0, a piece cut off
/// after it) is entered by the op's entry as set: a helix at the op's
/// radius and angle, or a straight plunge, flown by the ladder as a
/// `Descent` in material at the plunge feed. Refused by name: a bad setup,
/// no stock outline, a helix entry with no radius, a ramp or arc entry
/// into material, a walk 0 in material with no entry into it, a plunge by
/// a tool that is not centre-cutting, a helix radius the op does not fly,
/// a plan a gate refuses, a mapped link the emitter refuses, an entry the
/// ladder swaps for another.
pub fn adaptive_op_steered(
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
    let (pz, ask) = prepared(p)?;
    let steered = plan(region, stock, &ask, pz.optimal_load, centre_cut, Caps::default()).map_err(|e| {
        // A ramp or arc entry is planned as a straight descent (radius 0);
        // where that descent into material is refused, the refusal names
        // the entry the op set, never the plunge it was planned as.
        if matches!(pz.entry, Entry3D::Ramp | Entry3D::Arc) && e.contains("entry refused") {
            refuse(ramp_not_built(pz.entry))
        } else {
            refuse(e)
        }
    })?;
    post(region, &pz, side, stock, &ask, &steered)
}

/// Map, gate and post a plan: everything after the planner. `pz` has the
/// helix entry already read in (see `adaptive_op_steered`).
fn post(region: &Region, pz: &PocketParams, side: &StartSide, stock: &Region, ask: &ZoneAsk, steered: &Plan) -> Result<SteeredOut, GenError> {
    let r = 0.5 * pz.tool_diameter;
    let rho = pz.links.tune.min_radius;
    let Some(&seed) = steered.walks.first().and_then(|w| w.pts.first()) else { return Err(refuse("the plan has no walk")) };
    let into_material = |k: LinkKind| matches!(k, LinkKind::Helix | LinkKind::Plunge);
    let walk0_in = steered.links.iter().any(|(i, l)| *i == 0 && into_material(l.kind));
    if !walk0_in && !in_air(stock, seed, r) {
        return Err(refuse(format!(
            "the first cut starts in the material at ({:.2}, {:.2}) and the plan has no entry into it",
            seed.x, seed.y
        )));
    }
    // A ramp or arc entry into the material is not built here: refused by
    // name, never swapped for a plunge or a helix.
    if matches!(pz.entry, Entry3D::Ramp | Entry3D::Arc) && steered.links.iter().any(|(_, l)| into_material(l.kind)) {
        return Err(refuse(ramp_not_built(pz.entry)));
    }
    // The helix radius against the tool (`PocketParams::validate`'s cap) on
    // the radius the op flies.
    pz.validate().map_err(|e| refuse(format!("the helix entry: {e}")))?;
    let map = Map::new(region, stock, ask).map_err(|e| refuse(format!("the legal centres: {e}")))?;
    let lift = pz.links.tune.lift();
    let (mut planned, vias, origin) =
        mapped_leads(steered, &map.legal, lift, Rule::Tail, Some(r), Some(vlead_radii(pz, ask.limit))).map_err(refuse)?;
    // Every helix the plan put in must be the one the ladder flies: the op's
    // radius, never shrunk or swapped for another entry.
    let mut helices = 0usize;
    let plunges = vias.iter().filter(|v| **v == Via::Plunge).count();
    for (k, v) in vias.iter().enumerate() {
        if *v != Via::Helix {
            continue;
        }
        helices += 1;
        let wi = origin.get(k).map_or(usize::MAX, |o| o.0);
        let link = steered.links.iter().find(|(i, l)| *i == wi && l.kind == LinkKind::Helix).map(|(_, l)| l);
        let s = steered.walks.get(wi).and_then(|w| w.pts.first());
        let Some((_, rh)) = link.zip(s).and_then(|(l, &s)| helix_of(l, s)) else {
            return Err(refuse(format!("the helix onto walk {wi} cannot be read back")));
        };
        if (rh - pz.helix_radius).abs() > HELIX_R_TOL {
            return Err(refuse(format!(
                "the helix onto walk {wi} needs a radius of {rh:.2} mm; the op flies {:.2} mm (set the helix radius to {rh:.2} mm)",
                pz.helix_radius
            )));
        }
    }
    gates(pz, &planned.0, steered, ask.limit)?;
    // What the plan leaves, said as notes.
    let mut left = super::zone_left::left_uncut(region, stock, &map.legal, pz)?;
    if let Some(rho) = rho {
        let all = region.intersect(stock).map_err(refuse)?.area();
        left.extend(super::min_turn::corner_notes(&map.corners, all, pz.bottom_z, rho)?);
    } else if let Some(n) = super::zone_left::corners_left(region, stock, &map.legal, &planned.0, pz)? {
        left.push(n);
    }
    planned.1.extend(left.into_iter().map(|n| format!("adaptive (steered): {n}")));
    let straight = planned.3.as_ref().and_then(|e| e.vleads.as_ref()).map_or(0, |v| v.misfit + v.xy_misfit);
    let open = map.legal.clone();
    let side = StartSide { start: PassStart::Outside, stock: side.stock.clone().or_else(|| Some(stock.clone())), around_part: side.around_part };
    let emit = |planned: Planned| -> Result<Toolpath, GenError> {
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
        // An entry the ladder could not fly as planned falls back to another
        // and says so in a note: refused here, never posted silently.
        if helices + plunges > 0
            && let Some(n) = fallback_note(pz.entry, &path.notes)
        {
            return Err(refuse(format!("the {:?} entry was not flown as planned: {n}", pz.entry)));
        }
        Ok(path)
    };
    // The move budget judges the plan's own links, as ever: the plan mapped
    // and posted without vertical leads. The leads (ordered by the user, each
    // proven clear on the replayed grid) are not priced by it; the plan that
    // ships is the one mapped with them.
    let led = planned.3.as_ref().is_some_and(|e| e.vleads.is_some());
    if led {
        let (plain, _, _) = mapped_leads(steered, &map.legal, lift, Rule::Tail, Some(r), None).map_err(refuse)?;
        if let Some(why) = over_budget(&travel(&emit(plain)?), 1) {
            return Err(refuse(why));
        }
    }
    let path = emit(planned)?;
    // Counted after the arc fit, as posted: the path holds every level.
    if !led && let Some(why) = over_budget(&travel(&path), 1) {
        return Err(refuse(why));
    }
    let mut stops = Vec::new();
    let rest_pct = steered.rest_pct;
    match steered.stop {
        Some(Stop::Passes) => stops.push(SteerStop::Passes { rest_pct }),
        Some(Stop::Barren) => stops.push(SteerStop::Barren { rest_pct }),
        Some(Stop::Steps) => stops.push(SteerStop::Steps { rest_pct }),
        Some(Stop::Unreached { .. }) => stops.push(SteerStop::Unreached { rest_pct }),
        None => {}
    }
    if straight > 0 {
        stops.push(SteerStop::LeadStraight { count: straight });
    }
    if steered.notes.iter().any(|n| n.starts_with("LEFT BY THE MINIMUM RADIUS")) {
        stops.push(SteerStop::ClosedLane { share_pct: steered.closed_pct });
    }
    Ok(SteeredOut { path: (path, true), stops })
}

/// The lead radii asked: vertical in, vertical out, XY.
fn vlead_radii(pz: &PocketParams, load: f64) -> (f64, f64, f64, f64) {
    let (vin, vout) = pz.links.tune.vlead(pz.tool_diameter);
    (vin, vout, pz.links.tune.xy_lead(pz.tool_diameter), load)
}

/// The posted path's travel: cut (cut and lead moves), air + lift (the
/// links' floor and away moves), by length; every level is in the path.
fn travel(path: &Toolpath) -> Travel {
    let mut t = Travel { moves: path.moves.len(), ..Travel::default() };
    for (i, m) in path.moves.iter().enumerate() {
        // An arc by its own length, not its chord: the smoothing fit posts
        // long arcs, and a chord would count a half turn at two thirds.
        let chord = (m.to.x - m.from.x).hypot(m.to.y - m.from.y).hypot(m.to.z - m.from.z);
        let len = m.arc.and_then(|a| a.length(m.from, m.to)).filter(|l| l.is_finite() && *l >= chord).unwrap_or(chord);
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
    /// A helix into stock no start reaches from air: walk 0 in a closed
    /// pocket, or a piece cut off from the air (the ladder's solid restart).
    Helix,
    /// A straight plunge into stock no start reaches from air, as the op's
    /// entry asks (the ladder's solid restart at the walk start).
    Plunge,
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

pub(in crate::machining2d) type Seg = (Point2, Point2);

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
pub(in crate::machining2d) fn hit(s: Seg, t: Seg) -> bool {
    s.0.x.min(s.1.x) <= t.0.x.max(t.1.x)
        && t.0.x.min(t.1.x) <= s.0.x.max(s.1.x)
        && s.0.y.min(s.1.y) <= t.0.y.max(t.1.y)
        && t.0.y.min(t.1.y) <= s.0.y.max(s.1.y)
        && seg_cross(s.0, s.1, t.0, t.1)
}

/// How near (mm) a descending run may pass a lift's foot: `microlift`
/// lifts at each cut's end in a short chord there, which a ramp that runs
/// over the foot crosses in the z band they share (the post's crossing law).
const FOOT_CLEAR: f64 = 1e-3;

/// Segment `s` passes within [`FOOT_CLEAR`] of `p`.
fn near(s: Seg, p: Point2) -> bool {
    let (dx, dy) = (s.1.x - s.0.x, s.1.y - s.0.y);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 1e-24 { (((p.x - s.0.x) * dx + (p.y - s.0.y) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    dist(Point2::new(s.0.x + t * dx, s.0.y + t * dy), p) <= FOOT_CLEAR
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
/// microlift's base lift. A helix link (walk 0 in a closed pocket, or a
/// piece cut off from the air) is mapped as `Via::Helix`: the ladder's
/// solid restart at the walk start, its cleared disc replayed on the grid; a
/// plunge link (the op's entry is a plunge) as `Via::Plunge`, the same
/// restart. Refused by name: an empty plan, a helix that is not a helix onto
/// the walk start, a plunge that is not a straight descent at it, a walk 0
/// link that is neither, a walk with no link or two.
#[cfg(test)]
pub(in crate::machining2d) fn mapped(p: &Plan, open: &Region, lift: f64, rule: Rule) -> Result<Mapped, String> {
    mapped_leads(p, open, lift, rule, None, None)
}

/// [`mapped_leads`] with no leads.
#[cfg(test)]
pub(in crate::machining2d) fn mapped_on(p: &Plan, open: &Region, lift: f64, rule: Rule, proof: Option<f64>) -> Result<Mapped, String> {
    mapped_leads(p, open, lift, rule, proof, None)
}

/// The mapping; with `proof: Some(r)` (the tool's radius) every high
/// return's drop and ramp are proved clear on a replay of the plan's own grid
/// (see [`ramp_in`]), else refused by name; with `radii: Some((in, out, xy, load))` (and a proof) every air
/// entry and exit is led by a vertical arc of that radius where it fits
/// (`vlead`), else posted straight and counted; an XY arc of radius `xy`
/// (0: none) leads onto the pass at the cut plane where it fits, else counted.
pub(in crate::machining2d) fn mapped_leads(
    p: &Plan,
    open: &Region,
    lift: f64,
    rule: Rule,
    proof: Option<f64>,
    radii: Option<(f64, f64, f64, f64)>,
) -> Result<Mapped, String> {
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
    // Each entry into material (walk 0 in a closed pocket, or a piece cut
    // off from the air): a helix's centre and radius, read off its legs, or
    // a plunge's point (the walk start) and radius 0.
    let mut helix: Vec<Option<(Point2, f64)>> = vec![None; p.walks.len()];
    for (i, l) in &p.links {
        if *i >= p.walks.len() {
            return Err(format!("a {:?} link onto walk {i}: the plan has {} walks", l.kind, p.walks.len()));
        }
        if *i == 0 && !matches!(l.kind, LinkKind::Helix | LinkKind::Plunge) {
            return Err(format!("a {:?} link onto walk 0: walk 0 enters from the air, by a helix or by a plunge only", l.kind));
        }
        if l.kind == LinkKind::Helix {
            let Some(&s) = p.walks[*i].pts.first() else { return Err(format!("walk {i} is empty")) };
            helix[*i] = Some(helix_of(l, s).ok_or_else(|| format!("the helix onto walk {i} has no turn about its start"))?);
        }
        if l.kind == LinkKind::Plunge {
            let Some(&s) = p.walks[*i].pts.first() else { return Err(format!("walk {i} is empty")) };
            helix[*i] = Some(plunge_of(l, s).ok_or_else(|| format!("the plunge onto walk {i} is not a straight descent at its start"))?);
        }
        if into[*i].replace(l).is_some() {
            return Err(format!("two links onto walk {i}"));
        }
    }
    let rungs = lifts(lift);
    // Every planar cut segment of the plan, and each item's first and last
    // (the ones that touch its XY leads): an XY lead crosses no other.
    let mut cuts: Vec<Seg> = Vec::new();
    let mut own: Vec<(Option<usize>, Option<usize>)> = Vec::new();
    let mut starts: Vec<usize> = Vec::new();
    for it in &items {
        starts.push(cuts.len());
        let k = it.pts.len().saturating_sub(1);
        own.push(if k > 0 { (Some(cuts.len()), Some(cuts.len() + k - 1)) } else { (None, None) });
        cuts.extend(segs(&it.pts));
    }
    // The low traverses so far: (segment, rung).
    let mut low: Vec<(Seg, usize)> = Vec::new();
    // The descending runs so far (XY), every link's.
    let mut ramps: Vec<Seg> = Vec::new();
    // The lifts' feet so far (each cut's end), a foot at the start itself left
    // out: a run that ends on it does not pass over it.
    let mut feet: Vec<Point2> = Vec::new();
    // The plan's own grid replayed item by item: what stands when a link onto
    // item `i` runs (the planner reads each link on the grid after the earlier
    // walks are cut).
    let mut dec = radii.zip(proof).map(|((r_in, r_out, xy_r, load), tool_r)| Decider { r_in, r_out, xy_r, tool_r, load, cell: p.cell, open, misfit: Vec::new(), xy_misfit: Vec::new(), xy_chords: Vec::new() });
    let mut lseat: Option<VLead> = None;
    let mut grid = match proof {
        Some(r) => {
            let mut g = Grid::new(&p.reach, p.cell).map_err(|e| format!("the replay of the plan's grid: {e}"))?;
            if let Some((c, rh)) = helix[0] {
                g.cut(c, c, r + rh);
            } else if let Some(d) = dec.as_mut() {
                // The air seat's entry lead, proved on the stock before any cut.
                let ar = Around { cuts: &cuts, skip: own[0].0, earlier: 0, ran: &|_| false };
                let l = d.entry_led(&g, seed, items[0].pts.get(1).and_then(|&c| unit(seed, c)), &ar);
                cut_lead(&mut g, &l, r);
                lseat = Some(l);
            }
            cut_item(&mut g, &items[0].pts, r);
            Some((g, r))
        }
        None => None,
    };
    let mut joins = vec![None];
    let (mut lin, mut lout): (Vec<Option<VLead>>, Vec<Option<VLead>>) = (vec![None], vec![None]);
    let via_in = |rh: f64| if rh > 0.0 { Via::Helix } else { Via::Plunge };
    let mut vias = vec![helix[0].map_or(Via::Air, |(_, rh)| via_in(rh))];
    for i in 1..n {
        let (Some(&a), Some(&b)) = (items[i - 1].pts.last(), items[i].pts.first()) else { return Err(format!("walk {i} is empty")) };
        feet.push(a);
        // A piece cut off from the air: no join, so the ladder lifts and
        // enters it by its solid restart, the helix at the pass start
        // (centre due east of it, as the planner put it) or the plunge.
        if items[i].back.is_none()
            && let Some((c, rh)) = helix[items[i].origin.0]
        {
            joins.push(None);
            lin.push(None);
            lout.push(None);
            vias.push(via_in(rh));
            if let Some((g, r)) = grid.as_mut() {
                g.cut(c, c, *r + rh);
                cut_item(g, &items[i].pts, *r);
            }
            continue;
        }
        let clear_of: Vec<Point2> = feet.iter().copied().filter(|&f| dist(f, b) > FOOT_CLEAR).collect();
        let (poly, back, kind) = match &items[i].back {
            Some(v) => (v.clone(), true, LinkKind::Floor),
            None => {
                let wi = items[i].origin.0;
                let Some(l) = into[wi] else { return Err(format!("walk {wi} has no link")) };
                let Some(first) = l.legs.first() else { return Err(format!("the link onto walk {wi} has no leg")) };
                // Every leg's end is the next leg's start: the polyline is
                // the first start, then each leg's end.
                let mut poly = vec![first.a];
                for (k, leg) in l.legs.iter().enumerate() {
                    if dist(leg.a, poly[k]) > 1e-6 {
                        return Err(format!("the link onto walk {wi}: leg {k} does not start where leg {} ends", k.saturating_sub(1)));
                    }
                    poly.push(leg.b);
                }
                let (la, lb) = (poly[0], poly[poly.len() - 1]);
                if dist(la, a) > 1e-6 || dist(lb, b) > 1e-6 {
                    return Err(format!("the link onto walk {wi} runs ({:.3},{:.3})->({:.3},{:.3}), not from the last walk's end to the start", la.x, la.y, lb.x, lb.y));
                }
                let kind = if rule == Rule::OverLow && l.kind == LinkKind::Over { LinkKind::Floor } else { l.kind };
                // A floor link posts every leg at the floor (a pass's head
                // rides the link, steer-crossings); an over's own legs are
                // lifted, so its polyline is the whole run.
                let poly = if kind == LinkKind::Floor {
                    let floor = l.legs.iter().filter(|g| g.za == 0.0 && g.zb == 0.0 && dist(g.a, g.b) > 1e-12).map(|g| g.b);
                    std::iter::once(a).chain(floor).collect()
                } else {
                    poly
                };
                (poly, false, kind)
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
                !t.iter().any(|&s| ramps.iter().any(|&r| hit(s, r) || (dec.is_some() && overlaps(s, r))) || clear_of.iter().any(|&f| near(s, f)))
            }
        };
        // The planner reads a floor link on its grid, which cannot see stock
        // thinner than a cell; the run is proved here on the exact stock,
        // and one that meets stock goes high like an over link.
        let in_stock = kind == LinkKind::Floor && proof.is_some_and(|r| floor_run_meets_stock(&p.reach, &items[..i], &helix, &poly, r));
        let floor_rung = (kind == LinkKind::Floor && !in_stock).then(|| (0..rungs.len()).find(|&k| chord_free(k) && tail_free(k))).flatten();
        let by_tail = kind == LinkKind::Floor && !in_stock && floor_rung.is_none() && (0..rungs.len()).any(chord_free);
        let (ret, via) = match (kind, floor_rung) {
            (LinkKind::Floor, Some(k)) => {
                low.extend(run.iter().map(|&s| (s, k)));
                ramps.extend(tail_segs(&poly, rungs[k]));
                let via = poly[1..poly.len() - 1].to_vec();
                (Return { lift: rungs[k], high: false, up: vec![], via, down: vec![b] }, if back { Via::Back(k) } else { Via::Floor(k) })
            }
            (kind, _) => {
                // `down` needs two points (`microlift::try_prof`): back off
                // from the start along the last leg's heading, else the
                // walk's, as far as the replayed grid proves it clear.
                let Some(&c) = items[i].pts.get(1) else { return Err(format!("walk {i} has one point")) };
                let len = dist(b, c);
                if len <= 1e-9 {
                    return Err(format!("walk {i} has no heading"));
                }
                // Vertical leads: exit arc, rapid across, rapid down, entry arc;
                // no ramp in air and no head legs flown (`vlead`).
                let led = match (dec.as_mut(), grid.as_mut()) {
                    (Some(d), Some((g, gr))) => {
                        let Some(din) = unit(b, c) else { return Err(format!("walk {i} has no heading")) };
                        let dout = items[i - 1].pts.len().checked_sub(2).and_then(|k| items[i - 1].pts.get(k)).and_then(|&q| unit(q, a));
                        // An arc's run over an earlier ramp or floor traverse
                        // (collinear: the crossing law's read) is a straight
                        // descent, counted (an XY-led arc tries the other side).
                        let ran = |s: Seg| ramps.iter().chain(low.iter().map(|(t, _)| t)).any(|&t| hit(s, t) || overlaps(s, t));
                        let out = d.exit_led(g, a, dout, &Around { cuts: &cuts, skip: own[i - 1].1, earlier: starts[i], ran: &ran });
                        // A lead that cuts is on the grid before the next proof.
                        cut_lead(g, &out, *gr);
                        let inn = d.entry_led(g, b, Some(din), &Around { cuts: &cuts, skip: own[i].0, earlier: starts[i], ran: &ran });
                        cut_lead(g, &inn, *gr);
                        let out = match out {
                            VLead::Arc(x) if x.xy.is_none() && ran((a, x.run_end(1.0))) => d.demote(a),
                            o => o,
                        };
                        let inn = match inn {
                            VLead::Arc(x) if x.xy.is_none() && ran((x.run_end(-1.0), b)) => d.demote(b),
                            o => o,
                        };
                        let d0 = match inn {
                            VLead::Arc(x) => x.run_end(-1.0),
                            VLead::Straight if d.straight_ok(g, b) => Point2::new(b.x - STRAIGHT * din.x, b.y - STRAIGHT * din.y),
                            VLead::Straight => {
                                return Err(format!(
                                    "the return onto item {i}: stock stands in the straight descent onto ({:.2}, {:.2}): refused (feed link in stock)",
                                    b.x, b.y
                                ));
                            }
                        };
                        Some((out, inn, d0))
                    }
                    _ => None,
                };
                if let Some((out, inn, d0)) = led {
                    // The vertical runs stand at the arcs' far ends (A), the pass
                    // points where no XY arc leads.
                    ramps.push((d0, if let VLead::Arc(x) = inn { x.at } else { b }));
                    if let VLead::Arc(x) = out {
                        ramps.push((x.at, x.run_end(1.0)));
                    }
                    let via = match (kind, by_tail, back) {
                        (_, _, true) => Via::BackHigh,
                        (LinkKind::Over, _, _) => Via::Over,
                        (_, true, _) => Via::TailHigh,
                        _ => Via::FloorHigh,
                    };
                    joins.push(Some(Return { lift, high: true, up: vec![], via: vec![], down: vec![d0, b] }));
                    vias.push(via);
                    lin.push(Some(inn));
                    lout.push(Some(out));
                    if let Some((g, r)) = grid.as_mut() {
                        cut_item(g, &items[i].pts, *r);
                    }
                    continue;
                }
                // A pass's head rides the link (the legs after the link's own:
                // an over's three, a floor's one), all lifted, down to the cut
                // at X: the planner cleared it, so it is posted as is and X
                // does not move.
                let tail: Vec<Point2> = match &items[i].back {
                    None => into[items[i].origin.0].map_or(Vec::new(), |l| {
                        let skip = if l.kind == LinkKind::Over { 3 } else { 1 };
                        let legs: Vec<_> = l.legs.iter().skip(skip).filter(|g| g.za == 0.0 && g.zb == 0.0).collect();
                        legs.first().map_or(Vec::new(), |f| std::iter::once(f.a).chain(legs.iter().map(|g| g.b)).collect())
                    }),
                    Some(_) => Vec::new(),
                };
                if tail.len() >= 2 {
                    ramps.extend(segs(&tail));
                    let via = match (kind, by_tail) {
                        (LinkKind::Over, _) => Via::Over,
                        (_, true) => Via::TailHigh,
                        _ => Via::FloorHigh,
                    };
                    joins.push(Some(Return { lift, high: true, up: vec![], via: vec![], down: tail }));
                    lin.push(None);
                    lout.push(None);
                    vias.push(via);
                    if let Some((g, r)) = grid.as_mut() {
                        cut_item(g, &items[i].pts, *r);
                    }
                    continue;
                }
                let mut dirs = Vec::new();
                if !back && let Some(&q) = poly.len().checked_sub(2).and_then(|k| poly.get(k)) {
                    let m = dist(q, b);
                    if m > 1e-9 {
                        dirs.push(Point2::new((q.x - b.x) / m, (q.y - b.y) / m));
                    }
                }
                dirs.push(Point2::new((b.x - c.x) / len, (b.y - c.y) / len));
                let d0 = ramp_in(grid.as_ref().map(|(g, r)| (g, *r)), b, &dirs, lift, &clear_of).map_err(|e| format!("the return onto item {i}: {e}"))?;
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
        if lin.len() < joins.len() {
            lin.push(None);
            lout.push(None);
        }
        if let Some((g, r)) = grid.as_mut() {
            cut_item(g, &items[i].pts, *r);
        }
    }
    // The exit that ends each level: the last cut's end, on the grid with every cut.
    let last_out = match (dec.as_mut(), grid.as_ref(), items.last()) {
        (Some(d), Some((g, _)), Some(it)) => it.pts.last().map(|&e| {
            let dir = it.pts.len().checked_sub(2).and_then(|k| it.pts.get(k)).and_then(|&q| unit(q, e));
            let skip = own.last().and_then(|o| o.1);
            d.exit_led(g, e, dir, &Around { cuts: &cuts, skip, earlier: cuts.len(), ran: &|_| false })
        }),
        _ => None,
    };
    let origin: Vec<(usize, usize)> = items.iter().map(|it| it.origin).collect();
    let walks: Vec<Vec<Point2>> = items.into_iter().map(|it| it.pts).collect();
    let mut notes = p.notes.iter().map(|s| format!("adaptive (steered): {s}")).collect::<Vec<_>>();
    let mut seat = match helix[0] {
        // Walk 0 in the material by a plunge, as the entry asks: seated at
        // the seed with a helix radius of 0, in the material.
        Some((c, rh)) if rh <= 0.0 => {
            let tess = triangle_about(c, 0.01).map_err(|e| e.to_string())?;
            let found = dive_room(&tess, 0.0).ok_or("no dive room in the plunge seat's triangle")?;
            if dist(found, c) > 1e-6 {
                return Err(format!("the plunge seat's triangle finds ({:.6},{:.6}), not the seed", found.x, found.y));
            }
            notes.push(format!(
                "adaptive (steered): enters the closed pocket with a straight plunge at ({:.2}, {:.2}), as the entry setting asks; the plunge is exempt from the radial load limit",
                c.x, c.y
            ));
            EntryRoom { seed: found, clear: boundary_dist(open, found) - 1e-6, helix_r: 0.0, tess, in_air: false, restart_r: None, vleads: None }
        }
        // Walk 0 in the material (a closed pocket): seated as
        // `pocket_hsm::choose_entry` seats a helix, its centre the seed and
        // the first pass starting at `seed - (rh, 0)` on the cleared disc.
        Some((c, rh)) => {
            let tess = triangle_about(c, rh + 0.01).map_err(|e| e.to_string())?;
            let found = dive_room(&tess, rh + 1e-3).ok_or("no dive room in the helix seat's triangle")?;
            if dist(found, c) > 1e-6 {
                return Err(format!("the helix seat's triangle finds ({:.6},{:.6}), not the helix centre", found.x, found.y));
            }
            notes.push(format!(
                "adaptive (steered): enters the closed pocket with a helix of radius {rh:.2} mm about ({:.2}, {:.2}); the helix descent is exempt from the radial load limit, the first pass starts tangent on its cleared disc",
                c.x, c.y
            ));
            EntryRoom { seed: found, clear: boundary_dist(open, found) - 1e-6, helix_r: rh, tess, in_air: false, restart_r: None, vleads: None }
        }
        // As `seated` builds it with a helix radius of 0: the triangle the
        // ladder's `dive_room` finds the seed in, and the room about it.
        None => {
            let tess = triangle_about(seed, 0.01).map_err(|e| e.to_string())?;
            let found = dive_room(&tess, 0.0).ok_or("no dive room in the seat's triangle")?;
            if dist(found, seed) > 1e-6 {
                return Err(format!("the seat's triangle finds ({:.6},{:.6}), not the seed", found.x, found.y));
            }
            // The seat stays a radius-0 descent in the air; a piece cut off
            // later restarts with the helix the plan flew for it.
            let restart_r = Some(helix.iter().skip(1).flatten().map(|e| e.1).find(|r| *r > 0.0).unwrap_or(0.0));
            notes.push(format!("adaptive (steered): descends straight in the air at ({:.2}, {:.2}) whatever the entry setting", seed.x, seed.y));
            EntryRoom { seed: found, clear: boundary_dist(open, found) - 1e-6, helix_r: 0.0, tess, in_air: true, restart_r, vleads: None }
        }
    };
    if let Some(d) = &dec {
        notes.extend(d.notes());
        seat.vleads = Some(std::sync::Arc::new(VLeads {
            seat: lseat,
            joins_in: lin,
            joins_out: lout,
            last_out,
            misfit: d.misfit.len(),
            xy_misfit: d.xy_misfit.len(),
        }));
    }
    let pieces = helix.iter().skip(1).flatten().filter(|e| e.1 > 0.0).count();
    if pieces > 0 {
        notes.push(format!(
            "adaptive (steered): {pieces} piece(s) cut off from the air entered with a helix at the pass start; the helix descent is exempt from the radial load limit"
        ));
    }
    let plunged = helix.iter().skip(1).flatten().filter(|e| e.1 <= 0.0).count();
    if plunged > 0 {
        notes.push(format!(
            "adaptive (steered): {plunged} piece(s) cut off from the air entered with a straight plunge at the pass start, as the entry setting asks; the plunge is exempt from the radial load limit"
        ));
    }
    Ok(((walks, notes, PocketStrategy::Adaptive, Some(seat), joins), vias, origin))
}

/// How far a plan helix's radius may sit from the op's (mm).
const HELIX_R_TOL: f64 = 1e-6;

/// Notes of an entry flown otherwise than asked, beside the stand-in tails
/// of `entry_warn` (`is_entry_stand_in`): a shrunk helix, a helix moved off
/// the pass start, an entry from the air outside the stock box.
const ENTRY_FALLBACKS: [&str; 4] = [
    "fits only under its radius",
    "fits only away from the pass start",
    "would cross prior cuts",
    "outside the stock box instead",
];

/// The fewest descending chords a helix link has (one turn of the
/// planner's helix is 32).
const HELIX_MIN_CHORDS: usize = 8;

/// The first note that says the `entry` was flown otherwise than asked: a
/// stand-in entry or a fallback of [`ENTRY_FALLBACKS`]. The restart note of
/// [`RESTART_HELIX`] is not one for a Helix entry.
fn fallback_note(entry: Entry3D, notes: &[String]) -> Option<&String> {
    notes
        .iter()
        .filter(|n| !(entry == Entry3D::Helix && n.ends_with(RESTART_HELIX)))
        .find(|n| super::entry_warn::is_entry_stand_in(n) || ENTRY_FALLBACKS.iter().any(|f| n.contains(f)))
}

/// The refusal of a ramp or arc entry into stock that no start reaches from
/// the air: not built in Steered 2D Adaptive.
fn ramp_not_built(entry: Entry3D) -> String {
    format!("a {entry:?} entry into stock no start reaches from the air is not implemented in Steered 2D Adaptive: set the entry to Helix or Plunge")
}

/// The tail of the note of a pass start that a tool which is not
/// centre-cutting enters again with the helix (`descent_dive::restart`):
/// with a Helix entry that is the entry the op set, at the op's radius
/// (`EntryRoom::restart_r`), cleared against the prior cuts there and judged
/// by V1/V2/V3 after; not a stand-in. A ramp there stays refused.
const RESTART_HELIX: &str = "at a pass start inside a level - helix entry instead";

/// A helix link's centre and radius, read off its descending chords: the
/// pass starts at `s`, on the west side of the circle (`link::entry`), so
/// the centre is `s + (rh, 0)`. `None` when the link has too few chords or
/// one leaves the circle.
fn helix_of(l: &Link, s: Point2) -> Option<(Point2, f64)> {
    let chords: Vec<&Leg> = l.legs.iter().filter(|g| g.zb < g.za && dist(g.a, g.b) > 1e-12).collect();
    if chords.len() < HELIX_MIN_CHORDS {
        return None;
    }
    let ends = || chords.iter().flat_map(|g| [g.a, g.b]);
    let rh = 0.5 * ends().map(|q| dist(q, s)).fold(0.0, f64::max);
    if !(rh.is_finite() && rh > 1e-9) {
        return None;
    }
    let c = Point2::new(s.x + rh, s.y);
    let tol = 1e-6 * rh.max(1.0);
    ends().all(|q| (dist(q, c) - rh).abs() <= tol).then_some((c, rh))
}

/// A plunge link's point and radius 0: its descent is vertical and ends at
/// the walk start `s` on the floor. `None` otherwise.
fn plunge_of(l: &Link, s: Point2) -> Option<(Point2, f64)> {
    let down: Vec<&Leg> = l.legs.iter().filter(|g| g.zb < g.za).collect();
    let last = l.legs.last()?;
    let straight = !down.is_empty() && down.iter().all(|g| dist(g.a, s) <= 1e-6 && dist(g.b, s) <= 1e-6);
    (straight && last.zb == 0.0 && dist(last.b, s) <= 1e-6).then_some((s, 0.0))
}

/// Back-offs (in lifts) tried for a high return's ramp, longest first.
const RAMP_BACKS: [f64; 4] = [3.0, 1.5, 0.75, 0.25];
/// The ramp's length (mm) when only a straight descent at the start is left.
const STRAIGHT: f64 = 0.05;

/// The exact proof of a floor run tells stock apart down to this (mm):
/// a stand of stock thinner, or reaching less far into the run's
/// footprint, is not counted. Half the gouge tolerance.
const EXACT_RUN_TOL: f64 = 0.005;
/// Most boxes the exact proof of one run looks at before it gives up and
/// reads the run as in stock (the link then goes high): a count of work,
/// never the clock.
const EXACT_RUN_BOXES: usize = 4_000_000;

/// Does stock of the plan's `reach` stand in the footprint of the floor run
/// `poly` (the capsule of `r - SIDE_FILM` about it, as the feed-link check
/// takes a link's footprint), once the items before it are cut at the
/// tool's radius `r` with the discs of their helix or plunge entries
/// (`helix`, by plan walk)? The leads' cuts are left out, so the stock
/// reads large.
///
/// Read on exact distances, not on the planner's cells: the footprint is
/// split into boxes until each lies wholly out of it, wholly cut, wholly
/// out of the reach, or is under [`EXACT_RUN_TOL`] across; a box whose
/// centre stands in uncut stock more than [`EXACT_RUN_TOL`] inside the
/// footprint is stock. A failed boolean or a spent box budget reads as
/// stock (fail closed: the link goes high).
fn floor_run_meets_stock(reach: &Region, done: &[Item], helix: &[Option<(Point2, f64)>], poly: &[Point2], r: f64) -> bool {
    let rc = r - SIDE_FILM;
    if rc.is_nan() {
        return true;
    }
    if rc <= 0.0 || poly.len() < 2 {
        return false;
    }
    let Ok(cap) = Region::sweep(&[poly.to_vec()], rc) else { return true };
    // The reach within the footprint: its edges are few, so a point is
    // told inside and its distance to the edge read fast.
    let Ok(standing) = reach.intersect(&cap) else { return true };
    let Some((lo, hi)) = standing.bounds() else { return false };
    let edges: Vec<Seg> = standing
        .loops()
        .iter()
        .flat_map(|l| {
            let pts = l.points();
            (0..pts.len()).map(move |k| (pts[k], pts[(k + 1) % pts.len()]))
        })
        .collect();
    // The cuts that may reach the footprint, bucketed by the tool's radius:
    // a chord within the radius of a point is in its bucket or the eight
    // round it. A disc of an entry is a chord of no length with its own
    // radius.
    let m = r + EXACT_RUN_TOL;
    let near = |a: Point2, b: Point2| a.x.min(b.x) <= hi.x + m && a.x.max(b.x) >= lo.x - m && a.y.min(b.y) <= hi.y + m && a.y.max(b.y) >= lo.y - m;
    let mut cuts: Vec<(Seg, f64)> = Vec::new();
    for it in done {
        if let [q] = it.pts.as_slice() {
            cuts.push(((*q, *q), r));
        }
        cuts.extend(it.pts.windows(2).filter(|w| near(w[0], w[1])).map(|w| ((w[0], w[1]), r)));
        if it.back.is_none()
            && let Some(Some((c, rh))) = helix.get(it.origin.0)
        {
            cuts.push(((*c, *c), r + rh));
        }
    }
    let side = r.max(1e-3);
    let key = |p: Point2| ((p.x / side).floor() as i64, (p.y / side).floor() as i64);
    let mut buckets: std::collections::HashMap<(i64, i64), Vec<usize>> = std::collections::HashMap::new();
    for (k, &((a, b), rad)) in cuts.iter().enumerate() {
        // A chord goes in every bucket its box (grown by its radius past
        // the tool's) touches.
        let g = rad - r;
        let (k0, k1) = (key(Point2::new(a.x.min(b.x) - g, a.y.min(b.y) - g)), key(Point2::new(a.x.max(b.x) + g, a.y.max(b.y) + g)));
        if (k1.0 - k0.0).saturating_mul(k1.1 - k0.1) > 10_000 {
            return true;
        }
        for ix in k0.0..=k1.0 {
            for iy in k0.1..=k1.1 {
                buckets.entry((ix, iy)).or_default().push(k);
            }
        }
    }
    // How far inside the nearest cut `c` lies (> 0: cut), from the
    // buckets about it: exact up to the tool's radius out of every cut.
    let cut_depth = |c: Point2| {
        let (bx, by) = key(c);
        let mut best = f64::NEG_INFINITY;
        for ix in bx - 1..=bx + 1 {
            for iy in by - 1..=by + 1 {
                for &k in buckets.get(&(ix, iy)).map_or(&[][..], Vec::as_slice) {
                    let ((a, b), rad) = cuts[k];
                    best = best.max(rad - seg_point_dist(c, a, b));
                }
            }
        }
        best
    };
    let run_depth = |c: Point2| rc - poly.windows(2).map(|w| seg_point_dist(c, w[0], w[1])).fold(f64::INFINITY, f64::min);
    let edge_dist = |c: Point2| edges.iter().map(|&(a, b)| seg_point_dist(c, a, b)).fold(f64::INFINITY, f64::min);
    // Square boxes (centre, half side), from ones of half the radius.
    let h0 = 0.25 * r;
    let (nx, ny) = (((hi.x - lo.x) / (2.0 * h0)).ceil().max(1.0), ((hi.y - lo.y) / (2.0 * h0)).ceil().max(1.0));
    // A NaN count (no finite extent) gives up as a spent budget does.
    if (nx * ny).partial_cmp(&(EXACT_RUN_BOXES as f64)).is_none_or(|o| o.is_gt()) {
        return true;
    }
    let mut stack: Vec<(Point2, f64)> = Vec::new();
    for ix in 0..nx as usize {
        for iy in 0..ny as usize {
            stack.push((Point2::new(lo.x + (2 * ix + 1) as f64 * h0, lo.y + (2 * iy + 1) as f64 * h0), h0));
        }
    }
    let mut seen = 0usize;
    while let Some((c, h)) = stack.pop() {
        seen += 1;
        if seen > EXACT_RUN_BOXES {
            return true;
        }
        let d = h * std::f64::consts::SQRT_2;
        let rd = run_depth(c);
        if rd <= -d {
            continue; // wholly out of the footprint
        }
        let cd = cut_depth(c);
        if cd >= d {
            continue; // wholly cut
        }
        let inside = standing.contains(c);
        let ed = edge_dist(c);
        if !inside && ed >= d {
            continue; // wholly out of the reach
        }
        if inside && cd < 0.0 && rd > EXACT_RUN_TOL {
            return true; // uncut stock, past the film, in the footprint
        }
        if d <= EXACT_RUN_TOL {
            continue; // under the tolerance across
        }
        let q = 0.5 * h;
        for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
            stack.push((Point2::new(c.x + sx * q, c.y + sy * q), q));
        }
    }
    false
}

/// The distance from `p` to the segment `a -> b`.
fn seg_point_dist(p: Point2, a: Point2, b: Point2) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((p.x - a.x) * dx + (p.y - a.y) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (p.x - a.x - t * dx).hypot(p.y - a.y - t * dy)
}

/// Cut one item's path out of the replayed grid, at the tool's radius.
fn cut_item(g: &mut impl Stock, pts: &[Point2], r: f64) {
    if let Some(&p0) = pts.first() {
        g.cut(p0, p0, r);
    }
    for w in pts.windows(2) {
        g.cut(w[0], w[1], r);
    }
}

/// Where a high return's ramp starts: `b` backed off along a unit direction
/// of `dirs` (pointing from `b`), `3` lifts, else shorter, else a straight
/// descent (`STRAIGHT` mm). With a replayed grid and the tool's radius the
/// first back-off is taken whose rapid drop (a full disc at the ramp's top)
/// and ramp (the capsule `microlift` posts it in, as the feed-link check
/// takes it: `r - GOUGE_TOL - LINK_FIT`) stand in no stock; none: refused.
/// Without a grid: the first direction, 3 lifts. A ramp that passes over a
/// lift's foot of `feet` is not taken while another back-off is left.
fn ramp_in<S: Stock>(grid: Option<(&S, f64)>, b: Point2, dirs: &[Point2], lift: f64, feet: &[Point2]) -> Result<Point2, String> {
    let at = |d: Point2, f: f64| Point2::new(b.x + f * d.x, b.y + f * d.y);
    let Some(&first) = dirs.first() else { return Err("no heading to ramp in along".into()) };
    let Some((g, r)) = grid else { return Ok(at(first, 3.0 * lift)) };
    let side = r - GOUGE_TOL - LINK_FIT;
    let fits = |d0: Point2| g.clear(d0, d0, r) && g.clear(d0, b, side);
    let off_feet = |d0: Point2| !feet.iter().any(|&p| near((d0, b), p));
    let backs = || dirs.iter().flat_map(|&d| RAMP_BACKS.iter().map(move |&f| at(d, f * lift)));
    if let Some(d0) = backs().find(|&d0| off_feet(d0) && fits(d0)).or_else(|| backs().find(|&d0| fits(d0))) {
        return Ok(d0);
    }
    let d0 = at(first, STRAIGHT);
    if fits(d0) {
        return Ok(d0);
    }
    Err(format!(
        "stock stands in the drop or the ramp onto ({:.2}, {:.2}) at every back-off, and in its straight descent: refused (feed link in stock)",
        b.x, b.y
    ))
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
