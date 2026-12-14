//! Seam-map step 1 (reports/seam-map.md §7): the steered plan mapped to the
//! ladder's `Planned`, posted through `pocket_over_planned` and judged by the
//! verifier, so the crossing law (a), V1 and V3 are counted on the mapped
//! path with the links at their heights. Test only: no product path. Ours.

use crate::cl::{MoveKind, MoveRole, Toolpath};
use crate::entry::{Entry3D, dive_room};
use crate::geo2d::{Point2, Region};
use crate::machining2d::pocket_hsm::{EntryRoom, Planned, in_air, triangle_about};
use crate::machining2d::{PassStart, PocketParams, PocketStrategy, StartSide, zone_verify_region};
use crate::verify::{Mode, ToolGeom, VerifyContext, Warning, verify};

use super::super::boundary_dist;
use super::super::lift_link::{Return, lifts};
use super::super::zones::Map;
use super::link::LinkKind;
use super::plan::{Caps, Plan, plan};
use super::plan_tests::{ask, shapes};
use crate::load::DEFAULT_OPTIMAL_LOAD as LOAD;

const R: f64 = 5.0;
const TOP: f64 = 10.0;

/// How the mapper reached each walk: the source of every posted item.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Via {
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
}

/// How a floor link's rung is chosen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Rule {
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

/// The steered plan as the ladder's `Planned`, its descent seated as
/// `pocket_air_seat::seated` seats one (helix radius 0, the first point
/// kept), and how each walk is reached. `open`: the legal centres; `lift`:
/// the microlift's base lift. Refused by name: an empty plan, a helix or
/// plunge link (walk 0 in a closed pocket, or a later restart), a walk with
/// no link or two.
pub(super) fn mapped(p: &Plan, open: &Region, lift: f64, rule: Rule) -> Result<(Planned, Vec<Via>), String> {
    let walks: Vec<Vec<Point2>> = p.walks.iter().map(|w| w.pts.clone()).collect();
    let n = walks.len();
    let Some(&seed) = walks.first().and_then(|w| w.first()) else { return Err("the plan has no walk".into()) };
    let mut into = vec![None; n];
    for (i, l) in &p.links {
        if *i == 0 || *i >= n {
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
    // The low traverses so far: (a, b, rung).
    let mut low: Vec<(Point2, Point2, usize)> = Vec::new();
    // The descending runs so far (XY), every link's.
    let mut ramps: Vec<(Point2, Point2)> = Vec::new();
    let rpr = crate::machining2d::microlift::RUN_PER_RISE;
    let tail = |a: Point2, b: Point2, h: f64| {
        let len = dist(a, b);
        let f = if len > 1e-12 { ((h * rpr) / len).min(1.0) } else { 1.0 };
        (Point2::new(b.x - (b.x - a.x) * f, b.y - (b.y - a.y) * f), b)
    };
    let mut joins = vec![None];
    let mut vias = vec![Via::Air];
    for i in 1..n {
        let Some(l) = into[i] else { return Err(format!("walk {i} has no link")) };
        let (Some(&a), Some(&b)) = (walks[i - 1].last(), walks[i].first()) else { return Err(format!("walk {i} is empty")) };
        let (la, lb) = match (l.legs.first(), l.legs.last()) {
            (Some(f), Some(t)) => (f.a, t.b),
            _ => return Err(format!("the link onto walk {i} has no leg")),
        };
        if dist(la, a) > 1e-6 || dist(lb, b) > 1e-6 {
            return Err(format!("the link onto walk {i} runs ({:.3},{:.3})->({:.3},{:.3}), not from the last walk's end to the start", la.x, la.y, lb.x, lb.y));
        }
        let kind = if rule == Rule::OverLow && l.kind == LinkKind::Over { LinkKind::Floor } else { l.kind };
        let chord_free = |k: usize| !low.iter().any(|&(c, d, j)| j == k && seg_cross(a, b, c, d));
        let tail_free = |k: usize| {
            let (c, d) = tail(a, b, rungs[k]);
            rule == Rule::Chord || !ramps.iter().any(|&(e, f)| seg_cross(c, d, e, f))
        };
        let floor_rung = (kind == LinkKind::Floor).then(|| (0..rungs.len()).find(|&k| chord_free(k) && tail_free(k))).flatten();
        let by_tail = kind == LinkKind::Floor && floor_rung.is_none() && (0..rungs.len()).any(chord_free);
        let (ret, via) = match (kind, floor_rung) {
            (LinkKind::Floor, Some(k)) => {
                low.push((a, b, k));
                ramps.push(tail(a, b, rungs[k]));
                (Return { lift: rungs[k], high: false, up: vec![], via: vec![], down: vec![b] }, Via::Floor(k))
            }
            (kind, _) => {
                // `down` needs two points (`microlift::try_prof`): back off
                // along the start's heading by 3 lifts.
                let Some(&c) = walks[i].get(1) else { return Err(format!("walk {i} has one point")) };
                let len = dist(b, c);
                if len <= 1e-9 {
                    return Err(format!("walk {i} has no heading"));
                }
                let d0 = Point2::new(b.x - 3.0 * lift * (c.x - b.x) / len, b.y - 3.0 * lift * (c.y - b.y) / len);
                ramps.push((d0, b));
                let via = match (kind, by_tail) {
                    (LinkKind::Over, _) => Via::Over,
                    (_, true) => Via::TailHigh,
                    _ => Via::FloorHigh,
                };
                (Return { lift, high: true, up: vec![], via: vec![], down: vec![d0, b] }, via)
            }
        };
        joins.push(Some(ret));
        vias.push(via);
    }
    // As `seated` builds it with a helix radius of 0: the triangle the
    // ladder's `dive_room` finds the seed in, and the room about it.
    let tess = triangle_about(seed, 0.01).map_err(|e| e.to_string())?;
    let found = dive_room(&tess, 0.0).ok_or("no dive room in the seat's triangle")?;
    if dist(found, seed) > 1e-6 {
        return Err(format!("the seat's triangle finds ({:.6},{:.6}), not the seed", found.x, found.y));
    }
    let seat = EntryRoom { seed: found, clear: boundary_dist(open, found) - 1e-6, helix_r: 0.0, tess, in_air: true };
    let mut notes = p.notes.iter().map(|s| format!("adaptive (steered): {s}")).collect::<Vec<_>>();
    notes.push(format!("adaptive (steered): descends straight in the air at ({:.2}, {:.2}): no helix fits beside the stock", seed.x, seed.y));
    Ok(((walks, notes, PocketStrategy::Adaptive, Some(seat), joins), vias))
}

fn dist(a: Point2, b: Point2) -> f64 {
    (b.x - a.x).hypot(b.y - a.y)
}

/// A proper crossing of segments ab and cd (a shared end is no crossing).
fn seg_cross(a: Point2, b: Point2, c: Point2, d: Point2) -> bool {
    let o = |p: Point2, q: Point2, r: Point2| (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    let (d1, d2, d3, d4) = (o(c, d, a), o(c, d, b), o(a, b, c), o(a, b, d));
    let eps = 1e-9;
    ((d1 > eps && d2 < -eps) || (d1 < -eps && d2 > eps)) && ((d3 > eps && d4 < -eps) || (d3 < -eps && d4 > eps))
}

fn params(entry: Entry3D, stepdown: f64, rho: Option<f64>, centre_cut: bool) -> PocketParams {
    let mut links = crate::links::Links::PLANAR;
    links.tune.min_radius = rho;
    links.approach.center_cutting = centre_cut;
    PocketParams {
        blend_radius: None,
        tool_diameter: 2.0 * R,
        stepover: 3.0,
        stock_to_leave: 0.0,
        clearance_z: 25.0,
        retract_z: None,
        top_z: TOP,
        bottom_z: 0.0,
        stepdown,
        feed: 800.0,
        plunge_feed: 200.0,
        climb: true,
        strategy: PocketStrategy::Adaptive,
        entry,
        helix_radius: 2.0,
        optimal_load: LOAD,
        blend_turns: false,
        links,
    }
}

/// The posted path of the mapped plan and the region its verdicts read.
fn posted(area: &Region, stock: &Region, open: &Region, planned: Planned, p: &PocketParams) -> Result<(Toolpath, Region), String> {
    let side = StartSide { start: PassStart::Outside, stock: Some(stock.clone()), around_part: false };
    let seam = crate::machining3d::LevelSeam::default();
    let path = crate::machining2d::pocket_over::pocket_over_planned(area, open, p, Vec::new(), false, &[], &[], &side, &seam, Some((planned, open.clone())))
        .map_err(|e| e.to_string())?;
    let region = zone_verify_region(area.clone(), Some(stock), true, R, 0.0).map_err(|e| e.to_string())?;
    Ok((path, region))
}

fn judged(path: &Toolpath, region: &Region, stock: &Region, centre_cut: bool) -> Vec<Warning> {
    let tool = ToolGeom { radius: R, nose_radius: 0.0, flute_len: 30.0, shank_radius: R, shank_len: 40.0, holder_radius: 20.0, holder_len: 60.0 };
    let cx = VerifyContext {
        region,
        stock: Some(stock),
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: TOP,
        clearance_z: 25.0,
        gouge_tol: 0.01,
        z_tol: 1e-6,
        center_cutting: Some(centre_cut),
        ..Default::default()
    };
    verify(path, &cx)
}

/// Each move's source: (walk index or `None` for the moves before the
/// walk's cut, level) from the maximal runs of `Cut` moves, in order. `Err`
/// where the runs are not walks x levels.
fn sources(path: &Toolpath, walks: usize, levels: usize) -> Result<Vec<(usize, bool, usize)>, String> {
    let mut out = Vec::with_capacity(path.moves.len());
    let mut run = 0usize;
    let mut in_cut = false;
    for i in 0..path.moves.len() {
        let cut = path.role_of(i) == Some(MoveRole::Cut);
        if cut && !in_cut {
            run += 1;
        }
        in_cut = cut;
        // A move before the run's cut belongs to the item that reaches it.
        let k = if cut { run - 1 } else { run };
        out.push((k % walks.max(1), cut, k / walks.max(1)));
    }
    if run != walks * levels {
        return Err(format!("{run} cut runs for {walks} walks x {levels} levels"));
    }
    Ok(out)
}

/// The move indices a warning names.
fn at(w: &Warning) -> Vec<usize> {
    match w {
        Warning::Crossing { moves } => moves.to_vec(),
        Warning::FeedLinkInStock { at, .. } | Warning::AirDescentHitsStock { at, .. } | Warning::CenterCutPlunge { at } | Warning::Gouge { at } | Warning::RapidInStock { at } => vec![*at],
        other => {
            let s = format!("{other:?}");
            s.split("at: ").nth(1).and_then(|t| t.split(|c: char| !c.is_ascii_digit()).next()).and_then(|d| d.parse().ok()).into_iter().collect()
        }
    }
}

fn name(w: &Warning) -> String {
    format!("{w:?}").split([' ', '{', '(']).next().unwrap_or("?").to_string()
}

/// The steer item a move comes from, in words.
fn cause(p: &Plan, vias: &[Via], src: &[(usize, bool, usize)], path: &Toolpath, i: usize) -> String {
    let Some(&(w, cut, lv)) = src.get(i) else { return format!("move {i}: no source") };
    let m = &path.moves[i];
    let role = path.role_of(i).map_or("untagged".to_string(), |r| format!("{r:?}"));
    let what = if cut {
        let wk = &p.walks[w];
        if wk.loops > 0 {
            format!("loop walk {w} ({} loops, way-back not split)", wk.loops)
        } else if wk.against {
            format!("conventional lap {w}")
        } else {
            format!("pass {w}")
        }
    } else if w == 0 {
        if lv == 0 { "entry (walk 0 from the air)".into() } else { format!("level change onto level {lv}") }
    } else {
        match vias.get(w) {
            Some(Via::Floor(k)) => format!("floor link onto {w} (rung {k})"),
            Some(Via::FloorHigh) => format!("floor link onto {w} (every rung crossed: high)"),
            Some(Via::Over) => format!("over link onto {w}"),
            Some(Via::TailHigh) => format!("floor link onto {w} (ramp crossed: high)"),
            _ => format!("item {w}"),
        }
    };
    format!("{what}, level {lv}, {role} {:?} ({:.2},{:.2},{:.3})->({:.2},{:.2},{:.3})", m.kind, m.from.x, m.from.y, m.from.z, m.to.x, m.to.y, m.to.z)
}

/// The first moves up to the first cut: (kind, role, z from, z to, XY
/// distance from `seed`), as the ladder emits the air seat's descent.
fn descent_head(path: &Toolpath, seed: Point2) -> Vec<String> {
    path.moves
        .iter()
        .enumerate()
        .take_while(|(i, _)| path.role_of(*i) != Some(MoveRole::Cut))
        .map(|(i, m)| format!("{:?} {:?} z {:.3}->{:.3} at {:.4} mm off the seed", m.kind, path.role_of(i), m.from.z, m.to.z, dist(Point2::new(m.to.x, m.to.y), seed)))
        .collect()
}

/// One posted case: its counts and causes, as lines.
#[allow(clippy::too_many_arguments)]
fn one_case(id: &str, rho: Option<f64>, levels_asked: usize, area: &Region, stock: &Region, open: &Region, p: &Plan, entry: Entry3D, centre_cut: bool, rule: Rule) -> String {
    let stepdown = TOP / levels_asked as f64;
    let pp = params(entry, stepdown, rho, centre_cut);
    let tag = format!("{id} r{} L{levels_asked}", rho.map_or(0.0, |r| r));
    let (planned, vias) = match mapped(p, open, pp.links.tune.lift(), rule) {
        Ok(x) => x,
        Err(e) => return format!("CASE {tag}: NOT MAPPED: {e}"),
    };
    let seed = planned.3.as_ref().map_or(Point2::new(f64::NAN, f64::NAN), |s| s.seed);
    let seat_gate = in_air(stock, seed, R);
    let rungs: Vec<usize> = (0..5).map(|k| vias.iter().filter(|v| **v == Via::Floor(k)).count()).collect();
    let (high, over) = (vias.iter().filter(|v| **v == Via::FloorHigh).count(), vias.iter().filter(|v| **v == Via::Over).count());
    let tail_high = vias.iter().filter(|v| **v == Via::TailHigh).count();
    let raw = super::super::guard::crossing_pairs(&planned.0);
    let raw_line = format!(
        "\n   2D steer walks cross (guard::crossing_pairs, walk pairs): {} {:?}; first at {:?}",
        raw.len(),
        raw.iter().take(12).collect::<Vec<_>>(),
        super::super::guard::first_crossing(&planned.0).map(|q| (format!("{:.3}", q.x), format!("{:.3}", q.y)))
    );
    let t0 = std::time::Instant::now();
    // A refused post: said, then counted on the walks before the refused link.
    let (path, region, nwalks, head) = match posted(area, stock, open, planned.clone(), &pp) {
        Ok((path, region)) => (path, region, p.walks.len(), String::new()),
        Err(e) => {
            let (why, k) = refused_at(area, stock, open, &planned, &vias, &pp);
            let Some(k) = k.filter(|&k| k > 0) else { return format!("CASE {tag}: POST REFUSED: {e}{raw_line}\n   {why}") };
            let cut = (planned.0[..k].to_vec(), planned.1.clone(), planned.2, planned.3.clone(), planned.4[..k].to_vec());
            match posted(area, stock, open, cut, &pp) {
                Ok((path, region)) => (path, region, k, format!(" POST REFUSED: {e}\n   {why}\n   COUNTED ON THE PREFIX of walks 0..{k} of {}:", p.walks.len())),
                Err(e2) => return format!("CASE {tag}: POST REFUSED: {e}{raw_line}\n   {why}; the prefix too: {e2}"),
            }
        }
    };
    let levels = crate::machining2d::equal_steps::cut_levels_for(pp.top_z, &pp.links.approach, pp.bottom_z, pp.stepdown).map_or(0, |v| v.len());
    let warns = judged(&path, &region, stock, centre_cut);
    let secs = t0.elapsed().as_secs_f64();
    let mut out = format!(
        "CASE {tag}:{head} levels {levels}, walks {nwalks} (loop walks at {:?}, against {}), whole plan: links floor by rung {rungs:?}, floor high {high}, floor high by its ramp {tail_high}, over {over}; seat {:.2},{:.2} passes the in_air gate: {seat_gate}; moves {}; post+verify {secs:.1} s",
        p.walks.iter().enumerate().filter(|(_, w)| w.loops > 0).map(|(i, _)| i).collect::<Vec<_>>(),
        p.walks.iter().filter(|w| w.against).count(),
        seed.x,
        seed.y,
        path.moves.len()
    );
    let refusal = path.notes.iter().any(|n| n.contains(crate::approach::MICROLIFT_REFUSAL));
    let fallback = (0..path.moves.len()).filter(|&i| path.moves[i].kind == MoveKind::Plunge && path.role_of(i) == Some(MoveRole::Descent { in_air: false })).count();
    out += &raw_line;
    let judged_links = (0..path.moves.len()).filter(|&i| path.moves[i].kind != MoveKind::Rapid && matches!(path.role_of(i), Some(MoveRole::FloorLink | MoveRole::AwayLink | MoveRole::Lead))).count();
    let air_desc = (0..path.moves.len()).filter(|&i| path.moves[i].kind != MoveKind::Rapid && path.role_of(i) == Some(MoveRole::Descent { in_air: true })).count();
    out += &format!("\n   microlift refusal note: {refusal}; Plunge tagged Descent{{in_air:false}}: {fallback}; moves V1 judges {judged_links}, V3 judges {air_desc}");
    out += &format!("\n   descent: {}", descent_head(&path, seed).join(" | "));
    let src = sources(&path, nwalks, levels);
    if let Err(e) = &src {
        out += &format!("\n   SOURCES: {e} (causes below read by run index only)");
    }
    let src = src.unwrap_or_else(|_| Vec::new());
    let blocking: Vec<&Warning> = warns.iter().filter(|w| w.blocks_post()).collect();
    let count = |k: &str| blocking.iter().filter(|w| name(w) == k).count();
    out += &format!(
        "\n   COUNTS Crossing {} FeedLinkInStock {} AirDescentHitsStock {} other blocking {} (advisory {})",
        count("Crossing"),
        count("FeedLinkInStock"),
        count("AirDescentHitsStock"),
        blocking.len() - count("Crossing") - count("FeedLinkInStock") - count("AirDescentHitsStock"),
        warns.len() - blocking.len()
    );
    if !src.is_empty() {
        // The walk pairs the posted crossings name (both moves in cut), against the 2D pairs.
        let mut posted_pairs: Vec<(usize, usize)> = blocking
            .iter()
            .filter_map(|w| if let Warning::Crossing { moves: [i, j] } = w { Some((src[*i], src[*j])) } else { None })
            .filter(|(a, b)| a.1 && b.1)
            .map(|(a, b)| (a.0.min(b.0), a.0.max(b.0)))
            .collect();
        posted_pairs.sort_unstable();
        posted_pairs.dedup();
        let not_2d: Vec<&(usize, usize)> = posted_pairs.iter().filter(|q| !raw.contains(q)).collect();
        let link_x = blocking.iter().filter(|w| matches!(w, Warning::Crossing { moves: [i, j] } if !(src[*i].1 && src[*j].1))).count();
        out += &format!("\n   posted crossing walk pairs {} (same walk {}), not crossing in 2D {:?}; crossings with a non-cut move {link_x}", posted_pairs.len(), posted_pairs.iter().filter(|q| q.0 == q.1).count(), not_2d);
    }
    let mut kinds: Vec<String> = blocking.iter().map(|w| name(w)).collect();
    kinds.sort();
    kinds.dedup();
    for k in kinds {
        let these: Vec<&&Warning> = blocking.iter().filter(|w| name(w) == k).collect();
        out += &format!("\n   {k} x{}:", these.len());
        // Group by cause class (the words before the first comma of each named move).
        let mut groups: std::collections::BTreeMap<String, (usize, String)> = Default::default();
        for w in &these {
            let words: Vec<String> = at(w).into_iter().map(|i| cause(p, &vias, &src, &path, i)).collect();
            let class: String = words.iter().map(|s| s.split(',').next().unwrap_or("").split(" onto").next().unwrap_or("").split(|c: char| c.is_ascii_digit()).next().unwrap_or("").trim().to_string()).collect::<Vec<_>>().join(" x ");
            let extra = match w {
                Warning::FeedLinkInStock { mm, .. } | Warning::AirDescentHitsStock { mm, .. } => format!(" {mm:.4} mm"),
                _ => String::new(),
            };
            let e = groups.entry(class).or_insert((0, format!("{}{extra}", words.join(" || "))));
            e.0 += 1;
        }
        for (class, (c, first)) in groups {
            out += &format!("\n      [{c}] {class}: first: {first}");
        }
    }
    out
}

/// The first walk whose link the emitter refuses: the plan cut after
/// walk `k` is posted for each `k` until one is refused.
fn refused_at(area: &Region, stock: &Region, open: &Region, planned: &Planned, vias: &[Via], pp: &PocketParams) -> (String, Option<usize>) {
    for k in 1..=planned.0.len() {
        let cut = (planned.0[..k].to_vec(), planned.1.clone(), planned.2, planned.3.clone(), planned.4[..k].to_vec());
        if let Err(e) = posted(area, stock, open, cut, pp) {
            let w = k - 1;
            let (a, b) = (planned.0.get(w.wrapping_sub(1)).and_then(|v| v.last()).copied(), planned.0[w].first().copied());
            let tails = tails(planned);
            let hit: Vec<usize> = match tails.get(w).copied().flatten() {
                Some((c, d)) => (1..w).filter(|&j| tails[j].is_some_and(|(p, q)| seg_cross(c, d, p, q))).collect(),
                None => Vec::new(),
            };
            return (format!("first refused with walk {w}, reached by {:?} {:?}: from {a:?} to {b:?}; its descending tail crosses the tails of the links onto walks {hit:?} ({e})", vias.get(w), planned.4[w]), Some(w));
        }
    }
    ("every prefix posts".into(), None)
}

/// The XY of each link's descending run, as `microlift::profile` posts
/// it: a low return's last `lift * RUN_PER_RISE` of its straight run, a
/// high one's `down`. Two of them cross in law (a) whatever their rungs:
/// their depth bands overlap.
fn tails(planned: &Planned) -> Vec<Option<(Point2, Point2)>> {
    let rpr = crate::machining2d::microlift::RUN_PER_RISE;
    (0..planned.0.len())
        .map(|i| {
            let r = planned.4.get(i)?.as_ref()?;
            let b = *r.down.last()?;
            if r.high {
                return Some((*r.down.first()?, b));
            }
            let a = *planned.0.get(i.checked_sub(1)?)?.last()?;
            let len = dist(a, b);
            let f = if len > 1e-12 { ((r.lift * rpr) / len).min(1.0) } else { 1.0 };
            Some((Point2::new(b.x - (b.x - a.x) * f, b.y - (b.y - a.y) * f), b))
        })
        .collect()
}

/// The 8 steered plans (4 shapes x 2 radii), with their legal centres.
fn plans(only: &str) -> Vec<(String, Option<f64>, Region, Region, Region, Result<Plan, String>)> {
    let mut jobs = Vec::new();
    for (id, _, area, stock) in shapes() {
        if !only.is_empty() && !only.split(',').any(|o| o == id) {
            continue;
        }
        for rho in [None, Some(2.0)] {
            jobs.push((id.clone(), rho, area.clone(), stock.clone()));
        }
    }
    std::thread::scope(|s| {
        let hs: Vec<_> = jobs
            .into_iter()
            .map(|(id, rho, area, stock)| {
                s.spawn(move || {
                    let a = ask(rho);
                    let open = Map::new(&area, &stock, &a).map(|m| m.legal).unwrap_or_default();
                    let res = plan(&area, &stock, &a, LOAD, true, Caps::default());
                    (id, rho, area, stock, open, res)
                })
            })
            .collect();
        hs.into_iter().map(|h| h.join().unwrap_or_else(|_| panic!("a plan panicked"))).collect()
    })
}

fn entry_of(s: &str) -> Entry3D {
    if s.eq_ignore_ascii_case("helix") { Entry3D::Helix } else { Entry3D::Plunge }
}

/// Seam-map step 1: the counts of the 16 cases (ACC-2, S, T, Q; minimum
/// radius none and 2 mm; one level and three) on the mapped path.
/// `MAPPED_ONLY` narrows the shapes; `MAPPED_ENTRY` (plunge, the default, or
/// helix) the entry; `MAPPED_CC=0` a tool that is not centre-cutting;
/// `MAPPED_RULE` the rung rule (`tail`, the default; `chord`; `overlow`, the
/// V1 control).
#[test]
#[ignore = "seam-map step 1 counts: release, minutes"]
fn mapped_counts() {
    let only = std::env::var("MAPPED_ONLY").unwrap_or_default();
    let entry = entry_of(&std::env::var("MAPPED_ENTRY").unwrap_or_default());
    let cc = std::env::var("MAPPED_CC").map_or(true, |v| v != "0");
    let rule = match std::env::var("MAPPED_RULE").unwrap_or_default().as_str() {
        "chord" => Rule::Chord,
        "overlow" => Rule::OverLow,
        _ => Rule::Tail,
    };
    let ps = plans(&only);
    let lines: Vec<String> = std::thread::scope(|s| {
        let hs: Vec<_> = ps
            .iter()
            .flat_map(|(id, rho, area, stock, open, res)| [1usize, 3].map(move |lv| (id, *rho, area, stock, open, res, lv)))
            .map(|(id, rho, area, stock, open, res, lv)| {
                s.spawn(move || match res {
                    Ok(p) => one_case(id, rho, lv, area, stock, open, p, entry, cc, rule),
                    Err(e) => format!("CASE {id} r{} L{lv}: PLAN REFUSED: {e}", rho.map_or(0.0, |r| r)),
                })
            })
            .collect();
        hs.into_iter().map(|h| h.join().unwrap_or_else(|_| "CASE ?: a case panicked".into())).collect()
    });
    println!("entry {entry:?}, centre cutting {cc}, rung rule {rule:?}");
    for l in &lines {
        println!("{l}");
    }
    assert!(!lines.iter().any(|l| l.contains("panicked")));
}

/// Pins how the ladder emits the air seat of helix radius 0, on S (no
/// radius, one level): under Helix (either tool) and Plunge (a centre-cutting
/// tool) every feed before the first cut is a vertical descent at the seed
/// stated in air (V3 judges it); under Plunge with a tool that is not
/// centre-cutting the descent stands in as a ramp along the first cut,
/// stated not in air (V3 never judges it).
#[test]
#[ignore = "seam-map step 1 pin: release"]
fn mapped_air_seat_descent() {
    let ps = plans("S");
    let Some((_, _, area, stock, open, Ok(p))) = ps.iter().find(|x| x.1.is_none()) else { panic!("no plan of S") };
    for entry in [Entry3D::Helix, Entry3D::Plunge] {
        for cc in [true, false] {
            let pp = params(entry, TOP, None, cc);
            let Ok((planned, _)) = mapped(p, open, pp.links.tune.lift(), Rule::Tail) else { panic!("not mapped") };
            let seed = planned.3.as_ref().map_or(Point2::new(0.0, 0.0), |s| s.seed);
            match posted(area, stock, open, planned, &pp) {
                Ok((path, region)) => {
                    let w = judged(&path, &region, stock, cc);
                    let v3 = w.iter().filter(|w| matches!(w, Warning::AirDescentHitsStock { .. })).count();
                    let v2 = w.iter().filter(|w| matches!(w, Warning::CenterCutPlunge { .. })).count();
                    let notes: Vec<&String> = path.notes.iter().filter(|n| n.contains("entry") || n.contains("helix") || n.contains("plunge")).collect();
                    println!("SEAT {entry:?} cc {cc}: V3 {v3} V2 {v2}\n   {}\n   notes {notes:?}", descent_head(&path, seed).join("\n   "));
                    let first_cut = (0..path.moves.len()).find(|&i| path.role_of(i) == Some(MoveRole::Cut)).unwrap_or(path.moves.len());
                    let head: Vec<usize> = (0..first_cut).filter(|&i| path.moves[i].kind != MoveKind::Rapid).collect();
                    assert!(!head.is_empty(), "{entry:?} cc {cc}: no descent");
                    let in_air = entry == Entry3D::Helix || cc;
                    for &i in &head {
                        let m = &path.moves[i];
                        assert_eq!(path.role_of(i), Some(MoveRole::Descent { in_air }), "{entry:?} cc {cc}: move {i}");
                        if in_air {
                            let off = dist(Point2::new(m.from.x, m.from.y), seed).max(dist(Point2::new(m.to.x, m.to.y), seed));
                            assert!(off <= 1e-5 && m.to.z < m.from.z, "{entry:?} cc {cc}: move {i} is not a descent at the seed ({off} mm off)");
                        }
                    }
                    assert_eq!(v3, 0, "{entry:?} cc {cc}");
                }
                Err(e) => panic!("SEAT {entry:?} cc {cc}: POST REFUSED: {e}"),
            }
        }
    }
}
