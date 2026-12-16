//! The whole plan of the steered prototype: find a start (`link`), run a
//! pass (`path`), cut it into the stock grid, link to the next start, until
//! no reachable stock is left or a cap is hit. A stop by a cap is written
//! into the notes. The concept is the user's (2D Adaptive ledger, DM,
//! 2026-12-14); the driver is ours.

use crate::geo2d::{Point2, Region};

use super::super::zones::{Ask, Map};
use super::barrier::{Barrier, first_crossing};
use super::fence::Fence;
use super::dual::{Dual, arcfront_on, film_on, wall_on};
use super::grid::{Grid, cell_for};
use super::link::{self, Entry, Feature, Link, LinkKind, Want};
use super::loops;
use super::overlap::Cutter;
use super::path::{End, INSET, Law, Pose, RADIUS_TOL, Start, Steer, densified, head_holds, min_radius, smoothed_holding};
use super::stock::{Squares, Stock};

/// The steering turn (mm) where no minimum cutting radius is asked: the
/// sharpest gate 2 ran at.
pub(in crate::machining2d) const FREE_TURN: f64 = 0.5;
/// One step of the cutter (mm).
const STEP: f64 = 0.2;
/// The cut tolerance the grid is sized by (mm).
const TOL: f64 = 0.02;
/// A pass that clears less than this (mm2) is barren: taken back, its
/// start not tried again.
const MIN_CLEAR: f64 = 0.5;
/// No start is tried again within this (mm) of a barren one.
const BAN: f64 = 2.0;
/// A pass shorter than this (mm) is short: where [`SHORT_ROW`] come in a
/// row, plain passes cannot clear the place, and loops are tried there.
const SHORT: f64 = 20.0;
const SHORT_ROW: usize = 3;
/// A minimum cutting radius that closes at least this share (%) of the
/// stock in the area to the tool is named first in the notes.
const CLOSED_NOTE: f64 = 1.0;
/// Where a loop's cut meets the cut before it on their shared edge run,
/// this many chords (and mm) at most join the lifted way back before it.
const MOVE_CHORDS: usize = 2;
const MOVE_LEN: f64 = 0.4;
/// No loops are tried again within this many radii of where they failed.
const LOOP_BAN_PER_R: f64 = 1.0;

/// When a plan gives up. Work counts only, never the clock: the same input
/// gives the same plan on any machine.
#[derive(Clone, Copy, Debug)]
pub(in crate::machining2d) struct Caps {
    pub passes: usize,
    /// Barren starts in a row.
    pub barren: usize,
    /// Laps of the planning loop (each tries a start, a barren one too):
    /// the budget that makes every plan end.
    pub steps: usize,
}

impl Default for Caps {
    fn default() -> Caps {
        Caps { passes: 600, barren: 40, steps: 20_000 }
    }
}

/// The cap that ended a plan early (`Plan::stop`), for the adapter to read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::machining2d) enum Stop {
    /// [`Caps::passes`] passes are planned.
    Passes,
    /// [`Caps::barren`] barren starts in a row.
    Barren,
    /// [`Caps::steps`] laps are spent.
    Steps,
    /// No cap ended the plan, yet no start was found (or the way in was
    /// refused) with [`UNREACHED_PCT`] or more of the reach standing: `bp`
    /// is that rest in basis points (1/100 %). The notes name why.
    Unreached { bp: u32 },
}

/// The rest (%) at or over which a plan that no cap ended carries
/// [`Stop::Unreached`]: the share the reach pins of the steer tests allow.
pub(in crate::machining2d) const UNREACHED_PCT: f64 = 0.5;

/// One pass as cut.
#[derive(Clone, Debug)]
pub(in crate::machining2d) struct Walk {
    pub pts: Vec<Point2>,
    /// The most overlap (of D) along each segment.
    pub loads: Vec<f64>,
    pub end: End,
    /// The pass runs against the asked milling direction (conventional
    /// where climb is asked): taken only where that start is reached
    /// straight at the floor and none in the asked direction is.
    pub against: bool,
    /// The loops of a pass run down a narrow lane (0: a plain pass).
    pub loops: usize,
    /// Per loop, the indices into `pts` where its cut ends (half and taper)
    /// and where its way back ends (empty: a plain pass).
    pub spans: Vec<(usize, usize)>,
}

#[derive(Clone, Debug)]
pub(in crate::machining2d) struct Plan {
    pub keep: Region,
    pub reach: Region,
    pub walks: Vec<Walk>,
    /// The link onto each walk but the first: (walk index, link).
    pub links: Vec<(usize, Link)>,
    pub notes: Vec<String>,
    /// The cap that ended the plan, if one did (it is also in the notes).
    pub stop: Option<Stop>,
    pub limit: f64,
    pub bite: f64,
    /// Of the cells the tool can reach, the share left (%).
    pub rest_pct: f64,
    pub cell: f64,
    /// The centres of the 1 mm squares where stock is left (any cell).
    pub left: Vec<Point2>,
    /// Of the stock in the area, the share (%) the tool reaches with no
    /// minimum cutting radius and not with the asked one: left uncut by
    /// that radius, named first in the notes.
    pub closed_pct: f64,
}

impl Plan {
    pub fn worst(&self) -> f64 {
        self.walks.iter().flat_map(|w| w.loads.iter().copied()).fold(0.0, f64::max)
    }
}

/// Test knob: `STEER_ASKED_ONLY` keeps every pass to the asked direction.
#[cfg(test)]
fn asked_only() -> bool {
    std::env::var_os("STEER_ASKED_ONLY").is_some()
}
#[cfg(not(test))]
const fn asked_only() -> bool {
    false
}

/// The plan of `area` on `stock` for the tool, limit and minimum cutting
/// radius of `ask`, steered to the overlap `load` (of D); where no start is
/// reachable from air or cleared floor the tool goes in by a helix of
/// `ask.helix_r` or, at 0, a plunge (`centre_cut`: the tool may plunge).
/// `Err` names why there is none.
pub(in crate::machining2d) fn plan(area: &Region, stock: &Region, ask: &Ask, load: f64, centre_cut: bool, caps: Caps) -> Result<Plan, String> {
    let map = Map::new(area, stock, ask).map_err(|e| format!("map: {e}"))?;
    let r = ask.r;
    // Under a minimum radius `rho` the passes are steered a hair wider: a
    // corner between two steps of a turn at `turn` is drawn rounded
    // ([`densified`]) at about `turn·cos(STEP/2·turn)`, half a step's sagitta
    // under it, so steering at `rho + STEP²/8·rho` and the tolerance keeps
    // the drawn arcs at `rho` or wider.
    let rho = ask.tune.min_radius;
    let turn = rho.map_or(FREE_TURN, |m| m + STEP * STEP / (8.0 * m) + RADIUS_TOL);
    // Under a minimum radius the walks are drawn to its arc tolerance.
    let dense = ask.tune.min_radius.map(crate::machining2d::min_turn::fine);
    let law = Law { r, target: load, limit: ask.limit, bite: ask.bite, turn, climb: ask.climb, step: STEP };
    if !(load.is_finite() && load > law.bite && load <= law.limit && turn.is_finite() && turn > 0.0) {
        return Err(format!("the steered plan needs a load over the bite and up to the limit, and a turn above 0 (load {load}, turn {turn})"));
    }
    let hard = Fence::new(&map.legal)?;
    let inset = map.legal.offset_round(-INSET, 2.5e-4).map_err(|e| format!("inset: {e}"))?;
    let fence = Fence::new(&inset)?;
    let study = super::stats::on();
    let mut grid = Dual::new(Grid::new(&map.reach, cell_for(TOL, 2.0 * r))?, &map.reach, r, arcfront_on() || study);
    grid.loads_front = arcfront_on();
    let _ = super::stats::take();
    let cutter = Cutter::new(r, grid.cell());
    let cell = grid.cell();
    let initial = grid.standing().max(1);
    let mut notes = Vec::new();
    if ask.tune.min_radius.is_none() {
        notes.push(format!("no minimum cutting radius: the passes steer at a {FREE_TURN} mm turn at most"));
    }
    let (mut walks, mut links) = (Vec::new(), Vec::new());
    let mut tool = map.reach.bounds().map_or(Point2::new(0.0, 0.0), |(lo, _)| Point2::new(lo.x - r - 2.0, lo.y - r - 2.0));
    let mut banned: Vec<Point2> = Vec::new();
    let (mut barren_row, mut barren) = (0usize, 0usize);
    let mut over_limit = 0usize;
    let mut cut_short = 0usize;
    let mut unbanned = 0usize;
    let mut lifted = 0usize;
    let mut features = [0usize; 4];
    let entry = Entry { helix_r: ask.helix_r, centre_cut };
    let mut entries = 0usize;
    let mut refused: Option<String> = None;
    let mut short_row = 0usize;
    let mut loop_bans: Vec<Point2> = Vec::new();
    let mut loop_fails: Vec<String> = Vec::new();
    let mut advances: Vec<f64> = Vec::new();
    // The kept walks: no later step crosses one (the verifier's law (a)).
    let mut barrier = Barrier::default();
    let mut loops_crossed = 0usize;
    let mut moved_chords = 0usize;
    let mut heads = 0usize;
    let mut laps = 0usize;
    let mut stop: Option<Stop> = None;
    // The components of the legal centres, read when first needed.
    let mut split_legal: Option<Vec<Piece>> = None;
    // Change D (phase 3, with the arc front on and `CAMCRAFT_STEER_RESUME`):
    // a pass whose re-walk read over the limit keeps its walked prefix, and
    // the next pass is steered on from the prefix's end (and in its
    // direction) instead of a new start.
    let resume_on = arcfront_on() && std::env::var_os("CAMCRAFT_STEER_RESUME").is_some();
    let mut resume: Option<(Start, bool)> = None;
    let mut resumed_passes = 0usize;
    // Change E (phase 3): the wall passes are tried once, where the plan
    // would end with stock left; F reads the leftover against the front's
    // area at the start.
    let mut wall = if wall_on() { Some(WallRun::default()) } else { None };
    let initial_front = grid.front.as_ref().map(|f| f.area());
    // Study (phase 3, `CAMCRAFT_STEER_DIAG_DIR`): the starts as taken.
    let diag_on = super::diag::dir().is_some();
    let mut diag_starts: Vec<serde_json::Value> = Vec::new();
    let diag_first = diag_on.then(|| {
        let want = Want { grid: &grid, fence: &fence, hard: &hard, r, climb: law.climb, tool, banned: &[], ban: BAN };
        link::start_reasons(&want)
    });
    loop {
        crate::cancel::check().map_err(|e| e.to_string())?;
        // Plain passes cannot clear here: loops down the lane, where one is.
        if short_row >= SHORT_ROW {
            short_row = 0;
            crate::cancel::check().map_err(|e| e.to_string())?;
            let last = walks.last().and_then(|w: &Walk| w.pts.get(w.pts.len() / 2).copied());
            if let Some(m) = last.filter(|m| !loop_bans.iter().any(|b| (b.x - m.x).hypot(b.y - m.y) < LOOP_BAN_PER_R * r)) {
                let lane = loops::lane(&fence, m, r, law.climb, |p| grid.at(p));
                let mark = grid.mark();
                let tried = match lane {
                    None => Err("no lane under the tool's width there".to_string()),
                    Some(lane) => {
                        let mut st = Steer { grid: &mut grid, cutter: &cutter, fence: &fence, hard: &hard, law, barrier: Some(&barrier) };
                        loops::run(&mut st, &lane)
                    }
                };
                grid.undo(mark);
                let walked = tried.and_then(|lp| {
                    let mut st = Steer { grid: &mut grid, cutter: &cutter, fence: &fence, hard: &hard, law, barrier: None };
                    let l = match st.walk(&lp.pts, law.limit) {
                        Some(l) if l.len() + 1 == lp.pts.len() => l,
                        _ => return Err("the loops read over the limit when walked again".to_string()),
                    };
                    st.grid.undo(mark);
                    // Each loop's cut begins where it first cuts: the air
                    // before it joins the lifted way back before it (the
                    // first loop's, the link onto the walk, landing clear).
                    let lp = trimmed_heads(lp, &l, |p| st.grid.clear(p, p, r - st.grid.margin()));
                    // Each loop starts on the edge run of the loop before and
                    // meets its cut there, before it bites: those chords (at
                    // most [`MOVE_CHORDS`], [`MOVE_LEN`] mm) join the lifted
                    // way back before it. Else, or where a cut still crosses
                    // a kept walk or another cut, the loops are refused here.
                    let mut lp = lp;
                    let mut own = Barrier::default();
                    let mut start = 0usize;
                    for k in 0..lp.spans.len() {
                        let cut_end = lp.spans[k].0;
                        let Some(c) = lp.pts.get(start..=cut_end).filter(|c| c.len() >= 2) else {
                            return Err("a loop's cut has no chord".to_string());
                        };
                        let last = (0..c.len() - 1).rev().find(|&i| barrier.crosses(c[i], c[i + 1]) || own.crosses(c[i], c[i + 1]));
                        if let Some(i) = last {
                            let moved: f64 = c[..=i + 1].windows(2).map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y)).sum();
                            if k == 0 || i + 1 > MOVE_CHORDS || moved > MOVE_LEN + 1e-9 || start + i + 2 > cut_end {
                                loops_crossed += 1;
                                return Err("the loops' cuts cross a kept walk or each other".to_string());
                            }
                            start += i + 1;
                            if let Some(prev) = lp.spans.get_mut(k - 1) {
                                prev.1 = start;
                            }
                            moved_chords += i + 1;
                        }
                        let c = &lp.pts[start..=cut_end];
                        if first_crossing(&[&barrier, &own], c).is_some() {
                            loops_crossed += 1;
                            return Err("the loops' cuts cross a kept walk or each other".to_string());
                        }
                        own.add(c);
                        start = lp.spans[k].1;
                    }
                    // Walked again, the cuts only: a way back is lifted and
                    // cuts nothing, so the stock under it stands in the grid.
                    let first = lp.pts.first().copied().ok_or_else(|| "no points".to_string())?;
                    st.grid.undo(mark);
                    let into = link::link(st.grid, &hard, r, tool, first);
                    let mut l = vec![0.0; lp.pts.len().saturating_sub(1)];
                    let mut start = 0usize;
                    for &(cut_end, back_end) in &lp.spans {
                        let read = lp.pts.get(start..=cut_end).and_then(|c| st.walk(c, law.limit));
                        match (read, l.get_mut(start..cut_end)) {
                            (Some(x), Some(dst)) if x.len() == dst.len() => dst.copy_from_slice(&x),
                            _ => return Err("the loops read over the limit when walked again".to_string()),
                        }
                        start = back_end;
                    }
                    Ok((lp, l, into))
                });
                match walked {
                    Ok((lp, l, into)) => {
                        grid.keep();
                        for c in cut_spans(&lp.pts, &lp.spans) {
                            barrier.add(&c);
                        }
                        links.push((walks.len(), into));
                        tool = lp.pts.last().copied().unwrap_or(tool);
                        advances.extend_from_slice(&lp.advances);
                        walks.push(Walk { pts: lp.pts, loads: l, end: End::OutOfCut, against: false, loops: lp.count, spans: lp.spans });
                        continue;
                    }
                    Err(e) => {
                        grid.undo(mark);
                        loop_bans.push(m);
                        // Tried again after the next short pass, further on.
                        short_row = SHORT_ROW - 1;
                        if loop_fails.len() < 3 {
                            loop_fails.push(format!("at ({:.1}, {:.1}): {e}", m.x, m.y));
                        }
                    }
                }
            }
        }
        if walks.len() >= caps.passes {
            notes.push(format!("capped: {} passes, the most a plan may have", caps.passes));
            stop = Some(Stop::Passes);
            break;
        }
        laps += 1;
        if laps > caps.steps {
            notes.push(format!("capped: {} laps of the planning loop, the most a plan may take", caps.steps));
            stop = Some(Stop::Steps);
            break;
        }
        // A start by a helix or a plunge: its link and the disc it clears.
        let mut went_in: Option<(Link, (Point2, f64))> = None;
        // The piece of the legal centres the start entered, cut off from air.
        let mut by_piece: Option<usize> = None;
        let mut forced: Option<Start> = None;
        if barren_row >= caps.barren {
            // Before the cap: a piece cut off from air that holds stock.
            let ps = split_legal.get_or_insert_with(|| pieces(&map.legal, &mut notes));
            match piece_entry(&grid, ps, r, turn, law.climb, entry, (!walks.is_empty()).then_some(tool), initial, &mut notes) {
                Some((l, disc, s, i)) => {
                    went_in = Some((l, disc));
                    by_piece = Some(i);
                    forced = Some(s);
                }
                None => {
                    if let Some(w) = wall.as_mut().filter(|w| !w.tried) {
                        let mut ctx = WallCtx { grid: &mut grid, cutter: &cutter, fence: &fence, hard: &hard, inset: &inset, law, barrier: &mut barrier, walks: &mut walks, links: &mut links, tool: &mut tool };
                        w.run(&mut ctx, "barren cap");
                        barren_row = 0;
                        banned.clear();
                        continue;
                    }
                    notes.push(format!("capped: {barren_row} starts in a row cleared under {MIN_CLEAR} mm2 each"));
                    stop = Some(Stop::Barren);
                    break;
                }
            }
        }
        let mut resumed_against: Option<bool> = None;
        if forced.is_none()
            && let Some((s0, ag)) = resume.take()
        {
            forced = Some(s0);
            resumed_against = Some(ag);
            resumed_passes += 1;
        }
        let want = Want { grid: &grid, fence: &fence, hard: &hard, r, climb: law.climb, tool, banned: &banned, ban: BAN };
        let mut found = if forced.is_some() { None } else { link::start(&want) };
        // No start in the asked direction is reached at the floor: one
        // against it that is (the next lap of a wedge begins where the last
        // one ended) is taken instead of a link over the plane.
        let mut against = false;
        if forced.is_none() && !walks.is_empty() && found.is_none_or(|f| f.lifts) && !asked_only() {
            let other = link::start(&Want { climb: !law.climb, ..want });
            if let Some(f) = other.filter(|f| !f.lifts) {
                found = Some(f);
                against = true;
            }
        }
        if let Some(ag) = resumed_against {
            against = ag;
        }
        let s = match found {
            _ if forced.is_some() => match forced {
                Some(s) => s,
                None => break,
            },
            Some(link::Found { start: s, feature: f, .. }) => {
                let i = match f {
                    Feature::Sliver => 0,
                    Feature::Corner => 1,
                    Feature::Front => 2,
                    Feature::Near => 3,
                };
                if let Some(n) = features.get_mut(i) {
                    *n += 1;
                }
                s
            }
            None if !banned.is_empty() && link::start(&Want { banned: &[], ..want }).is_some() => {
                // The stock has changed since the barren starts were banned:
                // they are tried once more (the barren cap still ends it).
                banned.clear();
                unbanned += 1;
                continue;
            }
            None if grid.standing() > 0 && !link::open_floor(&grid, &hard, r) => match link::entry(&grid, &hard, r, turn, law.climb, entry, (!walks.is_empty()).then_some(tool)) {
                Ok((l, disc, s)) => {
                    went_in = Some((l, disc));
                    s
                }
                Err(e) => {
                    notes.push(format!("stopped: no start is reachable from air or cleared floor, and the way in is refused: {e}"));
                    refused = Some(e);
                    break;
                }
            },
            None => {
                let ps = split_legal.get_or_insert_with(|| pieces(&map.legal, &mut notes));
                match piece_entry(&grid, ps, r, turn, law.climb, entry, (!walks.is_empty()).then_some(tool), initial, &mut notes) {
                    Some((l, disc, s, i)) => {
                        went_in = Some((l, disc));
                        by_piece = Some(i);
                        s
                    }
                    None => {
                        if let Some(w) = wall.as_mut().filter(|w| !w.tried) {
                            let mut ctx = WallCtx { grid: &mut grid, cutter: &cutter, fence: &fence, hard: &hard, inset: &inset, law, barrier: &mut barrier, walks: &mut walks, links: &mut links, tool: &mut tool };
                            w.run(&mut ctx, "no start");
                            banned.clear();
                            continue;
                        }
                        notes.push("no start left: no legal centre clear of the stock stands beside it, on a front or near the tool".into());
                        break;
                    }
                }
            }
        };
        // Study (phase 3): the most load ahead of the start, on the grid and
        // on the front.
        let ahead = if study { ahead_of(&grid, &cutter, &s, r) } else { [0.0, 0.0] };
        let mark_in = grid.mark();
        if let Some((_, (c, rad))) = went_in {
            grid.cut(c, c, rad);
        }
        // Read on the stock as it stands before the pass cuts.
        let into = match &went_in {
            Some((l, _)) => Some(l.clone()),
            None => (!walks.is_empty()).then(|| link::link(&grid, &hard, r, tool, s.pose.p)),
        };
        let before = grid.standing();
        let before_front = grid.front.as_ref().map(|f| f.area());
        let mark = grid.mark();
        let entered = went_in.is_some();
        let law = Law { climb: law.climb != against, ..law };
        let mut st = Steer { grid: &mut grid, cutter: &cutter, fence: &fence, hard: &hard, law, barrier: Some(&barrier) };
        let raw = st.pass(&s);
        let raw_n = raw.pts.len();
        let raw_end = match raw.end {
            End::OutOfCut => 0.0,
            End::Full => 1.0,
            End::Wall => 2.0,
            End::Cap => 3.0,
        };
        st.grid.undo(mark);
        // A start stands behind the last track: on its way in the pass
        // crosses it, and may graze a sliver left along it. Once it cuts
        // ([`path`]'s ON_RUN), the steering keeps it off the kept walks and
        // itself, so each crossing chord lies in that head. The cut begins
        // after the last of them; the head, start to there, is carried by
        // the link as more legs at the floor (posted lifted, like a loop's
        // way back), so the link still lands at the start, clear of the
        // stock. A head that meets stock (as a floor link reads it) leaves
        // the start barren. After an entry by a helix or plunge the pass must begin at
        // the entry: it ends before its first crossing instead.
        let parts = split(&barrier, &raw.pts);
        let split_any = parts.len() > 1;
        let parts: Vec<(usize, Vec<Point2>)> = if entered { parts.into_iter().take(1).collect() } else { parts.into_iter().last().into_iter().collect() };
        // The cut begins where its last crossing chord meets the track it
        // crosses (X, a hair past it): the head lands on that track's
        // centre, in the cleared floor, and the cut from there touches it
        // at X only.
        let parts: Vec<(usize, Vec<Point2>)> = parts
            .into_iter()
            .map(|(i, mut p)| {
                if i > 0
                    && !entered
                    && let Some(x) = cross_point(&barrier, &raw.pts, i)
                {
                    p.insert(0, x);
                    // X a hair before a point reads as a turn tighter
                    // than the radius there: the cut goes on from X to
                    // the next point that holds it.
                    // Under a minimum radius the corner after X must also
                    // hold as the gate reads it, once rounded.
                    while p.len() >= 3 && p.get(..3).is_some_and(|q| min_radius(q) < law.turn - RADIUS_TOL || rho.is_some_and(|m| !head_holds(&p, m))) {
                        p.remove(1);
                    }
                }
                (i, p)
            })
            .collect();
        let mut head: Vec<Point2> = Vec::new();
        let parts: Vec<(usize, Vec<Point2>)> = parts
            .into_iter()
            .filter(|(i, p)| {
                if p.len() < 2 {
                    return false;
                }
                if *i == 0 {
                    return true;
                }
                let Some(h) = raw.pts.get(..*i).map(|h| h.iter().copied().chain(p.first().copied()).collect::<Vec<_>>()) else { return false };
                // As a floor link is read (`link::link`): its capsule, the
                // feed-link film inside the radius, meets no standing stock.
                // And the link, tool to start to there, crosses nothing of
                // its own.
                let air = h.windows(2).all(|w| st.grid.clear(w[0], w[1], r - st.grid.margin().min(link::SIDE_FILM)))
                    && first_crossing(&[], &std::iter::once(tool).chain(h.iter().copied()).collect::<Vec<_>>()).is_none();
                if air {
                    head = h;
                }
                air
            })
            .collect();
        let into = into.map(|mut l| {
            for w in head.windows(2) {
                l.legs.push(link::Leg { a: w[0], za: 0.0, b: w[1], zb: 0.0 });
            }
            l
        });
        // Each piece: the most smoothing rounds that cross nothing (smoothing
        // moves points by microns, the scale two tracks along one edge are
        // apart), walked under the limit; else its raw path up to its first
        // chord over the limit, and the pass ends there.
        let mut done = Barrier::default();
        let mut short_end: Option<Start> = None;
        let mut got: Vec<(Vec<Point2>, Vec<f64>, Option<Link>)> = Vec::new();
        let mut from = tool;
        for (i, piece) in &parts {
            let into = if *i == 0 || !head.is_empty() { into.clone() } else { (!walks.is_empty() || !got.is_empty()).then(|| link::link(st.grid, &hard, r, from, piece[0])) };
            let at = st.grid.mark();
            let fine = |p: Vec<Point2>| match dense {
                Some(t) => densified(&p, rho.unwrap_or(law.turn), t),
                None => p,
            };
            // Under a minimum radius a round that the gate's own reading
            // passes comes first; else the first that crosses nothing.
            let mut tries = (0..=3).rev().map(|k| fine(smoothed_holding(piece, law.turn, k))).filter(|p| first_crossing(&[&barrier, &done], p).is_none());
            let mut first = None;
            let pts = loop {
                match tries.next() {
                    None => break first,
                    Some(p) if dense.is_none() || crate::machining2d::min_turn::tight(&p, rho.unwrap_or(law.turn)).is_none() => break Some(p),
                    Some(p) => {
                        first.get_or_insert(p);
                    }
                }
            };
            let walked = pts.and_then(|p| st.walk(&p, law.limit).map(|l| (p, l)));
            let (pts, loads, last) = match walked {
                Some((p, l)) => (p, l, false),
                None => {
                    st.grid.undo(at);
                    let piece = fine(piece.clone());
                    let raw_p = match first_crossing(&[&barrier, &done], &piece) {
                        Some(n) => &piece[..=n],
                        None => &piece[..],
                    };
                    let raw_loads = st.walk(raw_p, f64::INFINITY);
                    if super::stats::starts_listed()
                        && let Some(l) = &raw_loads
                    {
                        let first = l.iter().position(|&x| x > law.limit);
                        let top = l.iter().copied().fold(0.0, f64::max);
                        let around: Vec<String> = first.map_or(Vec::new(), |k| l[k.saturating_sub(3)..(k + 3).min(l.len())].iter().map(|x| format!("{x:.4}")).collect());
                        eprintln!("RAWWALK pass {} chords {} first over the limit {first:?} worst {top:.4} around [{}]", super::stats::pass_no(), l.len(), around.join(","));
                    }
                    let upto = raw_loads.map(|l| l.iter().position(|&x| x > law.limit).unwrap_or(l.len()));
                    st.grid.undo(at);
                    if upto.is_some_and(|n| n + 1 < raw_p.len()) {
                        cut_short += 1;
                    }
                    match upto.and_then(|n| raw_p.get(..=n)).filter(|p| p.len() >= 2).and_then(|p| st.walk(p, law.limit).map(|l| (p.to_vec(), l))) {
                        Some((p, l)) => (p, l, true),
                        None => {
                            st.grid.undo(at);
                            notes.push(format!("a pass from ({:.2}, {:.2}) was dropped from ({:.2}, {:.2}) on: its raw path left the legal centres or read over the limit at once", s.pose.p.x, s.pose.p.y, piece[0].x, piece[0].y));
                            break;
                        }
                    }
                }
            };
            done.add(&pts);
            from = pts.last().copied().unwrap_or(from);
            if last
                && let [.., p0, p1] = pts[..]
            {
                let l = (p1.x - p0.x).hypot(p1.y - p0.y);
                if l > 1e-9 {
                    short_end = Some(Start { pose: Pose { p: p1, u: Point2::new((p1.x - p0.x) / l, (p1.y - p0.y) / l) }, straight: 0.0 });
                }
            }
            got.push((pts, loads, into));
            if last {
                break;
            }
        }
        let got_n = got.len();
        let got_pts: usize = got.iter().map(|g| g.0.len()).sum();
        let cleared_grid = before.saturating_sub(grid.standing()) as f64 * cell * cell;
        let cleared_front = before_front.zip(grid.front.as_ref()).map_or(-1.0, |(b, f)| b - f.area());
        let cleared = cleared_grid;
        if diag_on {
            diag_starts.push(serde_json::json!({
                "p": super::diag::pt(s.pose.p), "u": super::diag::pt(s.pose.u), "raw": raw_n, "pieces": got_n, "points": got_pts,
                "cleared_grid": cleared_grid, "cleared_front": cleared_front, "against": against,
            }));
        }
        if study {
            let barren_now = got.is_empty() || cleared < MIN_CLEAR;
            if super::stats::starts_listed() {
                eprintln!(
                    "START pass {} at ({:.4}, {:.4}) heading ({:.4}, {:.4}) ahead grid {:.4} front {:.4} raw {} pieces {} points {} cleared grid {:.3} front {:.3}{}",
                    super::stats::pass_no(), s.pose.p.x, s.pose.p.y, s.pose.u.x, s.pose.u.y, ahead[0], ahead[1], raw_n, got_n, got_pts, cleared_grid, cleared_front,
                    if barren_now { " BARREN" } else { "" }
                );
            }
            super::stats::with(|st| {
                st.starts += 1;
                if barren_now {
                    st.barren += 1;
                    let kind = if raw_n <= 1 { 0 } else if got_n == 0 { 1 } else { 2 };
                    if let Some(n) = st.barren_kind.get_mut(kind) {
                        *n += 1;
                    }
                    let place = ((s.pose.p.x * 100.0).round() as i64, (s.pose.p.y * 100.0).round() as i64);
                    if !st.barren_places.contains(&place) {
                        st.barren_places.push(place);
                    }
                    if ahead[1] > law.bite {
                        st.barren_bite_ahead += 1;
                    }
                    if st.at_barren.len() < 12 {
                        st.at_barren.push([ahead[0], ahead[1], cleared_grid, cleared_front, raw_n as f64, got_n as f64, raw_end]);
                    }
                } else {
                    st.kept += 1;
                    st.kept_raw_pts += raw_n;
                    st.kept_walk_pts += got_pts;
                    st.kept_split += usize::from(split_any);
                    st.kept_ahead[0] += ahead[0];
                    st.kept_ahead[1] += ahead[1];
                }
                if cleared_front >= 0.0 && (cleared_grid < MIN_CLEAR) != (cleared_front < MIN_CLEAR) {
                    st.disagree += 1;
                }
            });
        }
        if got.is_empty() || cleared < MIN_CLEAR {
            grid.undo(mark_in);
            if let Some(p) = by_piece.and_then(|i| split_legal.as_ref().and_then(|ps| ps.get(i))) {
                // Named, and the next piece (or the cap) is tried.
                notes.push(format!(
                    "LEFT IN A PIECE CUT OFF FROM AIR: the piece of the legal centres about ({:.1}, {:.1}) holds {:.1} % of the stock; the pass after the helix at ({:.2}, {:.2}) cleared under {MIN_CLEAR} mm2 or could not leave it under the load limit",
                    p.at.x, p.at.y, share(&grid, &p.fence, initial), s.pose.p.x, s.pose.p.y
                ));
                continue;
            }
            if entered {
                let e = format!(
                    "entry refused: the pass after the {} at ({:.2}, {:.2}) cleared under {MIN_CLEAR} mm2 or could not leave it under the load limit{}",
                    if entry.helix_r > 0.0 { "helix" } else { "plunge" }, s.pose.p.x, s.pose.p.y,
                    if entry.helix_r > 0.0 { " (a wider helix leaves more room to turn out)" } else { "" }
                );
                notes.push(format!("stopped: {e}"));
                refused = Some(e);
                break;
            }
            banned.push(s.pose.p);
            (barren_row, barren) = (barren_row + 1, barren + 1);
            continue;
        }
        grid.keep();
        barren_row = 0;
        if let Some(p) = by_piece.and_then(|i| split_legal.as_mut().and_then(|ps| ps.get_mut(i))) {
            p.entered = true;
        }
        entries += usize::from(entered);
        if split_any {
            heads += 1;
        }
        let length: f64 = got.iter().flat_map(|(p, _, _)| p.windows(2)).map(|s| (s[1].x - s[0].x).hypot(s[1].y - s[0].y)).sum();
        short_row = if length < SHORT { short_row + 1 } else { 0 };
        let n = got.len();
        for (k, (pts, loads, into)) in got.into_iter().enumerate() {
            barrier.add(&pts);
            // A ban ends where this pass changed the stock near it.
            let near = r + BAN;
            let n0 = banned.len();
            banned.retain(|b| !pts.iter().step_by(4).any(|q| (q.x - b.x).hypot(q.y - b.y) < near));
            lifted += n0 - banned.len();
            if loads.iter().any(|&l| l > law.limit) {
                over_limit += 1;
            }
            if let Some(l) = into {
                links.push((walks.len(), l));
            }
            tool = pts.last().copied().unwrap_or(tool);
            // A piece split off before a crossing ends there: no way on.
            let end = if k + 1 == n { raw.end } else { End::Wall };
            walks.push(Walk { pts, loads, end, against, loops: 0, spans: Vec::new() });
        }
        if resume_on {
            resume = short_end.map(|s0| (s0, against));
        }
    }
    if resumed_passes > 0 {
        notes.push(format!("{resumed_passes} passes were steered on from where a pass's walk read over the limit"));
    }
    if let Some(e) = refused.filter(|_| walks.is_empty()) {
        // Nothing could be cut at all: the plan is refused by that name.
        return Err(e);
    }
    let rest_pct = 100.0 * grid.standing() as f64 / initial as f64;
    // A piece cut off from air that was entered, and still holds stock at
    // the end (the plan ended inside it): named with its share.
    for p in split_legal.iter().flatten().filter(|p| p.entered) {
        let pct = share(&grid, &p.fence, initial);
        if pct >= UNREACHED_PCT {
            notes.push(format!(
                "LEFT IN A PIECE CUT OFF FROM AIR: the piece of the legal centres about ({:.1}, {:.1}), entered by a helix, holds {pct:.1} % of the stock at the end of the plan",
                p.at.x, p.at.y
            ));
        }
    }
    if let Some(w) = &wall {
        notes.push(w.note());
    }
    // Change F (phase 3): leftover regions no thicker than the film
    // tolerance are film, named, and not counted as stock left.
    let film = if film_on() { grid.front.as_ref().map(|f| super::film::verdict(f, super::stats::on() || super::diag::dir().is_some())) } else { None };
    let counted_pct = match (&film, initial_front) {
        (Some(v), Some(a)) if a > 0.0 => 100.0 * v.thick_area / a,
        _ => rest_pct,
    };
    if let Some(v) = &film {
        notes.push(format!(
            "FILM: {:.3} mm2 of the leftover is locally thicker than {} mm (opened by a disc that wide) and counts ({:.4} % of the reach); {:.3} mm2 is film and does not; {} regions, {:.1} mm long, the thickest {:.4} mm{}; the opening took {} depth reads{}{}",
            v.thick_area, super::film::FILM_TOL, counted_pct, v.film_area, v.regions, v.film_length, v.thickest,
            v.thickest_at.map_or(String::new(), |p| format!(" at ({:.2}, {:.2})", p.x, p.y)),
            v.reads,
            // Times only for the study: a plan is the same twice.
            if super::stats::on() { format!(" ({:.3} s; the regions {:.3} s)", v.secs_open, v.secs_regions) } else { String::new() },
            if v.open_chains > 0 { format!("; {} chains of the front did not close", v.open_chains) } else { String::new() }
        ));
        if stop == Some(Stop::Barren) && counted_pct < UNREACHED_PCT {
            notes.push(format!("the barren cap ended the plan, but what stands thicker than the film is under {UNREACHED_PCT} % of the reach: not a stop"));
            stop = None;
        }
    }
    if stop.is_none() && counted_pct >= UNREACHED_PCT {
        // `rest_pct` is at most 100: the basis points fit a u32.
        let bp = (counted_pct * 100.0).round().clamp(0.0, u32::MAX as f64) as u32;
        notes.push(format!("stopped short: {counted_pct:.2} % of the reach stands and no cap ended the plan (no start was found, or the way in was refused; see above)"));
        stop = Some(Stop::Unreached { bp });
    }
    let Squares { o, side, sx, counts, .. } = grid.squares(1.0, 0);
    let left = counts.iter().enumerate().filter(|(_, c)| **c > 0).map(|(i, _)| Point2::new(o.x + ((i % sx) as f64 + 0.5) * side, o.y + ((i / sx) as f64 + 0.5) * side)).collect();
    let looped = walks.iter().filter(|w| w.loops > 0).count();
    if looped > 0 {
        let count = walks.iter().map(|w| w.loops).sum::<usize>();
        let lo = advances.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = advances.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let advance = if advances.is_empty() {
            "no advance read (one loop a pass)".to_string()
        } else {
            format!("advance {:.2} mm a loop on average ({lo:.2} to {hi:.2})", advances.iter().sum::<f64>() / advances.len() as f64)
        };
        notes.push(format!("loops: {looped} passes of {count} loops down a lane narrower than the tool, {advance}"));
    } else {
        notes.push("loops: none".into());
    }
    if !loop_fails.is_empty() {
        notes.push(format!("loops tried and not taken {} times; first: {}", loop_bans.len(), loop_fails.join("; ")));
    }
    if barren > 0 {
        notes.push(format!("{barren} starts cleared under {MIN_CLEAR} mm2 and were taken back"));
    }
    if unbanned > 0 {
        notes.push(format!("the barren starts were tried again {unbanned} times, the bans having closed every start"));
    }
    if cut_short > 0 {
        notes.push(format!("{cut_short} passes were cut short before their first chord over the limit (the smoothed path did not hold, the raw one read over)"));
    }
    if over_limit > 0 {
        notes.push(format!("{over_limit} passes read over the limit (a fault of the driver)"));
    }
    if heads > 0 {
        notes.push(format!("{heads} passes crossed a kept walk or themselves on their way in: cut from after the last crossing, the head carried by the link"));
    }
    if moved_chords > 0 {
        notes.push(format!("{moved_chords} chords where a loop's cut began on the edge run of the loop before joined its lifted way back"));
    }
    if loops_crossed > 0 {
        notes.push(format!("loops were refused {loops_crossed} times as they crossed a kept walk"));
    }
    if lifted > 0 {
        notes.push(format!("{lifted} bans ended where a later pass changed the stock near them"));
    }
    let [sliver, corner, front, near] = features;
    notes.push(format!("starts: {sliver} at slivers against the wall, {corner} at corners, {front} at the beginning of other fronts, {near} beside the stock near the tool (no front gave one); {entries} by a helix or plunge"));
    let kind = |k: LinkKind| links.iter().filter(|(_, l)| l.kind == k).count();
    let overs = |part: bool, stock: bool| links.iter().filter(|(_, l)| l.kind == LinkKind::Over && l.by_part == part && l.by_stock == stock).count();
    if kind(LinkKind::Over) > 0 {
        notes.push(format!(
            "links over the plane: {} as the straight leaves the legal centres (the part is in the way), {} as stock stands in it, {} both",
            overs(true, false), overs(false, true), overs(true, true)
        ));
    }
    notes.push(format!(
        "{} links: {} straight at the floor, {} over the clearance plane, {} by helix, {} by plunge",
        links.len(), kind(LinkKind::Floor), kind(LinkKind::Over), kind(LinkKind::Helix), kind(LinkKind::Plunge)
    ));
    notes.push(format!("rest is of the stock the tool can reach, read on the {cell:.3} mm grid"));
    notes.push(format!(
        "the load is read on cells where any stock may stand: {:.2} mm2 of them stand at the end, of which {:.2} mm2 hold no uncut cell centre (films under a cell)",
        grid.standing_safe() as f64 * cell * cell,
        grid.standing_safe().saturating_sub(grid.standing()) as f64 * cell * cell
    ));
    let mut closed_pct = 0.0;
    if let Ok(remove) = stock.intersect(area) {
        let all = remove.area();
        if all > 0.0 {
            notes.push(format!("the tool cannot reach {:.1} % of the stock in the area (unreach)", 100.0 * (all - map.reach.area()).max(0.0) / all));
            // What the minimum cutting radius alone closes: the reach with
            // none, less the reach with it.
            if let Some(rho) = ask.tune.min_radius {
                let free = Ask { tune: crate::adaptive_tune::AdaptiveTune { min_radius: None, ..ask.tune }, ..*ask };
                match Map::new(area, stock, &free) {
                    Ok(m) => closed_pct = 100.0 * (m.reach.area() - map.reach.area()).max(0.0) / all,
                    Err(e) => notes.push(format!("the reach with no minimum cutting radius could not be read: {e}")),
                }
                if closed_pct >= CLOSED_NOTE {
                    notes.insert(0, format!(
                        "LEFT BY THE MINIMUM RADIUS: the {rho} mm minimum cutting radius closes the legal centres to {closed_pct:.1} % of the stock in the area (lanes narrower than twice the radius); the tool reaches it with no minimum radius, and this plan leaves it uncut"
                    ));
                }
            }
        }
    }
    if diag_on {
        let want = Want { grid: &grid, fence: &fence, hard: &hard, r, climb: law.climb, tool, banned: &banned, ban: BAN };
        let v = serde_json::json!({
            "area": area.area(), "r": r, "limit": law.limit, "rest_pct": rest_pct, "arcfront": arcfront_on(), "climb": law.climb,
            "tool": super::diag::pt(tool),
            "area_loops": super::diag::region(area), "stock": super::diag::region(stock), "reach": super::diag::region(&map.reach), "legal": super::diag::region(&map.legal),
            "walks": walks.iter().map(|w: &Walk| super::diag::pts(&w.pts)).collect::<Vec<_>>(),
            "starts": diag_starts,
            "front": grid.front.as_ref().map(super::diag::front),
            "front_area": grid.front.as_ref().map(|f| f.area()),
            "grid_area": grid.standing() as f64 * cell * cell,
            "finder_first": diag_first,
            "finder": link::start_reasons(&want),
            "finder_against": link::start_reasons(&Want { climb: !law.climb, ..want }),
            "notes": notes,
        });
        super::diag::write(&format!("a{:.0}", area.area()), &v);
    }
    if super::stats::on() {
        let line = super::stats::take().line();
        // The study reads the counters of plans run deep inside other
        // generators (the 3D levels) from here too.
        eprintln!("steer study: area {:.1} mm2: {line}", area.area());
        notes.push(line);
    }
    if grid.fault_count > 0 {
        notes.push(format!("ARC FRONT: {} failed invariant checks; first: {}", grid.fault_count, grid.faults.join(" | ")));
    }
    Ok(Plan { keep: map.keep, reach: map.reach, walks, links, notes, stop, limit: law.limit, bite: law.bite, rest_pct, cell, left, closed_pct })
}

/// A component of the legal centres: its fence, a point to name it by (the
/// middle of its bounds) and whether it was tried.
struct Piece {
    fence: Fence,
    at: Point2,
    tried: bool,
    /// A pass was entered into it by a helix and kept.
    entered: bool,
}

/// The components of `legal` (each outer loop with the holes it holds
/// directly), when there are two or more; a piece whose fence cannot be
/// built is left out by a note.
fn pieces(legal: &Region, notes: &mut Vec<String>) -> Vec<Piece> {
    let loops = legal.loops();
    let outers: Vec<usize> = (0..loops.len()).filter(|&i| loops[i].is_ccw()).collect();
    if outers.len() < 2 {
        return Vec::new();
    }
    let inside = |o: usize, p: Point2| Region::new(vec![loops[o].clone()]).is_ok_and(|r| r.contains(p));
    let mut holes: Vec<Vec<crate::geo2d::Loop>> = vec![Vec::new(); outers.len()];
    for (i, l) in loops.iter().enumerate().filter(|(_, l)| !l.is_ccw()) {
        let Some(&p) = l.points().first() else { continue };
        // The smallest outer loop around the hole holds it directly.
        let own = (0..outers.len()).filter(|&k| inside(outers[k], p)).min_by(|&a, &b| loops[outers[a]].area().abs().total_cmp(&loops[outers[b]].area().abs()));
        if let Some(k) = own
            && let Some(h) = holes.get_mut(k)
        {
            h.push(loops[i].clone());
        }
    }
    let mut out = Vec::new();
    for (k, &o) in outers.iter().enumerate() {
        let mut ls = vec![loops[o].clone()];
        ls.extend(holes.get(k).cloned().unwrap_or_default());
        let made = Region::new(ls).map_err(|e| e.to_string()).and_then(|reg| {
            let at = reg.bounds().map(|(lo, hi)| Point2::new(0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y))).ok_or_else(|| "no extent".to_string())?;
            Ok(Piece { fence: Fence::new(&reg)?, at, tried: false, entered: false })
        });
        match made {
            Ok(p) => out.push(p),
            Err(e) => notes.push(format!("a piece of the legal centres could not be read, and is not entered: {e}")),
        }
    }
    out
}

/// The share (of `initial` cells) of the standing stock over the legal
/// centres of `fence`, read on 1 mm squares.
fn share(grid: &impl Stock, fence: &Fence, initial: usize) -> f64 {
    let Squares { o, side, sx, counts, .. } = grid.squares(1.0, 0);
    let n: usize = counts
        .iter()
        .enumerate()
        .filter(|(i, c)| **c > 0 && fence.depth(Point2::new(o.x + ((i % sx) as f64 + 0.5) * side, o.y + ((i / sx) as f64 + 0.5) * side)).is_some())
        .map(|(_, c)| *c as usize)
        .sum();
    100.0 * n as f64 / initial.max(1) as f64
}

/// The way into the first untried piece of the legal centres that holds
/// standing stock and no open floor (cut off from air and from the cleared
/// floor), by the op's entry (`e`, as set: a helix of its radius, or a
/// plunge at 0) restricted to that piece; the piece's index with it.
/// A piece that refuses the helix is marked tried and named in a note
/// with its share of the stock.
#[allow(clippy::too_many_arguments)]
fn piece_entry(
    grid: &impl Stock, pieces: &mut [Piece], r: f64, turn: f64, climb: bool, e: Entry, tool: Option<Point2>, initial: usize, notes: &mut Vec<String>,
) -> Option<(Link, (Point2, f64), Start, usize)> {
    for (i, p) in pieces.iter_mut().enumerate().filter(|(_, p)| !p.tried) {
        let pct = share(grid, &p.fence, initial);
        if pct <= 0.0 {
            p.tried = true;
            continue;
        }
        if link::open_floor(grid, &p.fence, r) {
            continue;
        }
        p.tried = true;
        match link::entry(grid, &p.fence, r, turn, climb, e, tool) {
            Ok((l, disc, s)) => return Some((l, disc, s, i)),
            Err(why) => notes.push(format!("LEFT IN A PIECE CUT OFF FROM AIR: the piece of the legal centres about ({:.1}, {:.1}) holds {pct:.1} % of the stock and is not entered: {why}", p.at.x, p.at.y)),
        }
    }
    None
}

/// `pts` split at each chord that crosses a kept walk or an earlier chord
/// of `pts` (the chord dropped), as (index of the first point, points).
/// The point a hair past where raw chord `i - 1` last crosses the barrier
/// or an earlier (not neighbouring) chord of `pts`, or `None` when it is
/// within a touch of point `i`.
fn cross_point(barrier: &Barrier, pts: &[Point2], i: usize) -> Option<Point2> {
    const PAST: f64 = 1e-7;
    let (&a, &b) = (pts.get(i.checked_sub(1)?)?, pts.get(i)?);
    let own = pts.get(..i.saturating_sub(1))?.windows(2).filter_map(|w| super::barrier::hit(a, b, w[0], w[1]));
    let t = barrier.last_hit(a, b).into_iter().chain(own).fold(None, |m: Option<f64>, t| Some(m.map_or(t, |m| m.max(t))))?;
    let len = (b.x - a.x).hypot(b.y - a.y);
    let t = t + PAST / len.max(f64::MIN_POSITIVE);
    (len * (1.0 - t) > 10.0 * PAST && t.is_finite()).then(|| Point2::new(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)))
}

fn split(barrier: &Barrier, pts: &[Point2]) -> Vec<(usize, Vec<Point2>)> {
    let mut out = Vec::new();
    let mut kept = Barrier::default();
    let mut at = 0usize;
    while at + 1 < pts.len() {
        let rest = &pts[at..];
        match first_crossing(&[barrier, &kept], rest) {
            None => {
                out.push((at, rest.to_vec()));
                break;
            }
            Some(i) => {
                let p = rest[..=i].to_vec();
                kept.add(&p);
                out.push((at, p));
                at += i + 1;
            }
        }
    }
    out
}


/// The cuts of a loop walk (each loop's cutting half and taper, by
/// `spans`), or the whole walk where it has no spans.
pub(super) fn cut_spans(pts: &[Point2], spans: &[(usize, usize)]) -> Vec<Vec<Point2>> {
    if spans.is_empty() {
        return vec![pts.to_vec()];
    }
    let mut out = Vec::new();
    let mut start = 0usize;
    for &(cut_end, back_end) in spans {
        if let Some(c) = pts.get(start..=cut_end.min(pts.len().saturating_sub(1))).filter(|c| c.len() >= 2 && start < cut_end) {
            out.push(c.to_vec());
        }
        start = back_end;
    }
    out
}

/// The loops with each loop's cut begun at its first chord over the way
/// back's load ([`loops::BACK_LOAD`], read `l`): the air before it joins
/// the way back before it, and before the first loop it is dropped, back
/// to where `clear` (the cutter meets no stock) holds for the link to land.
/// A cut keeps at least one chord.
fn trimmed_heads(mut lp: loops::Loops, l: &[f64], clear: impl Fn(Point2) -> bool) -> loops::Loops {
    let air = |c: usize| l.get(c).is_some_and(|&x| x <= loops::BACK_LOAD);
    let mut start = 0usize;
    let mut drop = 0usize;
    for k in 0..lp.spans.len() {
        let cut_end = lp.spans[k].0;
        let mut j = start;
        while j + 1 < cut_end && air(j) {
            j += 1;
        }
        if k == 0 {
            while j > 0 && !lp.pts.get(j).is_some_and(|&p| clear(p)) {
                j -= 1;
            }
            drop = j;
        } else if let Some(prev) = lp.spans.get_mut(k - 1) {
            prev.1 = j;
        }
        start = lp.spans[k].1;
    }
    if drop > 0 {
        lp.pts.drain(..drop);
        lp.loads.drain(..drop.min(lp.loads.len()));
        for sp in &mut lp.spans {
            *sp = (sp.0.saturating_sub(drop), sp.1.saturating_sub(drop));
        }
    }
    lp
}

/// The most load ahead of a start (2r + 1.5 mm along its heading, every
/// quarter mm) read on the grid and on the front (0 without one): the
/// study's reading of what a start meets (phase 3).
fn ahead_of(d: &Dual, cutter: &Cutter, s: &Start, r: f64) -> [f64; 2] {
    let u = s.pose.u;
    let n = ((2.0 * r + 1.5) / 0.25).ceil() as usize;
    let mut out = [0.0f64; 2];
    for k in 1..=n {
        let t = 0.25 * k as f64;
        let p = Point2::new(s.pose.p.x + t * u.x, s.pose.p.y + t * u.y);
        out[0] = out[0].max(d.grid.load_upto(cutter, p, u, f64::INFINITY));
        if let Some(f) = &d.front {
            out[1] = out[1].max(f.load_upto_r(p, u, cutter.r, f64::INFINITY));
        }
    }
    out
}

/// Change E's state (phase 3): whether the wall passes were tried, and what they did.
#[derive(Debug, Default)]
struct WallRun {
    tried: bool,
    why: &'static str,
    stretches: usize,
    over: usize,
    crossed: usize,
    no_entry: usize,
    led_in: usize,
    walk_fails: usize,
    thin: usize,
    kept: usize,
    length: f64,
    cleared: f64,
}

/// What the wall passes read and change in the plan.
struct WallCtx<'a> {
    grid: &'a mut Dual,
    cutter: &'a Cutter,
    fence: &'a Fence,
    hard: &'a Fence,
    inset: &'a Region,
    law: Law,
    barrier: &'a mut Barrier,
    walks: &'a mut Vec<Walk>,
    links: &'a mut Vec<(usize, Link)>,
    tool: &'a mut Point2,
}

impl WallRun {
    /// Find the wall passes on the front and keep each that walks under the
    /// limit, starts clear of the stock and clears [`MIN_CLEAR`].
    fn run(&mut self, c: &mut WallCtx, why: &'static str) {
        self.tried = true;
        self.why = why;
        let r = c.law.r;
        let Some(front) = c.grid.front.as_ref() else { return };
        let found = super::wall::find(front, c.inset, c.hard, r, 0.5 * c.law.step, c.law.limit, c.law.climb);
        self.stretches += found.stretches;
        self.over += found.over;
        for pts in found.passes {
            let parts = split(c.barrier, &pts);
            if parts.len() > 1 {
                self.crossed += parts.len() - 1;
            }
            for (_, part) in parts {
                if part.len() < 2 {
                    continue;
                }
                let mut part = part;
                let Some(front) = c.grid.front.as_ref() else { return };
                if !front.clear(part[0], part[0], r) {
                    // In from the legal side, across to the wall.
                    match super::wall::lead_in(front, c.hard, &part, r, c.law.climb) {
                        Some(q) if first_crossing(&[&*c.barrier], &[q, part[0]]).is_none() => {
                            part.insert(0, q);
                            self.led_in += 1;
                        }
                        _ => {
                            self.no_entry += 1;
                            continue;
                        }
                    }
                }
                let p0 = part[0];
                let into = link::link(&*c.grid, c.hard, r, *c.tool, p0);
                let before = c.grid.front.as_ref().map_or(0.0, |f| f.area());
                let mark = c.grid.mark();
                let mut st = Steer { grid: &mut *c.grid, cutter: c.cutter, fence: c.fence, hard: c.hard, law: c.law, barrier: None };
                let Some(loads) = st.walk(&part, c.law.limit) else {
                    c.grid.undo(mark);
                    self.walk_fails += 1;
                    continue;
                };
                let cleared = before - c.grid.front.as_ref().map_or(0.0, |f| f.area());
                if cleared < MIN_CLEAR {
                    c.grid.undo(mark);
                    self.thin += 1;
                    continue;
                }
                c.grid.keep();
                self.kept += 1;
                self.cleared += cleared;
                self.length += part.windows(2).map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y)).sum::<f64>();
                c.barrier.add(&part);
                c.links.push((c.walks.len(), into));
                *c.tool = part.last().copied().unwrap_or(*c.tool);
                c.walks.push(Walk { pts: part, loads, end: End::Wall, against: false, loops: 0, spans: Vec::new() });
            }
        }
    }

    fn note(&self) -> String {
        if !self.tried {
            return "wall passes: not needed (the plan ended with a start or a cap)".into();
        }
        format!(
            "wall passes (at {}): {} kept, {:.1} mm long, cleared {:.3} mm2; of {} stretches {} read over the limit; {} splits at kept walks, {} led in from the legal side, {} with no clear way in, {} read over on the walk, {} cleared under {MIN_CLEAR} mm2",
            self.why, self.kept, self.length, self.cleared, self.stretches, self.over, self.crossed, self.led_in, self.no_entry, self.walk_fails, self.thin
        )
    }
}
