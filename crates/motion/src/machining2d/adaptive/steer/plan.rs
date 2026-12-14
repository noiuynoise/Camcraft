//! The whole plan of the steered prototype: find a start (`link`), run a
//! pass (`path`), cut it into the stock grid, link to the next start, until
//! no reachable stock is left or a cap is hit. A stop by a cap is written
//! into the notes. The concept is the user's (2D Adaptive ledger, DM,
//! 2026-12-14); the driver is ours.

use std::time::Instant;

use crate::geo2d::{Point2, Region};

use super::super::zones::{Ask, Map};
use super::fence::Fence;
use super::grid::{Grid, cell_for};
use super::link::{self, Link, LinkKind};
use super::overlap::Cutter;
use super::path::{End, INSET, Law, Steer, smoothed};

/// The steering turn (mm) where no minimum cutting radius is asked: the
/// sharpest gate 2 ran at.
pub(super) const FREE_TURN: f64 = 0.5;
/// One step of the cutter (mm).
const STEP: f64 = 0.2;
/// The cut tolerance the grid is sized by (mm).
const TOL: f64 = 0.02;
/// A pass that clears less than this (mm2) is barren: taken back, its
/// start not tried again.
const MIN_CLEAR: f64 = 0.5;
/// No start is tried again within this (mm) of a barren one.
const BAN: f64 = 2.0;

/// When a plan gives up.
#[derive(Clone, Copy, Debug)]
pub(super) struct Caps {
    pub passes: usize,
    pub secs: f64,
    /// Barren starts in a row.
    pub barren: usize,
}

impl Default for Caps {
    fn default() -> Caps {
        Caps { passes: 600, secs: 600.0, barren: 40 }
    }
}

/// One pass as cut.
#[derive(Clone, Debug)]
pub(super) struct Walk {
    pub pts: Vec<Point2>,
    /// The most overlap (of D) along each segment.
    pub loads: Vec<f64>,
    pub end: End,
}

#[derive(Clone, Debug)]
pub(super) struct Plan {
    pub keep: Region,
    pub reach: Region,
    pub walks: Vec<Walk>,
    /// The link onto each walk but the first: (walk index, link).
    pub links: Vec<(usize, Link)>,
    pub notes: Vec<String>,
    pub limit: f64,
    pub bite: f64,
    /// Of the cells the tool can reach, the share left (%).
    pub rest_pct: f64,
    pub cell: f64,
    /// The centres of the 1 mm squares where stock is left (any cell).
    pub left: Vec<Point2>,
}

impl Plan {
    pub fn worst(&self) -> f64 {
        self.walks.iter().flat_map(|w| w.loads.iter().copied()).fold(0.0, f64::max)
    }
}

/// The plan of `area` on `stock` for the tool, limit and minimum cutting
/// radius of `ask`, steered to the overlap `load` (of D). `Err` names why there is none.
pub(super) fn plan(area: &Region, stock: &Region, ask: &Ask, load: f64, caps: Caps) -> Result<Plan, String> {
    let t0 = Instant::now();
    let map = Map::new(area, stock, ask).map_err(|e| format!("map: {e}"))?;
    let r = ask.r;
    let turn = ask.tune.min_radius.unwrap_or(FREE_TURN);
    let law = Law { r, target: load, limit: ask.limit, bite: ask.bite, turn, climb: ask.climb, step: STEP };
    if !(load.is_finite() && load > law.bite && load <= law.limit && turn.is_finite() && turn > 0.0) {
        return Err(format!("the steered plan needs a load over the bite and up to the limit, and a turn above 0 (load {load}, turn {turn})"));
    }
    let hard = Fence::new(&map.legal)?;
    let inset = map.legal.offset_round(-INSET, 2.5e-4).map_err(|e| format!("inset: {e}"))?;
    let fence = Fence::new(&inset)?;
    let mut grid = Grid::new(&map.reach, cell_for(TOL, 2.0 * r))?;
    let cutter = Cutter::new(r, grid.h);
    let cell = grid.h;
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
    loop {
        if walks.len() >= caps.passes {
            notes.push(format!("capped: {} passes, the most a plan may have", caps.passes));
            break;
        }
        if t0.elapsed().as_secs_f64() > caps.secs {
            notes.push(format!("capped: the plan time of {:.0} s is spent", caps.secs));
            break;
        }
        if barren_row >= caps.barren {
            notes.push(format!("capped: {barren_row} starts in a row cleared under {MIN_CLEAR} mm2 each"));
            break;
        }
        let Some(s) = link::start(&grid, &fence, r, law.climb, tool, &banned, BAN) else {
            // The stock has changed since the barren starts were banned:
            // they are tried once more (the barren cap still ends it).
            if !banned.is_empty() && link::start(&grid, &fence, r, law.climb, tool, &[], BAN).is_some() {
                banned.clear();
                unbanned += 1;
                continue;
            }
            notes.push("no start left: no legal centre clear of the stock stands within the start band beside it (naive start finder)".into());
            break;
        };
        // Read on the stock as it stands before the pass cuts.
        let into = (!walks.is_empty()).then(|| link::link(&grid, &hard, r, tool, s.pose.p));
        let before = grid.standing();
        let mark = grid.mark();
        let mut st = Steer { grid: &mut grid, cutter: &cutter, fence: &fence, hard: &hard, law };
        let raw = st.pass(&s);
        st.grid.undo(mark);
        let walked = if raw.pts.len() < 2 {
            None
        } else {
            let pts = (0..3).fold(raw.pts.clone(), |p, _| smoothed(&p));
            match st.walk(&pts, law.limit) {
                Some(l) => Some((pts, l)),
                None => {
                    st.grid.undo(mark);
                    // The raw path, up to its first chord over the limit.
                    let upto = st.walk(&raw.pts, f64::INFINITY).map(|l| l.iter().position(|&x| x > law.limit).unwrap_or(l.len()));
                    st.grid.undo(mark);
                    if upto.is_some_and(|n| n + 1 < raw.pts.len()) {
                        cut_short += 1;
                    }
                    match upto.and_then(|n| raw.pts.get(..=n)).filter(|p| p.len() >= 2).and_then(|p| st.walk(p, law.limit).map(|l| (p.to_vec(), l))) {
                        Some((p, l)) => Some((p, l)),
                        None => {
                            notes.push(format!("a pass from ({:.2}, {:.2}) was dropped: its raw path left the legal centres or read over the limit at once", s.pose.p.x, s.pose.p.y));
                            None
                        }
                    }
                }
            }
        };
        let cleared = before.saturating_sub(grid.standing()) as f64 * cell * cell;
        if std::env::var_os("STEER_TRACE").is_some() {
            eprintln!(
                "turn {turn}: pass {} try at ({:.2}, {:.2}) u ({:.2}, {:.2}): raw {} pts, end {:?}, back {}, walked {:?}, cleared {cleared:.2} mm2, {:.1} s",
                walks.len(), s.pose.p.x, s.pose.p.y, s.pose.u.x, s.pose.u.y, raw.pts.len(), raw.end, raw.back,
                walked.as_ref().map(|(p, _)| p.len()), t0.elapsed().as_secs_f64()
            );
        }
        let Some((pts, loads)) = walked.filter(|(p, l)| l.len() + 1 == p.len() && cleared >= MIN_CLEAR) else {
            grid.undo(mark);
            banned.push(s.pose.p);
            (barren_row, barren) = (barren_row + 1, barren + 1);
            continue;
        };
        grid.keep();
        barren_row = 0;
        if loads.iter().any(|&l| l > law.limit) {
            over_limit += 1;
        }
        if let Some(l) = into {
            links.push((walks.len(), l));
        }
        tool = pts.last().copied().unwrap_or(tool);
        walks.push(Walk { pts, loads, end: raw.end });
    }
    let rest_pct = 100.0 * grid.standing() as f64 / initial as f64;
    let k = ((1.0 / cell).round() as usize).max(1);
    let (o, sx, _, counts) = grid.squares(k, 0);
    let side = k as f64 * cell;
    let left = counts.iter().enumerate().filter(|(_, c)| **c > 0).map(|(i, _)| Point2::new(o.x + ((i % sx) as f64 + 0.5) * side, o.y + ((i / sx) as f64 + 0.5) * side)).collect();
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
    let over = links.iter().filter(|(_, l)| l.kind == LinkKind::Over).count();
    notes.push(format!("{} links: {} straight at the floor, {over} over the clearance plane", links.len(), links.len() - over));
    notes.push(format!("rest is of the stock the tool can reach, read on the {cell:.3} mm grid"));
    if let Ok(remove) = stock.intersect(area) {
        let all = remove.area();
        if all > 0.0 {
            notes.push(format!("the tool cannot reach {:.1} % of the stock in the area (unreach)", 100.0 * (all - map.reach.area()).max(0.0) / all));
        }
    }
    Ok(Plan { keep: map.keep, reach: map.reach, walks, links, notes, limit: law.limit, bite: law.bite, rest_pct, cell, left })
}
