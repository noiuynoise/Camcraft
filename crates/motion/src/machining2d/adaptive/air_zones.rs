//! The zone plan's adapter onto this planner (#5568, #6102): the load
//! oracle is the planner's own stock (`raster`, read by the measuring
//! stock's contact law at `quality::rim_for`), the floor router is the
//! microlift return law (`lift_link`, routed through the cleared area by
//! `route` where the straight one is not legal). The plan itself is
//! `zones` (kernel-portable); this module maps it onto walks and joins
//! and reads it the way the old planner's gates read a plan. Ours.

use crate::adaptive_tune::{AdaptiveTune, WhenBlocked};
use crate::geo2d::{Loop, Point2, Region};
use crate::load::{deg_at_rim, load_at_rim};

use super::lift::{Travel, travel};
use super::lift_link::{Leg, LinkLaw, Return, free_map, legs, proved_map, solid_cells};
use super::lift_split::Piece;
use super::lift_swept::Swept;
use super::air_uncross::Kept;
use super::raster::Raster;
use super::zones::{self, Ask, FloorRouter, LoadOracle, Map, WalkKind};
use super::{BITE_LOAD, GRID_PER_D};

/// A routed return's extra clearance off the walls, in grid cells.
const ROUTE_MARGIN_CELLS: f64 = 2.0;

/// The routed returns a level's plan may search for in vain (#6102). Each
/// is an A* search on a fresh clearance map (cells D / 120): a plan whose
/// links find no route pass after pass (a band cut from its open ends
/// under Outside) ran for hours. The fixtures' most is 160 (the neighbour
/// past the stock: 19 links landed, the plan made).
/// On the plot sheet (bug 3) the most in a plan made is 75 (M).
/// Once spent, no route is searched for: a pass no straight link reaches is
/// returned to over the retract plane, and the plan goes on.
pub(super) const ROUTE_MISSES_MAX: usize = 256;

/// From [`ROUTE_MISSES_EARLY`] misses on, a plan whose misses reach this
/// many for each link that landed (plus one) searches no more: its links
/// do not reach the floor. The fixtures' most is 8.0 a link; the band
/// under Outside reads 10 to 16 from its 32nd miss on. On the plot
/// sheet (bug 3) the most in a plan made is 9.4 a link (H).
pub(super) const ROUTE_MISSES_PER_LINK: usize = 12;

/// See [`ROUTE_MISSES_PER_LINK`].
pub(super) const ROUTE_MISSES_EARLY: usize = 64;

/// The planner stock as the zone plan's load oracle.
#[derive(Clone)]
pub(super) struct Stock {
    ras: Raster,
    r: f64,
    rim: f64,
    step: f64,
    /// Chords shorter than this (mm) are read together, as one chord up to
    /// it; 0 reads each alone. The arcs of a minimum cutting radius are
    /// drawn far finer than the stock's cells, and each reading cuts a disc.
    merge: f64,
}

impl Stock {
    /// [`LoadOracle::walk`], short chords read together.
    fn merged(&mut self, pts: &[Point2]) -> Vec<(f64, Point2)> {
        let mut out = Vec::with_capacity(pts.len());
        let mut i = 0;
        while i + 1 < pts.len() {
            let (mut j, mut len) = (i + 1, 0.0);
            while let (Some(a), Some(b)) = (pts.get(j - 1), pts.get(j)) {
                let l = (b.x - a.x).hypot(b.y - a.y);
                if j > i + 1 && len + l > self.merge {
                    break;
                }
                len += l;
                j += 1;
            }
            let (deg, at) = self.ras.walk(&[pts[i], pts[j - 1]], self.r, self.rim, self.step);
            let load = load_at_rim(deg, 2.0 * self.r, self.rim);
            out.extend((i + 1..j).map(|_| (load, at)));
            i = j - 1;
        }
        out
    }
}

impl LoadOracle for Stock {
    fn walk(&mut self, pts: &[Point2]) -> Vec<(f64, Point2)> {
        if self.merge > 0.0 {
            return self.merged(pts);
        }
        let d = 2.0 * self.r;
        pts.windows(2)
            .map(|w| {
                let (deg, at) = self.ras.walk(w, self.r, self.rim, self.step);
                (load_at_rim(deg, d, self.rim), at)
            })
            .collect()
    }
}

/// The microlift return law as the zone plan's floor router.
pub(super) struct Links<'a> {
    center: &'a Region,
    /// The walls widened by the route margin.
    band: Region,
    legs: Vec<Vec<Leg>>,
    swept: Swept,
    stock: &'a Region,
    /// The cells at most a cell off the stock and the walls at the start:
    /// the others are air whatever is cut.
    solid: Vec<bool>,
    bite: f64,
    orbit: (Point2, f64),
    /// The least lift of a return, the longest low one, and its way where
    /// stock stands in it.
    tune: AdaptiveTune,
    /// The walks posted: the crossing law's.
    kept: Kept,
    /// The routed returns searched for in vain ([`ROUTE_MISSES_MAX`]).
    misses: std::cell::Cell<usize>,
    /// The links that landed ([`ROUTE_MISSES_PER_LINK`]).
    landed: usize,
    /// The returns over the retract plane taken with the search spent.
    unsearched: usize,
    /// The link calls refused, by their count (a test's knob: a run no
    /// link reaches).
    #[cfg(test)]
    refuse: std::ops::Range<usize>,
    #[cfg(test)]
    calls: usize,
}

impl Links<'_> {
    /// Is the search for routes spent ([`ROUTE_MISSES_MAX`],
    /// [`ROUTE_MISSES_PER_LINK`])?
    fn spent(&self) -> bool {
        let n = self.misses.get();
        n >= ROUTE_MISSES_MAX || (n >= ROUTE_MISSES_EARLY && n >= ROUTE_MISSES_PER_LINK.saturating_mul(self.landed.saturating_add(1)))
    }

    fn law<'b>(&'b self, s: &'b Stock) -> LinkLaw<'b> {
        LinkLaw { ras: &s.ras, center: self.center, links: &self.legs, swept: &self.swept, stock: Some(self.stock), r: s.r, rim: s.rim, step: s.step, bite: self.bite, orbit: self.orbit, lift: self.tune.lift(), reach: self.tune.stay_down }
    }
}

/// The run `pass` with its air `lead`, which ends on the run's first point
/// as it is posted: the crossing law may have moved that by a rounding
/// (`uncrossed`).
fn landing(lead: &[Point2], pass: &[Point2]) -> Piece {
    let mut lead = lead.to_vec();
    if let (Some(end), Some(&p0)) = (lead.last_mut(), pass.first()) {
        *end = p0;
    }
    Piece { pts: pass.to_vec(), lead, tail: Vec::new(), fine: None }
}

impl FloorRouter<Stock> for Links<'_> {
    type Link = Return;

    fn link(&mut self, s: &Stock, from: Point2, tail: &[Point2], lead: &[Point2], pass: &[Point2]) -> Option<Return> {
        #[cfg(test)]
        {
            self.calls += 1;
            if self.refuse.contains(&(self.calls - 1)) {
                self.misses.set(self.misses.get().saturating_add(1));
                return None;
            }
        }
        let law = self.law(s);
        let p = landing(lead, pass);
        let wide = std::cell::OnceCell::new();
        // The same cells less each one not proved cut whole: a film between
        // two rows of cell centres stands unseen on the first map, so its
        // route runs through it and the exact proof of its legs refuses it.
        let (proved, plain) = (std::cell::OnceCell::new(), std::cell::OnceCell::new());
        // The routed return's cells keep a margin of grid cells off the
        // walls (the cells are read off a stock with the walls widened),
        // so they are legal centres exactly; its legs are proved on the
        // stock itself.
        // No route is searched for where a blocked link lifts over, nor past
        // the budget: only straight links are tried.
        let spent = self.tune.blocked == WhenBlocked::Lift || self.spent();
        let find = |tail: &[Point2], p: &Piece| {
            law.find(from, tail, p, None).or_else(|| {
                if spent {
                    return None;
                }
                let wide = wide.get_or_init(|| {
                    let mut w = s.ras.clone();
                    w.close(&self.band);
                    w
                });
                let map = proved.get_or_init(|| proved_map(wide.clone(), &self.swept, &self.solid));
                let routed = law.find(from, tail, p, Some(map)).or_else(|| law.find(from, tail, p, Some(plain.get_or_init(|| free_map(wide)))));
                if routed.is_none() {
                    self.misses.set(self.misses.get().saturating_add(1));
                }
                routed
            })
        };
        let along = find(tail, &p);
        // Straight up and down the chord, when the lead and tail turn
        // away from the way back: the shorter of the two is taken.
        let straight = Piece { lead: Vec::new(), ..p.clone() };
        let ret = match (along, find(&[], &straight)) {
            (Some(a), Some(b)) => if span(from, &b) < span(from, &a) { b } else { a },
            (a, b) => a.or(b)?,
        };
        self.legs.push(legs(from, &ret));
        self.landed = self.landed.saturating_add(1);
        Some(ret)
    }

    fn over(&mut self, s: &Stock, _: Point2, lead: &[Point2], pass: &[Point2]) -> Option<Return> {
        #[cfg(test)]
        if self.refuse.contains(&self.calls.saturating_sub(1)) {
            return None;
        }
        let p = landing(lead, pass);
        let ret = self.law(s).over(&p, self.stock)?;
        self.legs.push(legs(*ret.down.first()?, &ret));
        self.unsearched += usize::from(self.tune.blocked == WhenBlocked::Around && self.spent());
        Some(ret)
    }

    fn lifts_first(&self) -> bool {
        self.tune.blocked == WhenBlocked::Lift
    }

    fn entered(&mut self, spot: Point2, helix_r: f64) {
        self.orbit = (spot, helix_r);
    }

    fn uncrossed(&self, walk: &mut Vec<Point2>) -> Vec<(usize, usize)> {
        *walk = self.kept.snapped(walk);
        self.kept.runs(walk)
    }

    fn keep(&mut self, walk: &[Point2]) {
        self.kept.add(walk);
        self.swept.cut(walk);
    }
}

/// The XY length of the return from `a`.
fn span(a: Point2, ret: &Return) -> f64 {
    legs(a, ret).iter().map(|l| (l.1.x - l.0.x).hypot(l.1.y - l.0.y)).sum()
}

/// A zone plan with the readings the gates take.
pub(crate) struct AirZones {
    pub map: Map,
    pub walks: Vec<Vec<Point2>>,
    pub joins: Vec<Option<Return>>,
    pub notes: Vec<String>,
    /// Per walk: its kind (read by the dump and the tests).
    #[cfg_attr(not(test), allow(dead_code))]
    pub kinds: Vec<WalkKind>,
    /// The descent's centre, in the air.
    pub spot: Point2,
    /// The worst load (ae/D) read walking the plan, and where: the larger
    /// of the plan's own reading and a fresh stock's.
    pub worst: (f64, Point2),
    /// The share of the reachable stock left standing.
    pub rest: f64,
    /// Its travel a level, read on a fresh stock (`lift::travel`).
    pub travel: Travel,
    /// Per walk, per segment: the load a fresh stock reads (the dump's).
    #[cfg(test)]
    pub marks: Vec<Vec<f64>>,
    /// The worst load and the standing cells, as the plan's own stock
    /// read them and as a fresh stock walking the posted walks reads
    /// them (a test's: they agree when nothing unposted was walked).
    #[cfg(test)]
    pub stocks: [(f64, usize); 2],
    /// The cells a fresh stock leaves standing (the dump's).
    #[cfg(test)]
    pub left: Vec<Point2>,
}

impl AirZones {
    /// Passes reached by a retract hop (the first, the descent's, aside).
    pub fn hops(&self) -> usize {
        self.joins.iter().skip(1).filter(|j| j.is_none()).count()
    }

    /// The share of the walks' length that cuts nothing.
    pub fn air_share(&self) -> f64 {
        let t = &self.travel;
        if t.cut + t.air > 0.0 { t.air / (t.cut + t.air) } else { 0.0 }
    }
}

fn rect(lo: Point2, hi: Point2) -> Result<Region, String> {
    let pts = vec![lo, Point2::new(hi.x, lo.y), hi, Point2::new(lo.x, hi.y)];
    Loop::new(pts).and_then(|l| Region::new(vec![l])).map_err(|e| e.to_string())
}

/// The zone plan of `area` picked on `stock` for `ask`, read by the
/// old planner's gates' own stock; `Err` names why it is not made.
pub(crate) fn air_zones(area: &Region, stock: &Region, ask: &Ask) -> Result<AirZones, String> {
    #[cfg(test)]
    return air_zones_with(area, stock, ask, 0..0);
    #[cfg(not(test))]
    air_zones_with(area, stock, ask)
}

/// [`air_zones`]; in a test, with the link calls `refuse` refused.
pub(super) fn air_zones_with(area: &Region, stock: &Region, ask: &Ask, #[cfg(test)] refuse: std::ops::Range<usize>) -> Result<AirZones, String> {
    let map = Map::new(area, stock, ask).map_err(|e| e.to_string())?;
    let (r, d) = (ask.r, 2.0 * ask.r);
    let Some((lo, hi)) = map.legal.bounds() else { return Err("has no legal cutter centres".into()) };
    let Some((rlo, rhi)) = map.reach.bounds() else { return Err("reaches no stock".into()) };
    // The grid covers every legal disc and its rim, the air read open.
    let pad = (rlo.x - lo.x).max(rlo.y - lo.y).max(hi.x - rhi.x).max(hi.y - rhi.y).max(0.0) + 2.0 * r;
    let mut ras = Raster::from_region(&map.reach, d / GRID_PER_D, pad).map_err(|e| e.to_string())?;
    let m = pad + 2.0 * r;
    let open = rect(Point2::new(rlo.x - m, rlo.y - m), Point2::new(rhi.x + m, rhi.y + m))?.difference(stock).map_err(|e| e.to_string())?;
    ras.open_air(&open);
    let rim = crate::quality::rim_for(d, ras.h);
    let step = r / 10.0;
    let bite = deg_at_rim(BITE_LOAD, d, rim);
    let ras0 = ras.clone();
    // A merged chord stays within a hundredth of the radius of its arc.
    let merge = ask.tune.min_radius.map_or(0.0, |rho| (0.25 * rho).min(0.5 * step));
    let mut st = Stock { ras, r, rim, step, merge };
    let band = map.keep.offset(ask.leave + ROUTE_MARGIN_CELLS * ras0.h).map_err(|e| e.to_string())?;
    let mut links = Links { center: &map.legal, band, legs: Vec::new(), swept: Swept::new(r), stock, solid: solid_cells(&ras0), bite, orbit: (Point2::default(), 0.0), tune: ask.tune, kept: Kept::default(), misses: std::cell::Cell::new(0), landed: 0, unsearched: 0, #[cfg(test)] refuse, #[cfg(test)] calls: 0 };
    let plan = zones::plan(&map, ask, &mut st, &mut links).map_err(|e| e.to_string())?;
    let mut notes = plan.notes;
    let highs = plan.joins.iter().flatten().filter(|j| j.high).count();
    if highs > 0 {
        notes.push(match ask.tune.blocked {
            WhenBlocked::Lift => format!("{highs} links lift to the clearance height, where stock stands in the straight way or it is over the stay-down distance"),
            WhenBlocked::Around => format!("{highs} returns go over the retract plane, where no lifted one runs clear of the stock"),
        });
    }
    if links.unsearched > 0 {
        notes.push(format!("{} of them with no route searched for: {} searches through the cleared floor had found none", links.unsearched, links.misses.get()));
    }
    let travel = travel(&ras0, &plan.walks, &plan.joins, (r, rim, step, bite));
    // The gates' own reading: the walks on a fresh stock.
    let mut re = Stock { ras: ras0, r, rim, step, merge };
    let mut worst = plan.worst;
    #[cfg(test)]
    let mut marks = Vec::with_capacity(plan.walks.len());
    #[cfg(test)]
    let mut replayed = 0.0f64;
    for w in &plan.walks {
        let m = re.walk(w);
        for &(load, at) in &m {
            #[cfg(test)]
            {
                replayed = replayed.max(load);
            }
            if load > worst.0 {
                worst = (load, at);
            }
        }
        #[cfg(test)]
        marks.push(m.into_iter().map(|x| x.0).collect());
    }
    let reach = map.reach.area();
    let rest = if reach > 0.0 { re.ras.standing() as f64 * re.ras.h * re.ras.h / reach } else { 0.0 };
    #[cfg(test)]
    let stocks = [(plan.worst.0, st.ras.standing()), (replayed, re.ras.standing())];
    Ok(AirZones { walks: plan.walks, joins: plan.joins, notes, kinds: plan.kinds, spot: plan.spot, worst, rest, travel, #[cfg(test)]
        marks, #[cfg(test)]
        stocks, #[cfg(test)]
        left: re.ras.standing_at(), map })
}
