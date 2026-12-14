//! The leads of a level's plan (F42, F43; decisions DD, DE, DF): the
//! finished walks get their arc on and their arc off, and the returns
//! between them run from the one to the other. It is one step after the
//! planner, the same for the zone plan, the air rings, the pocket spiral
//! and the Offset rings, so a plan without leads is not touched.
//!
//! - The Z part (the descent, or a return's landing) ends on a vertical
//!   arc (`lead_rise`) clear of all stock: the tool is at the cutting Z
//!   before it meets stock.
//! - The XY part (`zones::arc_at`) may cut, never over the load, and ends
//!   tangent on the walk. The lead-out is the mirror.
//! - An arc has the radius and the sweep asked. Where it does not fit, that
//!   one part of that one lead is the plain one - the walk as planned, the
//!   landing as planned - and is named: never a smaller arc.
//! - A descent in material has no air to lead in from: its walk owes no
//!   lead-in, which is not a lead that does not fit.
//!
//! Provenance: the tangential arc approach and retract of machining
//! handbooks; the stock, the crossing law and the return law are this
//! planner's. Our own design.

use std::cell::OnceCell;
use std::rc::Rc;

use crate::geo2d::{Point2, Region};
use crate::machining2d::lead_rise::Rise;

use super::air_uncross::Kept;
use super::leads_fit::{Shop, end_of, without_approach};
use super::leads_trim::covered;
use super::lift_lead::Ends;
use super::lift_link::{Return, crosses_any, free_map, legs, lifts};
use super::lift_swept::Swept;
use super::raster::Raster;
use super::zones::{Lead, LeadArc};

/// One lead asked: its horizontal arc (`None`: an arc this plan does not
/// make) and its vertical radius (mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct LeadSpec {
    pub arc: Option<LeadArc>,
    pub rise: f64,
}

/// The leads asked.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct LeadAsk {
    pub on: Option<LeadSpec>,
    pub off: Option<LeadSpec>,
}

/// One end of a walk: its horizontal arc and its vertical one, each where
/// it fits.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct End {
    pub arc: Option<Lead>,
    pub rise: Option<Rise>,
}

impl End {
    fn plain(&self) -> bool {
        self.arc.is_none() && self.rise.is_none()
    }

    /// Where the tool stands at the free end: the arc's, else the walk's.
    fn at(&self, walk: Option<Point2>, onto: bool) -> Point2 {
        self.arc.as_ref().map(|a| a.free(onto)).or(walk).unwrap_or_default()
    }
}

/// The ends of one walk.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Ended {
    pub on: End,
    pub off: End,
}

/// Why a part of a lead does not fit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Miss {
    /// The walk has no direction there, or the arc is no arc.
    Shape,
    /// The horizontal arc leaves the legal centres.
    Wall,
    /// It crosses a later pass of its level.
    Cross,
    /// It cuts over the load.
    Load,
    /// Its free end stands on stock.
    Landing,
    /// The vertical arc has no clear, legal room.
    Rise,
    /// No return reaches the lead.
    Link,
}

/// The plan the leads are put on, and what they are read with.
pub(super) struct Plan<'a> {
    pub walks: &'a [Vec<Point2>],
    pub joins: &'a [Option<Return>],
    /// The legal cutter centres.
    pub legal: &'a Region,
    /// The stock before the level.
    pub ras: &'a Raster,
    pub climb: bool,
    pub r: f64,
    pub rim: f64,
    pub step: f64,
    /// The most a lead may read (degrees at `rim`), and what reads as air.
    pub bound: f64,
    pub bite: f64,
    /// May a lead cross the path of an earlier pass of its level? The tool
    /// stands there on floor that pass cut (decision DE).
    pub over_cut: bool,
    /// May a walk be cut back where its lead then fits?
    pub trim: bool,
    /// The least lift of a return (mm).
    pub lift: f64,
    /// The outline of the stock (`None`: material everywhere).
    pub stock: Option<&'a Region>,
    /// The descent's circle where it goes down in material: that walk owes
    /// no lead-in. `None`: it goes down in the air.
    pub orbit: Option<(Point2, f64)>,
    /// Is the tool's column clear of the stock at every height, from the
    /// one centre to the other? Asked of the level's descent in the air.
    pub column: Option<&'a dyn Fn(Point2, Point2) -> bool>,
}

/// The plan with its leads.
#[derive(Debug)]
pub(crate) struct Led {
    pub walks: Vec<Vec<Point2>>,
    pub joins: Vec<Option<Return>>,
    pub ends: Vec<Ended>,
    /// The parts that do not fit.
    pub missed: Vec<NoFit>,
    /// The worst reading of the whole plan, its leads included (degrees at
    /// the rim), and where.
    pub worst: (f64, Point2),
    /// The cells left standing.
    pub standing: usize,
}

/// A part of a lead that does not fit: of which walk, which end, where and
/// why; the vertical part for [`Miss::Rise`], else the horizontal one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct NoFit {
    pub walk: usize,
    pub onto: bool,
    pub at: Point2,
    pub why: Miss,
}

/// The walk last placed, until the return off it is settled: its lead-out
/// may still go where no return leaves it.
struct Last {
    /// Its walk and end as they stand, and the walk without a lead-out.
    walk: Vec<Point2>,
    off: End,
    plain: Vec<Point2>,
    /// The stock before the walk, its lead-in cut.
    before: Raster,
}

fn own(walk: &[Point2]) -> Kept {
    let mut k = Kept::default();
    k.add(walk);
    k
}

/// The plan `p` with the leads `a` that fit.
pub(super) fn led(p: &Plan<'_>, a: &LeadAsk) -> Led {
    let mut kept = Kept::default();
    p.walks.iter().enumerate().for_each(|(k, w)| kept.add_as(w, k));
    let mut shop = Shop { p, ras: p.ras.clone(), kept, own: (0, Kept::default()), links: Vec::new(), swept: Swept::new(p.r) };
    let n = p.walks.len();
    let mut out = Led { walks: Vec::with_capacity(n), joins: vec![None; n], ends: Vec::with_capacity(n), missed: Vec::new(), worst: (0.0, Point2::default()), standing: 0 };
    let mut last: Option<Last> = None;
    for (k, planned) in p.walks.iter().enumerate() {
        let at = planned.first().copied().unwrap_or_default();
        let hop = k > 0 && p.joins.get(k).is_none_or(Option::is_none);
        // A descent in material (the entry, or a hop's) has no air.
        let lead = a.on.filter(|_| if k == 0 { p.orbit.is_none() } else { !hop });
        let (mut on, mut walk) = lead.map_or((Ok(End::default()), planned.clone()), |s| {
            let bare = without_approach(planned, &shop.ras, p.r);
            shop.own = (k, own(&bare));
            let h = if k == 0 { s.rise } else { p.lift };
            match shop.place(&bare, &s, true, h, &shop.ras, &out.walks) {
                Ok((e, w)) => (Ok(e), w),
                Err(why) => {
                    // A straight lead, its landing still on the vertical arc.
                    let rise = end_of(planned, true).and_then(|e| shop.rise(&shop.ras, e, s.rise, true, h));
                    out.missed.push(NoFit { walk: k, onto: true, at, why });
                    (Err(End { arc: None, rise }), planned.clone())
                }
            }
        });
        let straight = on.is_err();
        let mut on_end = match &mut on {
            Ok(e) | Err(e) => std::mem::take(e),
        };
        if let Some(prev) = last.take() {
            let join = p.joins.get(k).cloned().flatten();
            let ret = reach(&mut shop, &mut out, (prev, &mut on_end), (k, &mut walk, planned), join, straight);
            if let Some(ret) = &ret {
                let from = out.ends.last().zip(out.walks.last()).map_or(at, |(e, w)| e.off.at(w.last().copied(), false));
                shop.links.push(legs(from, ret));
            }
            out.joins[k] = ret;
        }
        if lead.is_some_and(|s| s.rise > 0.0) && on_end.rise.is_none() {
            out.missed.push(NoFit { walk: k, onto: true, at: on_end.at(walk.first().copied(), true), why: Miss::Rise });
        }
        let mut floor = |shop: &mut Shop<'_>, pts: &[Point2]| {
            let w = shop.cut(pts);
            if w.0 > out.worst.0 {
                out.worst = w;
            }
        };
        if let Some(l) = &on_end.arc {
            floor(&mut shop, &l.fan);
            shop.kept.add_as(&l.fan, k);
        }
        let before = shop.ras.clone();
        floor(&mut shop, &walk);
        let plain = walk.clone();
        let mut off = End::default();
        if let Some(s) = a.off {
            shop.own = (k, own(&walk));
            // Off to a return's lift, or all the way up.
            let h = if p.joins.get(k + 1).is_some_and(Option::is_some) { p.lift } else { s.rise };
            let end = walk.last().copied().unwrap_or(at);
            match shop.place(&walk, &s, false, h, &before, &out.walks) {
                Ok((e, w)) => {
                    // Cut as it is posted: a shorter walk leaves its end.
                    shop.ras = before.clone();
                    floor(&mut shop, &w);
                    (off, walk) = (e, w);
                    if let Some(l) = &off.arc {
                        floor(&mut shop, &l.fan);
                        shop.kept.add_as(&l.fan, k);
                    }
                }
                Err(why) => {
                    off.rise = end_of(&walk, false).and_then(|e| shop.rise(&shop.ras, e, s.rise, false, h));
                    out.missed.push(NoFit { walk: k, onto: false, at: end, why });
                }
            }
            if s.rise > 0.0 && off.rise.is_none() {
                out.missed.push(NoFit { walk: k, onto: false, at: off.at(walk.last().copied(), false), why: Miss::Rise });
            }
        }
        last = Some(Last { walk: walk.clone(), off: off.clone(), plain, before });
        out.walks.push(walk);
        out.ends.push(Ended { on: on_end, off });
    }
    out.standing = shop.ras.standing();
    out
}

/// The return from the last walk onto walk `k`, with the most of their two
/// leads that one reaches: both, the lead-in's alone, the lead-out's alone,
/// none. A lead left out is named, and its walk stands as planned.
fn reach(
    shop: &mut Shop<'_>,
    out: &mut Led,
    (prev, on): (Last, &mut End),
    (k, walk, planned): (usize, &mut Vec<Point2>, &[Point2]),
    join: Option<Return>,
    straight: bool,
) -> Option<Return> {
    let join = join?;
    let map: OnceCell<Rc<Vec<f64>>> = OnceCell::new();
    // An end without an arc leaves, or lands, as the planned return does.
    let ends = |off: &End, w: &[Point2], on: &End, v: &[Point2]| Ends {
        from: off.at(w.last().copied(), false),
        off: off.rise,
        up: if off.arc.is_none() { join.up.clone() } else { Vec::new() },
        down: if on.arc.is_none() { join.down.clone() } else { vec![on.at(v.first().copied(), true)] },
        on: on.rise,
        clear: on.arc.is_some(),
    };
    let none = End::default();
    let free = |shop: &Shop<'_>| Rc::clone(map.get_or_init(|| Rc::new(free_map(&shop.ras))));
    // The stock without the lead-out: the walk whole, its arc not cut.
    let bare = |shop: &Shop<'_>| {
        let mut ras = prev.before.clone();
        ras.walk(&prev.plain, shop.p.r, shop.p.rim, shop.p.step);
        ras
    };
    // The return with the most of the two ends given: lifted over the
    // floor before over the retract plane, with both vertical arcs before
    // one or none.
    let go = |shop: &Shop<'_>, out: &Led, off: &End, w: &[Point2], on: &End, v: &[Point2]| -> Option<(Return, [bool; 2])> {
        let cut = |run: &[Point2]| {
            let done = out.walks.iter().take(k.saturating_sub(1)).map(Vec::as_slice).chain([w]);
            covered(run, done, shop.p.stock, shop.p.r)
        };
        let keeps = [[true, true], [false, true], [true, false], [false, false]].into_iter().filter(|[a, b]| (*a || off.rise.is_some()) && (*b || on.rise.is_some()));
        let with = |[a, b]: [bool; 2]| {
            let e = ends(&End { arc: off.arc.clone(), rise: off.rise.filter(|_| a) }, w, &End { arc: on.arc.clone(), rise: on.rise.filter(|_| b) }, v);
            (e, [a, b])
        };
        let all: Vec<_> = keeps.map(with).collect();
        all.iter().find_map(|(e, b)| shop.law().led(e, &|| free(shop)).map(|r| (r, *b))).or_else(|| all.iter().find_map(|(e, b)| shop.law().led_high(e, &cut).map(|r| (r, *b))))
    };
    let j = k.saturating_sub(1);
    let (p_at, at) = (prev.plain.last().copied().unwrap_or_default(), planned.first().copied().unwrap_or_default());
    let no_rise_off = |out: &mut Led| {
        if let Some(e) = out.ends.get_mut(j)
            && e.off.rise.take().is_some()
        {
            out.missed.push(NoFit { walk: j, onto: false, at: p_at, why: Miss::Rise });
        }
    };
    if (!on.plain() || !prev.off.plain()) && let Some((r, [a, b])) = go(shop, out, &prev.off, &prev.walk, on, walk) {
        if !a {
            no_rise_off(out);
        }
        on.rise = on.rise.filter(|_| b);
        return Some(r);
    }
    if !prev.off.plain() {
        // Off the last walk straight, onto this one led.
        let whole = bare(shop);
        let kept = std::mem::replace(&mut shop.ras, whole);
        if !on.plain()
            && let Some((r, [_, b])) = go(shop, out, &none, &prev.plain, on, walk)
        {
            on.rise = on.rise.filter(|_| b);
            drop_off(out, j, &prev, p_at);
            return Some(r);
        }
        shop.ras = kept;
        if !on.plain()
            && let Some((r, [a, _])) = go(shop, out, &prev.off, &prev.walk, &none, planned)
        {
            if !a {
                no_rise_off(out);
            }
            drop_on(out, on, (k, walk, planned), at, straight);
            return Some(r);
        }
        shop.ras = bare(shop);
        drop_off(out, j, &prev, p_at);
    }
    if !on.plain() {
        drop_on(out, on, (k, walk, planned), at, straight);
    }
    // The planned return, at the first lift that crosses none laid since.
    let mut ret = join.clone();
    if !ret.high {
        let first = ret.lift;
        for lift in std::iter::once(first).chain(lifts(shop.p.lift)) {
            ret.lift = lift;
            if !crosses_any(&legs(p_at, &ret), &shop.links) {
                return Some(ret);
            }
        }
        ret.lift = first;
        if let Some(r) = shop.law().led(&ends(&none, &prev.plain, &none, planned), &|| free(shop)) {
            return Some(r);
        }
    }
    Some(ret)
}

/// Walk `j` ends as planned: no return leaves its lead-out.
fn drop_off(out: &mut Led, j: usize, prev: &Last, at: Point2) {
    if let (Some(w), Some(e)) = (out.walks.get_mut(j), out.ends.get_mut(j)) {
        *w = prev.plain.clone();
        e.off = End::default();
    }
    if prev.off.arc.is_some() {
        out.missed.push(NoFit { walk: j, onto: false, at, why: Miss::Link });
    }
    if prev.off.rise.is_some() {
        out.missed.push(NoFit { walk: j, onto: false, at, why: Miss::Rise });
    }
}

/// Walk `k` starts as planned: no return reaches its lead-in.
fn drop_on(out: &mut Led, on: &mut End, (k, walk, planned): (usize, &mut Vec<Point2>, &[Point2]), at: Point2, straight: bool) {
    *walk = planned.to_vec();
    *on = End::default();
    if !straight {
        out.missed.push(NoFit { walk: k, onto: true, at, why: Miss::Link });
    }
}
