//! The fit of one lead (`leads`): where its arc can stand on a walk's
//! start or end - in the legal centres, under the load, over no later
//! pass, its free end and its vertical arc clear of all stock. Ours; the
//! geometry is `zones::arc_at`'s and `lead_rise`'s.

use std::cell::OnceCell;

use crate::geo2d::Point2;
use crate::machining2d::lead_rise::Rise;

use super::air_uncross::Kept;
use super::front::dist;
use super::leads::{End, LeadSpec, Miss, Plan};
use super::lift_link::{Leg, LinkLaw};
use super::lift_swept::Swept;
use super::raster::Raster;
use super::zones::{Lead, arc_at};

/// How far (mm) along a walk its lead may join it past its start (before
/// its end), and the step between: only where the stretch left out leaves
/// no more stock standing. A walk that runs out on a wall ends at a slant
/// to it, and an arc off that very end would dip into the wall.
const SLIDE: f64 = 2.0;
const SLIDE_STEP: f64 = 0.1;

fn unit(a: Point2, b: Point2) -> Option<Point2> {
    let l = dist(a, b);
    (l.is_finite() && l > 1e-9).then(|| Point2::new((b.x - a.x) / l, (b.y - a.y) / l))
}

/// The unit direction of the motion at the free end of `lead`.
fn free_dir(lead: &Lead, onto: bool) -> Point2 {
    let f = lead.free(onto);
    let (x, y) = (f.x - lead.center.x, f.y - lead.center.y);
    let l = x.hypot(y).max(f64::MIN_POSITIVE);
    if lead.ccw { Point2::new(-y / l, x / l) } else { Point2::new(y / l, -x / l) }
}

/// `walk` less its first (`onto`) or last `cut` mm; `None` where it is too
/// short for that.
fn shorter(walk: &[Point2], onto: bool, cut: f64) -> Option<Vec<Point2>> {
    let mut w = walk.to_vec();
    if onto {
        w.reverse();
    }
    let mut left = cut;
    while let [.., a, b] = w[..] {
        let l = dist(a, b);
        if l > left + 1e-3 {
            let t = left / l;
            w.pop();
            w.push(Point2::new(b.x + (a.x - b.x) * t, b.y + (a.y - b.y) * t));
            if onto {
                w.reverse();
            }
            return Some(w);
        }
        left = (left - l).max(0.0);
        w.pop();
    }
    None
}

/// A lead that stands: the end it makes, and the walk as it then runs.
pub(super) type Stands = (End, Vec<Point2>);

/// The state of the level while its leads are placed.
pub(super) struct Shop<'a> {
    pub p: &'a Plan<'a>,
    pub ras: Raster,
    /// Every walk and placed lead of the level, each by its walk's index.
    pub kept: Kept,
    /// The walk in hand.
    pub own: (usize, Kept),
    pub links: Vec<Vec<Leg>>,
    pub swept: Swept,
}

impl Shop<'_> {
    pub(super) fn law(&self) -> LinkLaw<'_> {
        self.law_on(&self.ras)
    }

    fn law_on<'b>(&'b self, ras: &'b Raster) -> LinkLaw<'b> {
        let p = self.p;
        LinkLaw { ras, center: p.legal, links: &self.links, swept: &self.swept, r: p.r, rim: p.rim, step: p.step, bite: p.bite, orbit: p.orbit.unwrap_or_default() }
    }

    /// Walk `pts` at the floor: its worst reading.
    pub(super) fn cut(&mut self, pts: &[Point2]) -> (f64, Point2) {
        self.ras.walk(pts, self.p.r, self.p.rim, self.p.step)
    }

    /// Does the lead arc `pts` cross what it may not: a later pass, or the
    /// walk it leads onto? An earlier pass it may cross, over the floor
    /// that pass cut (decision DE), unless the plan holds it to the whole
    /// law.
    fn crossing(&self, pts: &[Point2], onto: bool) -> bool {
        let own = self.own.0;
        if self.p.over_cut { self.kept.crosses_of(pts, &|w| w > own) || (onto && self.own.1.crosses_any(pts)) } else { self.kept.crosses_but(pts, own) || self.own.1.crosses_any(pts) }
    }

    /// The vertical arc of `s` at `at`, along `dir`, where its run is legal
    /// and clear of the stock `ras` to the height `h`.
    pub(super) fn rise(&self, ras: &Raster, (at, dir): (Point2, Point2), radius: f64, down: bool, h: f64) -> Option<Rise> {
        if radius <= 0.0 {
            return None; // none asked
        }
        let rise = Rise { at, dir, radius, down };
        let air = self.p.column.filter(|_| self.own.0 == 0 && down);
        (self.law_on(ras).rise_clear(&rise, h) && air.is_none_or(|clear| clear(rise.top(h), rise.at))).then_some(rise)
    }

    /// The arc of `s` at the end `end` of a walk that runs along `dir`
    /// there, curled to the side the tool has cleared; with the vertical
    /// arc where that one stands too.
    fn arc(&self, (end, dir): (Point2, Point2), s: &LeadSpec, onto: bool, h: f64) -> Result<End, Miss> {
        let p = self.p;
        let arc = arc_at(end, dir, s.arc.ok_or(Miss::Shape)?, onto, p.climb).ok_or(Miss::Shape)?;
        if !arc.legal(p.legal).unwrap_or(false) {
            return Err(Miss::Wall);
        }
        if self.crossing(&arc.fan, onto) || self.crossing(&arc.hull, onto) {
            return Err(Miss::Cross);
        }
        // Read without its own cut first: never under the true reading.
        if self.ras.peek(&arc.fan, p.rim, p.step) > p.bound && self.ras.clone().walk(&arc.fan, p.r, p.rim, p.step).0 > p.bound {
            return Err(Miss::Load);
        }
        // A lead-out leaves the floor over what it cut itself.
        let after = (!onto).then(|| {
            let mut ras = self.ras.clone();
            ras.walk(&arc.fan, p.r, p.rim, p.step);
            ras
        });
        let ras = after.as_ref().unwrap_or(&self.ras);
        let free = arc.free(onto);
        let air = p.column.filter(|_| self.own.0 == 0 && onto);
        if !ras.stock_clear(free, p.r) || !air.is_none_or(|clear| clear(free, free)) {
            return Err(Miss::Landing);
        }
        let rise = self.rise(ras, (free, free_dir(&arc, onto)), s.rise, onto, h);
        Ok(End { arc: Some(arc), rise })
    }

    /// The arc of `s` at the start (`onto`) or the end of `walk`, with the
    /// walk as it then runs. `whole`: the stock before the walk.
    pub(super) fn place(&self, walk: &[Point2], s: &LeadSpec, onto: bool, h: f64, whole: &Raster) -> Result<Stands, Miss> {
        let end = end_of(walk, onto).ok_or(Miss::Shape)?;
        let whole_rise = |e: &End| e.rise.is_some() || s.rise <= 0.0;
        let (mut flat, mut why): (Option<Stands>, Miss) = match self.arc(end, s, onto, h) {
            Ok(e) if whole_rise(&e) || !self.p.trim => return Ok((e, walk.to_vec())),
            Ok(e) => (Some((e, walk.to_vec())), Miss::Shape),
            Err(m) if !self.p.trim => return Err(m),
            Err(m) => (None, m),
        };
        // The stock the walk leaves whole: no shorter one may leave more.
        let most = OnceCell::new();
        let after = |pts: &[&[Point2]]| {
            let mut ras = whole.clone();
            pts.iter().for_each(|w| {
                ras.walk(w, self.p.r, self.p.rim, self.p.step);
            });
            ras.standing()
        };
        for k in 1..=(SLIDE / SLIDE_STEP) as usize {
            let Some(w) = shorter(walk, onto, k as f64 * SLIDE_STEP) else { break };
            let Some(end) = end_of(&w, onto) else { continue };
            match self.arc(end, s, onto, h) {
                Ok(e) if whole_rise(&e) || flat.is_none() => {
                    let fan = e.arc.as_ref().map_or(&[][..], |a| &a.fan);
                    let pts: [&[Point2]; 2] = if onto { [fan, &w] } else { [&w, fan] };
                    if after(&pts) <= *most.get_or_init(|| after(&[walk])) {
                        if whole_rise(&e) {
                            return Ok((e, w));
                        }
                        flat = Some((e, w));
                    }
                }
                Ok(_) => {}
                Err(m) => why = why.max(m),
            }
        }
        flat.ok_or(why)
    }
}

/// `walk`'s start (`onto`) or end, and the direction it runs there.
pub(super) fn end_of(walk: &[Point2], onto: bool) -> Option<(Point2, Point2)> {
    match (onto, walk) {
        (true, [a, b, ..]) => unit(*a, *b).map(|d| (*a, d)),
        (false, [.., a, b]) => unit(*a, *b).map(|d| (*b, d)),
        _ => None,
    }
}

/// The longest straight approach (mm) the arc may take the place of.
const APPROACH: f64 = 12.0;

/// A turn over this (cosine of 30 degrees) ends an approach.
const TURN_COS: f64 = 0.866;

/// `walk` without the straight approach before its first sharp turn, where
/// that approach sweeps nothing on `ras`: the arc takes its place.
pub(super) fn without_approach(walk: &[Point2], ras: &Raster, r: f64) -> Vec<Point2> {
    let mut acc = 0.0;
    for k in 1..walk.len().saturating_sub(1) {
        acc += dist(walk[k - 1], walk[k]);
        if acc > APPROACH || !ras.capsule_clear(walk[k - 1], walk[k], r) {
            break;
        }
        if let (Some(u), Some(v)) = (unit(walk[k - 1], walk[k]), unit(walk[k], walk[k + 1]))
            && u.x * v.x + u.y * v.y < TURN_COS
        {
            return walk[k..].to_vec();
        }
    }
    walk.to_vec()
}
