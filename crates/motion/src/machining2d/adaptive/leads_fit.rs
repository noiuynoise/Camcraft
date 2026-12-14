//! The fit of one lead (`leads`): where its arc can stand on a walk's
//! start or end - in the legal centres, under the load, over no later
//! pass, its free end and its vertical arc clear of all stock. Ours; the
//! geometry is `zones::arc_at`'s and `lead_rise`'s.

use crate::geo2d::Point2;
use crate::machining2d::lead_rise::Rise;

use super::air_uncross::Kept;
use super::front::dist;
use super::leads::{End, LeadSpec, Miss, Plan};
use super::leads_trim::{TRIM, TRIM_STEP, covered, shorter};
use super::lift_link::{Leg, LinkLaw};
use super::lift_swept::Swept;
use super::raster::Raster;
use super::zones::{Lead, arc_at};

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
        LinkLaw { ras, center: p.legal, links: &self.links, swept: &self.swept, r: p.r, rim: p.rim, step: p.step, bite: p.bite, orbit: p.orbit.unwrap_or_default(), lift: p.lift }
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
    fn arc(&self, (end, dir): (Point2, Point2), s: &LeadSpec, onto: bool, h: f64, ras: &Raster) -> Result<End, Miss> {
        let p = self.p;
        let arc = arc_at(end, dir, s.arc.ok_or(Miss::Shape)?, onto, p.climb).ok_or(Miss::Shape)?;
        if !arc.legal(p.legal).unwrap_or(false) {
            return Err(Miss::Wall);
        }
        if self.crossing(&arc.fan, onto) || self.crossing(&arc.hull, onto) {
            return Err(Miss::Cross);
        }
        // Read without its own cut first: never under the true reading.
        if ras.peek(&arc.fan, p.rim, p.step) > p.bound && ras.clone().walk(&arc.fan, p.r, p.rim, p.step).0 > p.bound {
            return Err(Miss::Load);
        }
        // A lead-out leaves the floor over what it cut itself.
        let after = (!onto).then(|| {
            let mut cut = ras.clone();
            cut.walk(&arc.fan, p.r, p.rim, p.step);
            cut
        });
        let ras = after.as_ref().unwrap_or(ras);
        let free = arc.free(onto);
        let air = p.column.filter(|_| self.own.0 == 0 && onto);
        if !ras.stock_clear(free, p.r) || !air.is_none_or(|clear| clear(free, free)) {
            return Err(Miss::Landing);
        }
        let rise = self.rise(ras, (free, free_dir(&arc, onto)), s.rise, onto, h);
        Ok(End { arc: Some(arc), rise })
    }

    /// The arc of `s` at the start (`onto`) or the end of `walk`, with the
    /// walk as it then runs. `whole`: the stock before the walk; `done`:
    /// the walks before it.
    ///
    /// A walk that runs out on a wall ends at a slant to it, and an arc off
    /// that very end dips into the wall. Such a walk is cut back to the
    /// first place where the arc stands in the legal centres, if the rest
    /// of the plan cuts all that the piece cut off would have.
    pub(super) fn place(&self, walk: &[Point2], s: &LeadSpec, onto: bool, h: f64, whole: &Raster, done: &[Vec<Point2>]) -> Result<Stands, Miss> {
        let p = self.p;
        let end = end_of(walk, onto).ok_or(Miss::Shape)?;
        match self.arc(end, s, onto, h, &self.ras) {
            Ok(e) => return Ok((e, walk.to_vec())),
            Err(Miss::Wall) if p.trim => {}
            Err(m) => return Err(m),
        }
        let spec = s.arc.ok_or(Miss::Shape)?;
        let fits = |w: &[Point2]| end_of(w, onto).and_then(|(at, dir)| arc_at(at, dir, spec, onto, p.climb)).is_some_and(|a| a.legal(p.legal).unwrap_or(false));
        let Some((w, off)) = (1..=(TRIM / TRIM_STEP).round() as usize).map_while(|k| shorter(walk, onto, k as f64 * TRIM_STEP)).find(|(w, _)| fits(w)) else {
            return Err(Miss::Wall);
        };
        let end = end_of(&w, onto).ok_or(Miss::Shape)?;
        // A lead-out reads the stock the shorter walk leaves.
        let cut = (!onto).then(|| {
            let mut ras = whole.clone();
            ras.walk(&w, p.r, p.rim, p.step);
            ras
        });
        let e = self.arc(end, s, onto, h, cut.as_ref().unwrap_or(&self.ras))?;
        let fan = e.arc.as_ref().map_or_else(Vec::new, |a| a.fan.clone());
        let later = p.walks.get(self.own.0 + 1..).unwrap_or_default();
        let rest = done.iter().chain(later).map(Vec::as_slice).chain([&w[..], &fan[..]]);
        if covered(&off, rest, p.stock, p.r) { Ok((e, w)) } else { Err(Miss::Wall) }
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
