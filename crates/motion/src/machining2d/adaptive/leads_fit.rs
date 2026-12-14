//! The fit of one lead (`leads`): where its arc can stand on a walk's
//! start or end - in the legal centres, under the load, over no later
//! pass, its free end and its vertical arc clear of all stock. Ours; the
//! geometry is `zones::arc_at`'s and `lead_rise`'s.

use crate::geo2d::Point2;
use crate::machining2d::lead_rise::Rise;

use super::air_uncross::Kept;
use super::front::dist;
use super::leads::{End, LeadSpec, Miss, Plan};
use super::leads_trim::{TRIM, TRIM_HALVES, TRIM_STEP, covered, shorter};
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

/// The floor of the level as the walks and leads so far left it: on the
/// planner's cells, and exactly.
#[derive(Clone)]
pub(super) struct Floor {
    pub ras: Raster,
    /// The same cuts for the exact law of a link.
    swept: Swept,
    cut: Vec<Vec<Point2>>,
}

impl Floor {
    pub(super) fn new(ras: Raster, r: f64) -> Self {
        Floor { ras, swept: Swept::new(r), cut: Vec::new() }
    }

    /// Cut along `pts`: its worst reading.
    pub(super) fn walk(&mut self, pts: &[Point2], p: &Plan<'_>) -> (f64, Point2) {
        self.swept.cut(pts);
        self.cut.push(pts.to_vec());
        self.ras.walk(pts, p.r, p.rim, p.step)
    }

    /// Does the whole tool, run along `run`, stand over no stock? Read on
    /// the exact areas cut: the cells miss a film thinner than one.
    pub(super) fn clear(&self, run: &[Point2], p: &Plan<'_>) -> bool {
        covered(run, self.cut.iter().map(Vec::as_slice), p.stock, p.r)
    }
}

/// The state of the level while its leads are placed.
pub(super) struct Shop<'a> {
    pub p: &'a Plan<'a>,
    pub floor: Floor,
    /// Every walk and placed lead of the level, each by its walk's index.
    pub kept: Kept,
    /// The walk in hand.
    pub own: (usize, Kept),
    pub links: Vec<Vec<Leg>>,
}

impl Shop<'_> {
    pub(super) fn law(&self) -> LinkLaw<'_> {
        self.law_on(&self.floor)
    }

    fn law_on<'b>(&'b self, floor: &'b Floor) -> LinkLaw<'b> {
        let p = self.p;
        LinkLaw { ras: &floor.ras, center: p.legal, links: &self.links, swept: &floor.swept, r: p.r, rim: p.rim, step: p.step, bite: p.bite, orbit: p.orbit.unwrap_or_default(), lift: p.lift }
    }

    /// Walk `pts` at the floor: its worst reading.
    pub(super) fn cut(&mut self, pts: &[Point2]) -> (f64, Point2) {
        self.floor.walk(pts, self.p)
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
    /// and clear of the stock of `floor` to the height `h`.
    pub(super) fn rise(&self, floor: &Floor, (at, dir): (Point2, Point2), radius: f64, down: bool, h: f64) -> Option<Rise> {
        if radius <= 0.0 {
            return None; // none asked
        }
        let rise = Rise { at, dir, radius, down };
        let air = self.p.column.filter(|_| self.own.0 == 0 && down);
        (self.law_on(floor).rise_clear(&rise, h) && air.is_none_or(|clear| clear(rise.top(h), rise.at)) && floor.clear(&[rise.top(h), rise.at], self.p)).then_some(rise)
    }

    /// The arc of `s` at the end `end` of a walk that runs along `dir`
    /// there, curled to the side the tool has cleared; with the vertical
    /// arc where that one stands too.
    fn arc(&self, (end, dir): (Point2, Point2), s: &LeadSpec, onto: bool, h: f64, floor: &Floor) -> Result<End, Miss> {
        let p = self.p;
        let arc = arc_at(end, dir, s.arc.ok_or(Miss::Shape)?, onto, p.climb).ok_or(Miss::Shape)?;
        if !arc.legal(p.legal).unwrap_or(false) {
            return Err(Miss::Wall);
        }
        if self.crossing(&arc.fan, onto) || self.crossing(&arc.hull, onto) {
            return Err(Miss::Cross);
        }
        // Read without its own cut first: never under the true reading.
        if floor.ras.peek(&arc.fan, p.rim, p.step) > p.bound && floor.ras.clone().walk(&arc.fan, p.r, p.rim, p.step).0 > p.bound {
            return Err(Miss::Load);
        }
        // A lead-out leaves the floor over what it cut itself.
        let after = (!onto).then(|| {
            let mut cut = floor.clone();
            cut.walk(&arc.fan, p);
            cut
        });
        let floor = after.as_ref().unwrap_or(floor);
        let free = arc.free(onto);
        let air = p.column.filter(|_| self.own.0 == 0 && onto);
        if !floor.ras.stock_clear(free, p.r) || !air.is_none_or(|clear| clear(free, free)) {
            return Err(Miss::Landing);
        }
        let rise = self.rise(floor, (free, free_dir(&arc, onto)), s.rise, onto, h);
        Ok(End { arc: Some(arc), rise })
    }

    /// The arc of `s` at the start (`onto`) or the end of `walk`, with the
    /// walk as it then runs. `whole`: the stock before the walk; `done`:
    /// the walks before it.
    ///
    /// A walk that runs out on a wall ends at a slant to it, and an arc off
    /// that very end dips into the wall, or over a later walk that rides
    /// the wall through that end. Such a walk is cut back to the first
    /// place where the arc stands in the legal centres and crosses nothing
    /// it may not, if the rest of the plan cuts all that the piece cut off
    /// would have.
    pub(super) fn place(&self, walk: &[Point2], s: &LeadSpec, onto: bool, h: f64, whole: &Floor, done: &[Vec<Point2>]) -> Result<Stands, Miss> {
        let p = self.p;
        let end = end_of(walk, onto).ok_or(Miss::Shape)?;
        let miss = match self.arc(end, s, onto, h, &self.floor) {
            Ok(e) => return Ok((e, walk.to_vec())),
            Err(m @ (Miss::Wall | Miss::Cross)) if p.trim => m,
            Err(m) => return Err(m),
        };
        let spec = s.arc.ok_or(Miss::Shape)?;
        let stands = |(at, dir): (Point2, Point2)| arc_at(at, dir, spec, onto, p.climb).is_some_and(|a| a.legal(p.legal).unwrap_or(false) && !self.crossing(&a.fan, onto) && !self.crossing(&a.hull, onto));
        // Along the last chord, else along the curve the chords stand for.
        let fits = |w: &[Point2]| [end_of(w, onto), curve_end(w, onto)].into_iter().flatten().find(|&e| stands(e));
        let cut_at = |c: f64| if c > 0.0 { shorter(walk, onto, c) } else { Some((walk.to_vec(), Vec::new())) };
        let Some(k) = (0..=(TRIM / TRIM_STEP).round() as usize).find(|&k| cut_at(k as f64 * TRIM_STEP).is_some_and(|(w, _)| fits(&w).is_some())) else {
            return Err(miss);
        };
        // No more than the arc needs: it then runs along the wall the pass
        // ran into, and the film it leaves there is the pass's own.
        let (mut lo, mut hi) = (k.saturating_sub(1) as f64 * TRIM_STEP, k as f64 * TRIM_STEP);
        for _ in 0..TRIM_HALVES {
            let mid = 0.5 * (lo + hi);
            if cut_at(mid).is_some_and(|(w, _)| fits(&w).is_some()) { hi = mid } else { lo = mid }
        }
        let (w, off) = cut_at(hi).ok_or(miss)?;
        let end = fits(&w).ok_or(miss)?;
        if off.is_empty() {
            return Ok((self.arc(end, s, onto, h, &self.floor)?, w));
        }
        // A lead-out reads the stock the shorter walk leaves.
        let cut = (!onto).then(|| {
            let mut floor = whole.clone();
            floor.walk(&w, p);
            floor
        });
        let e = self.arc(end, s, onto, h, cut.as_ref().unwrap_or(&self.floor))?;
        let fan = e.arc.as_ref().map_or_else(Vec::new, |a| a.fan.clone());
        let later = p.walks.get(self.own.0 + 1..).unwrap_or_default();
        let rest = done.iter().chain(later).map(Vec::as_slice).chain([&w[..], &fan[..]]);
        if covered(&off, rest, p.stock, p.r) { Ok((e, w)) } else { Err(miss) }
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

/// The most the pass turns at one vertex (cosine of 15 degrees) where its
/// chords stand for a curve.
const CURVE_COS: f64 = 0.9659;

/// [`end_of`] with the direction of the curve that the chords stand for:
/// a chord's own direction is the curve's at its middle, so at its end the
/// curve has turned on by its share of the turn at the vertex before. A
/// pass on a wall of a small radius is half a chord's turn off otherwise.
pub(super) fn curve_end(walk: &[Point2], onto: bool) -> Option<(Point2, Point2)> {
    let (a, b, c) = match (onto, walk) {
        (true, [c, b, a, ..]) | (false, [.., a, b, c]) => (*a, *b, *c),
        _ => return None,
    };
    let (u, v) = (unit(a, b)?, unit(b, c)?);
    let (cross, dot) = (u.x * v.y - u.y * v.x, u.x * v.x + u.y * v.y);
    let (l, m) = (dist(a, b), dist(b, c));
    if dot < CURVE_COS {
        return None;
    }
    let (sin, cos) = (cross.atan2(dot) * m / (l + m)).sin_cos();
    let d = Point2::new(v.x * cos - v.y * sin, v.x * sin + v.y * cos);
    // Seen from the end inwards a lead-in's walk runs the other way.
    Some((c, if onto { Point2::new(-d.x, -d.y) } else { d }))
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
