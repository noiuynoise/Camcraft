//! The microlift plan's returns (M11.4 C round 4, `lift`): which down
//! ramps a piece offers, and the law a return must pass - its traverse
//! legs inside the center area with their disc over no stock and no
//! wall, its descent reading no stock, no leg near the entry orbit, and
//! no leg crossing an earlier return the way the verifier's crossing
//! law reads it (two legs on one plane, or across a shared height
//! range: O'Rourke's orientation test). Ours, no vendor material.

use crate::geo2d::{Point2, Region};

use super::front::dist;
use super::lift_split::{Piece, seg_dist};
use super::lift_swept::{EDGE, Swept};
use super::raster::Raster;
use super::route::{ZERO_LEG, clearance, route};
use crate::machining2d::slots::chord_clears;

/// The XY run of a return's ramp down (mm) from the least lift
/// `lift`: `microlift`'s run per rise times it.
pub(super) fn ramp_run(lift: f64) -> f64 {
    3.0 * lift
}

/// The down ramp's runs tried along the lead, as multiples of
/// [`ramp_run`] (the traverse then lands elsewhere and may miss a return
/// the first would cross).
const RAMP_RUNS: [f64; 5] = [1.0, 0.6, 1.5, 2.2, 3.0];

/// The lifts a return's traverse is tried at (mm), in order: two
/// traverses cross only on one plane (the verifier's law), so a return
/// crossing another at the first lift crosses over it at the next.
pub(super) fn lifts(lift: f64) -> [f64; 5] {
    [lift, 2.0 * lift, 3.0 * lift, 4.0 * lift, crate::adaptive_tune::LIFT_RUNGS * lift]
}

/// A return's swept disc may graze standing stock by this much (mm,
/// the measuring law's in-cut width: half a percent of a D10) - above
/// the floor, never a cut.
pub(super) const GRAZE: f64 = 0.05;

/// A return keeps this far off the entry helix's circle (mm).
const ORBIT_GAP: f64 = 0.05;

/// A microlift return: the XY polyline it climbs along from where the
/// last piece ended (that piece's own air tail; empty: straight up), the
/// traverse's via points (none: the straight chord) and the polyline it
/// descends along, ending on its pass's first point (one point: down the
/// traverse's own last run).
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Return {
    /// Height of the traverse over the floor (mm): one of [`lifts`].
    pub lift: f64,
    /// Taken over the retract plane instead (`high`): up and across in
    /// rapid, down in rapid onto `down`'s first point at the lift (its
    /// column holds no stock), then down `down` at feed - for a piece no
    /// lifted traverse reaches.
    pub high: bool,
    pub up: Vec<Point2>,
    pub via: Vec<Point2>,
    pub down: Vec<Point2>,
}

/// A return's legs: XY ends and their heights over the plane.
pub(super) type Leg = (Point2, Point2, f64, f64);

/// What a return is proved against.
pub(super) struct LinkLaw<'a> {
    pub ras: &'a Raster,
    pub center: &'a Region,
    pub links: &'a [Vec<Leg>],
    /// The stock the pieces cut so far swept, exactly (issue #1169).
    pub swept: &'a Swept,
    /// The stock the zone plan cuts: each leg of a return is then proved
    /// clear on `swept` exactly (`Swept::link_clear`), not on the cells
    /// alone, which miss a film thinner than one. `None`: the closed plan,
    /// whose stock ends on its walls.
    pub stock: Option<&'a Region>,
    pub r: f64,
    pub rim: f64,
    pub step: f64,
    pub bite: f64,
    pub orbit: (Point2, f64),
    /// The least lift of a return (mm): the first of [`lifts`].
    pub lift: f64,
    /// The longest return low over the floor (mm, in XY); 0 is no limit.
    pub reach: f64,
}

/// A piece's down ramps, in the order they are tried: down the last
/// [`RAMP_RUNS`] multiples of [`ramp_run`] of its air lead (the spiral's
/// own path onto it; where the lead is that long), then down the chord.
pub(super) fn ramps_of(p: &Piece, lift: f64) -> Vec<Vec<Point2>> {
    let mut out: Vec<Vec<Point2>> = Vec::new();
    for f in RAMP_RUNS {
        let want = f * ramp_run(lift);
        let mut acc = 0.0;
        let mut k = p.lead.len().saturating_sub(1);
        while k > 0 && acc < want {
            acc += dist(p.lead[k - 1], p.lead[k]);
            k -= 1;
        }
        if p.lead.len() >= 2 && acc >= want && out.last().is_none_or(|r| r.len() != p.lead.len() - k) {
            out.push(p.lead[k..].to_vec());
        }
    }
    out.push(vec![p.pts[0]]);
    out
}

/// The legs of the return from `a`, as `microlift` posts it.
pub(super) fn legs(a: Point2, ret: &Return) -> Vec<Leg> {
    let p = crate::machining2d::microlift::profile(a, ret);
    p.windows(2).map(|w| (w[0].0, w[1].0, w[0].1, w[1].1)).collect()
}

/// The first [`ramp_run`] of `tail` past its first point (all of it
/// when shorter): the climb a return takes along a piece's air tail.
fn climb_of(tail: &[Point2], lift: f64) -> Vec<Point2> {
    let mut out = Vec::new();
    let mut acc = 0.0;
    for w in tail.windows(2) {
        if acc >= ramp_run(lift) {
            break;
        }
        acc += dist(w[0], w[1]);
        out.push(w[1]);
    }
    out
}

impl LinkLaw<'_> {
    /// May a traverse leg run from `a` to `b`? Inside the center area,
    /// off the orbit, its disc on no wall and on no stock but a graze of
    /// [`GRAZE`] (lifted over the floor: it never cuts).
    fn leg_ok(&self, a: Point2, b: Point2) -> bool {
        dist(a, b) < ZERO_LEG || (chord_clears(self.center, a, b) && self.off_orbit(a, b) && self.ras.capsule_clear(a, b, self.r - GRAZE) && self.exact(a, b))
    }

    /// [`Swept::link_clear`] where the stock is known.
    fn exact(&self, a: Point2, b: Point2) -> bool {
        self.stock.is_none_or(|s| self.swept.link_clear(a, b, s))
    }

    /// The clearance a routed return's cells keep: with the exact proof the
    /// proved disc's, so the route does not hug stock its legs must clear.
    fn route_rad(&self) -> f64 {
        self.r - if self.stock.is_some() { crate::verify::LINK_SIDE_FILM } else { GRAZE }
    }

    /// May a descent down the chord plunge onto `t`? Its whole rim reads
    /// no stock (the hop's landing law, `landing`).
    fn plunge_clear(&self, t: Point2) -> bool {
        self.ras.stock_clear(t, self.rim + self.ras.h)
    }

    pub(super) fn off_orbit(&self, a: Point2, b: Point2) -> bool {
        self.orbit.1 <= 1e-6 || seg_dist(self.orbit.0, a, b) > self.orbit.1 + ORBIT_GAP
    }

    /// Is the return from `a` legal? Its climb and its descent along a
    /// lead ride the spiral's own air (the spiral crosses nothing); the
    /// traverse between them is proved leg by leg.
    #[cfg(test)]
    pub(super) fn legal(&self, a: Point2, ret: &Return) -> bool {
        let lg = legs(a, ret);
        self.legal_xy(a, ret) && !crosses_itself(&lg) && !crosses_any(&lg, self.links)
    }

    /// Is the low return no longer than the operation lets one stay down?
    fn within(&self, a: Point2, ret: &Return) -> bool {
        self.reach <= 0.0 || legs(a, ret).iter().map(|l| dist(l.0, l.1)).sum::<f64>() <= self.reach + 1e-9
    }

    /// [`Self::legal`] but for the crossing law: everything the lift
    /// height does not change.
    fn legal_xy(&self, a: Point2, ret: &Return) -> bool {
        let Some(&t) = ret.down.first() else { return false };
        let lg = legs(a, ret);
        let (climb, lead) = (ret.up.len(), ret.down.len().saturating_sub(1));
        let traverse = &lg[climb.min(lg.len())..lg.len().saturating_sub(lead).max(climb.min(lg.len()))];
        let down: Vec<Point2> = if lead > 0 { ret.down.clone() } else { lg.last().map_or(vec![t], |l| vec![l.0, l.1]) };
        // A descent down the chord ends in a plunge onto the piece's
        // first point: the whole rim there must read nothing (the hop's
        // landing law, `landing`), not only the half facing the traverse.
        let plunge_clear = lead > 0 || self.plunge_clear(t);
        plunge_clear
            && lg.iter().all(|l| self.off_orbit(l.0, l.1))
            && self.ras.peek(&down, self.rim, self.step) <= self.bite
            && traverse.iter().all(|l| self.leg_ok(l.0, l.1))
            && lg[..climb.min(lg.len())].iter().chain(&lg[lg.len().saturating_sub(lead)..]).all(|l| self.exact(l.0, l.1))
    }

    /// The first legal return from `a` (where a piece with air `tail`
    /// ended) onto piece `p` - climbing along the tail, else straight up;
    /// down one of its ramps; straight across, or - `routed` - through
    /// the cleared area; at the lowest lift no earlier return crosses.
    pub(super) fn find(&self, a: Point2, tail: &[Point2], p: &Piece, routed: Option<&[f64]>) -> Option<Return> {
        let climb = climb_of(tail, self.lift);
        let climbs: Vec<Vec<Point2>> = if climb.is_empty() { vec![climb] } else { vec![climb, Vec::new()] };
        for up in &climbs {
            for down in ramps_of(p, self.lift) {
                // A descent down the chord plunges onto the piece's first
                // point whatever the traverse: where `legal_xy` refuses
                // that plunge, no route is searched for (bug 3, #6102).
                if down.len() == 1 && !self.plunge_clear(down[0]) {
                    continue;
                }
                // The route (when asked) is the same at every lift.
                let from = up.last().copied().unwrap_or(a);
                // Every leg's capsule holds its end discs.
                if !self.exact(from, from) || !self.exact(down[0], down[0]) {
                    continue;
                }
                let via = match routed {
                    Some(clear) => {
                        match route(self.ras, clear, from, down[0], (self.route_rad(), self.orbit, ORBIT_GAP), &|u, v| self.leg_ok(u, v)) {
                            Some(via) => via,
                            None => continue,
                        }
                    }
                    None => Vec::new(),
                };
                let mut ret = Return { lift: self.lift, high: false, up: up.clone(), via, down };
                if !self.within(a, &ret) || !self.legal_xy(a, &ret) {
                    continue;
                }
                for lift in lifts(self.lift) {
                    ret.lift = lift;
                    let lg = legs(a, &ret);
                    if !crosses_itself(&lg) && !crosses_any(&lg, self.links) {
                        return Some(ret);
                    }
                }
            }
        }
        None
    }
}

impl LinkLaw<'_> {
    /// The return over the retract plane onto `p`: down the shortest end
    /// of its lead at least [`ramp_run`] long whose first point's disc
    /// holds no stock (the rapid's column), the descent reading air and
    /// crossing no earlier return's legs. The column is proved twice:
    /// on the planner's cells and on the swept stock (`lift_swept`,
    /// issue #1169) - a rapid lands only where the pieces cut so far
    /// swept the whole footprint, so a wall strip thinner than a cell
    /// is never rapided onto.
    pub(super) fn high(&self, p: &Piece) -> Option<Return> {
        let n = p.lead.len();
        let mut run = 0.0;
        for k in (0..n.saturating_sub(1)).rev() {
            run += dist(p.lead[k], p.lead[k + 1]);
            if run < ramp_run(self.lift) || !self.ras.stock_clear(p.lead[k], self.r) || !self.swept.covers(p.lead[k], self.r - EDGE) {
                continue;
            }
            let ret = Return { lift: self.lift, high: true, up: Vec::new(), via: Vec::new(), down: p.lead[k..].to_vec() };
            let lg = legs(p.lead[k], &ret);
            let ok = lg.iter().all(|l| self.off_orbit(l.0, l.1) && self.exact(l.0, l.1))
                && self.ras.peek(&ret.down, self.rim, self.step) <= self.bite
                && !crosses_any(&lg, self.links);
            return ok.then_some(ret);
        }
        None
    }

    /// Round 6: a late piece - reached in the walk's own order after
    /// [`Self::high`] refused it - has its lead re-read on the stock as it
    /// stands NOW (the re-ordered stock, not the spiral's, where a lead
    /// the spiral read as air may graze over the bite). Where the lead's
    /// END grazes, the graze joins the piece's cut (`extend`: walked at
    /// the floor like the spiral's own air, read like any cut) and the
    /// lead is trimmed to the air before it, so a return lands on air
    /// only - graze run by graze run, from the lead's end back, until a
    /// return (straight, else over the retract plane) reads legal.
    /// `None` leaves the ladder's hop; a lead grazing from its first point
    /// is left whole: the cut runs forward from the piece, so a graze
    /// AHEAD of the only air cannot join it (the island's corner pieces,
    /// RECOMMENDED "M11.4 C round 6": their 22 mm leads graze 20 deg to
    /// the last 3 mm, which hold stock inside the tool disc).
    pub(super) fn late(&self, at: Point2, tail: &[Point2], p: &mut Piece) -> Option<Return> {
        let marks = self.ras.clone().walk_marks(&p.lead, (self.r, self.rim, self.step));
        let mut g = marks.len();
        while let Some(end) = marks[..g].iter().rposition(|&m| m > self.bite) {
            // The graze run `end` closes starts after the last air mark.
            let j = marks[..end].iter().rposition(|&m| m <= self.bite).map_or(0, |k| k + 1);
            if j == 0 {
                return None;
            }
            let &st = p.lead.get(j)?;
            extend(p, st);
            p.lead.truncate(j + 1);
            if let Some(r) = self.find(at, tail, p, None).or_else(|| self.high(p)) {
                return Some(r);
            }
            g = j;
        }
        None
    }
}

/// How near the first stock a cell centre may stand and the cell still hold
/// some of it, in grid cells: half of each cell's diagonal, and a spare.
const NEAR_STOCK: f64 = 2.0;

/// The cells at most a cell off the stock and the walls of `ras`, the stock
/// before the first pass: the others are air whatever is cut.
pub(super) fn solid_cells(ras: &Raster) -> Vec<bool> {
    free_map(ras).iter().map(|&d| d < NEAR_STOCK * NEAR_STOCK).collect()
}

/// [`free_map`] of `ras` less each `solid` cell not proved cut whole: a film
/// between two rows of cell centres stands unseen on the plain map, so its
/// route runs through it and the exact proof of its legs refuses it.
pub(super) fn proved_map(mut ras: Raster, swept: &Swept, solid: &[bool]) -> Vec<f64> {
    let (h, hint) = (ras.h, std::cell::Cell::new(0));
    ras.shut(|i, c| {
        let mut at = hint.get();
        let cut = !solid.get(i).copied().unwrap_or(true) || swept.cell_cut(c, h, &mut at);
        hint.set(at);
        !cut
    });
    free_map(&ras)
}

/// The free-space map a routed return is planned on.
pub(super) fn free_map(ras: &Raster) -> Vec<f64> {
    clearance(ras)
}

/// Does the return cross itself (the law of [`crosses_any`])? A climb
/// along the tail, back over it and down a lead on the same wall does, by
/// the rounding of their ends. Consecutive legs share a vertex.
pub(super) fn crosses_itself(p: &[Leg]) -> bool {
    p.iter().enumerate().any(|(k, u)| p.iter().skip(k + 2).any(|v| legs_cross(u, v)))
}

/// Do two legs cross: a proper XY crossing on one plane, or across a
/// shared height range?
fn legs_cross(u: &Leg, v: &Leg) -> bool {
    let z_hit = if u.2 == u.3 && v.2 == v.3 {
        u.2 == v.2
    } else {
        u.2.max(u.3).min(v.2.max(v.3)) - u.2.min(u.3).max(v.2.min(v.3)) > 0.0
    };
    z_hit && super::guard::proper(u.0, u.1, v.0, v.1)
}

/// Does any leg of `p` cross a leg of `links` by the verifier's law (a
/// proper XY crossing on one plane, or across a shared height range)?
pub(super) fn crosses_any(p: &[Leg], links: &[Vec<Leg>]) -> bool {
    let bx = |q: &[Leg]| {
        q.iter().fold((f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY), |b, v| {
            (b.0.min(v.0.x).min(v.1.x), b.1.min(v.0.y).min(v.1.y), b.2.max(v.0.x).max(v.1.x), b.3.max(v.0.y).max(v.1.y))
        })
    };
    let a = bx(p);
    links.iter().any(|l| {
        let b = bx(l);
        a.0 <= b.2
            && b.0 <= a.2
            && a.1 <= b.3
            && b.1 <= a.3
            && p.iter().any(|u| l.iter().any(|v| legs_cross(u, v)))
    })
}

/// Where a hop lands on `p`: its first point, or - when stock stands
/// within the rim there (a plunge onto it would bite) - the nearest
/// point of its lead with the rim clear of stock. A point whose whole
/// footprint the pieces cut so far swept (`lift_swept`, issue #1169) is
/// taken before one only the planner's cells read clear: the cells miss
/// a wall strip thinner than one. The hop comes down at plunge feed
/// from over the stock (`ladder_links::pass_link`), never in rapid, so
/// where no point is proved the cells' choice stands - a descent the
/// reader counts, not a rapid into stock.
pub(super) fn landing(ras: &Raster, swept: &Swept, p: &Piece, (r, rim): (f64, f64)) -> Point2 {
    let rad = rim + ras.h;
    let first = p.pts[0];
    let spots = || std::iter::once(first).chain(p.lead.iter().rev().copied()).filter(|&q| ras.stock_clear(q, rad));
    spots().find(|&q| swept.covers(q, r - EDGE)).or_else(|| spots().next()).unwrap_or(first)
}

/// Start `p` at `st` (a point of its lead): the lead from there on is
/// walked first (its fine chords too).
pub(super) fn extend(p: &mut Piece, st: Point2) {
    if dist(st, p.pts[0]) <= 1e-12 {
        return;
    }
    let Some(k) = p.lead.iter().position(|&q| dist(q, st) <= 1e-12) else { return };
    let grow = |pts: &[Point2]| {
        let mut out: Vec<Point2> = p.lead[k..].to_vec();
        out.extend(pts.iter().skip(1).copied());
        out.dedup_by(|a, b| dist(*a, *b) <= 1e-9);
        out
    };
    let fine = p.fine.as_deref().map(grow);
    p.pts = grow(&p.pts);
    p.fine = fine;
}
