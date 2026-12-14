//! The lifted plan's exact stock (issue #1169): the capsules its cut
//! pieces sweep, kept as segments, so a rapid's landing is proved on
//! what the posted moves leave and not on the planner's cells
//! (`raster`), where a wall strip thinner than a cell stands unseen
//! between two rows of cell centers. A disc is covered when every point
//! of it lies within the cutter radius, less [`FIT`], of a segment
//! already cut: proved square by square (a quadtree over the disc; the
//! distance to a segment set is 1-Lipschitz, so a square whose center
//! is within the bound less its half-diagonal is covered whole), and
//! refused where the proof does not close at `swept_proof::MIN_SIDE` - never
//! sampled. Point-to-segment distance and the uniform grid broad phase
//! are textbook computational geometry (O'Rourke, "Computational
//! Geometry in C"; de Berg et al., "Computational Geometry", quadtrees).
//! Ours, no vendor material.

use std::collections::HashMap;

use crate::geo2d::{Point2, Region};
use crate::machining2d::arcs::{ARC_FIT_TOL, Seg, fit_arcs};
use crate::verify::LINK_SIDE_FILM;

use super::lift_split::seg_dist;
use super::swept_proof::Proof;

/// What the cut the verifier reads may stand off its planned chord
/// (mm): the adaptive arc fit (`arcs::ARC_FIT_TOL / 4`, 2.5 um) and the
/// chords the verifier flattens a posted arc to (its gouge tolerance,
/// 10 um, inside the arc); the output lattice (1e-6) is far under it.
pub(super) const FIT: f64 = 0.0125;

/// The same of a chord the arc fit posts as the line it is (`fit_arcs`): the
/// verifier reads it exactly. The fit's tolerance (a quarter of
/// `ARC_FIT_TOL`), for a line that is fitted after all in a longer walk, and
/// as much again, so that a link proved here is strictly inside V1 (mm).
const LINE_FIT: f64 = 0.5 * ARC_FIT_TOL;

/// The landing disc proved is the cutter's less this (mm): the gouge
/// tolerance every disc reading of the mill laws grants the rim
/// (`verify::rapids`, the footprint of radius `r - gouge_tol`).
pub(super) const EDGE: f64 = 0.01;

/// The segments cut so far by a cutter of radius `r`.
#[derive(Clone, Debug)]
pub(super) struct Swept {
    pub(super) r: f64,
    pub(super) segs: Vec<(Point2, Point2)>,
    /// Is the segment posted as a line?
    line: Vec<bool>,
    /// Segment indices by the `r`-sized buckets their boxes meet.
    grid: HashMap<(i64, i64), Vec<u32>>,
}

impl Swept {
    pub(super) fn new(r: f64) -> Self {
        Swept { r: if r.is_finite() && r > 0.0 { r } else { 0.0 }, segs: Vec::new(), line: Vec::new(), grid: HashMap::new() }
    }

    fn bucket(&self, v: f64) -> i64 {
        // Saturating: a float past the i64 range clamps (`as`).
        (v / self.r).floor() as i64
    }

    /// The walk `pts` was cut at the floor (one point: where it stood).
    pub(super) fn cut(&mut self, pts: &[Point2]) {
        if self.r <= 0.0 {
            return;
        }
        let one = pts.first().map(|&p| [p, p]);
        let pairs = pts.windows(2).map(|w| (w[0], w[1])).chain(one.iter().filter(|_| pts.len() == 1).map(|w| (w[0], w[1])));
        let lines = posted_lines(pts);
        for (k, (a, b)) in pairs.enumerate() {
            if !(a.x.is_finite() && a.y.is_finite() && b.x.is_finite() && b.y.is_finite()) {
                continue;
            }
            let Ok(id) = u32::try_from(self.segs.len()) else { return };
            let (x0, x1) = (self.bucket(a.x.min(b.x)), self.bucket(a.x.max(b.x)));
            let (y0, y1) = (self.bucket(a.y.min(b.y)), self.bucket(a.y.max(b.y)));
            // A chord across more buckets than any pocket holds is not
            // a cut this stock can index: left out (the proof then
            // refuses what only it would cover).
            if x1.saturating_sub(x0) > 4096 || y1.saturating_sub(y0) > 4096 {
                continue;
            }
            self.segs.push((a, b));
            self.line.push(lines.get(k).copied().unwrap_or(true));
            for ix in x0..=x1 {
                for iy in y0..=y1 {
                    self.grid.entry((ix, iy)).or_default().push(id);
                }
            }
        }
    }

    /// The distance from `q` to segment `i`; `link`: less what a line's cut
    /// reaches past an arc's ([`LINE_FIT`] against [`FIT`]).
    pub(super) fn to_seg(&self, q: Point2, i: usize, link: bool) -> f64 {
        let credit = if link && self.line.get(i) == Some(&true) { FIT - LINE_FIT } else { 0.0 };
        self.segs.get(i).map_or(f64::INFINITY, |s| seg_dist(q, s.0, s.1) - credit)
    }

    /// Is a cut segment within `lim` (at most `r - FIT`) of `q` by
    /// [`Self::to_seg`]? `hint`: the last segment that was, tried first.
    pub(super) fn near(&self, q: Point2, lim: f64, hint: &mut usize, link: bool) -> bool {
        let hit = |i: usize| self.to_seg(q, i, link) <= lim;
        if hit(*hint) {
            return true;
        }
        let (bx, by) = (self.bucket(q.x), self.bucket(q.y));
        (-1..=1).any(|dx| {
            (-1..=1).any(|dy| {
                self.grid
                    .get(&(bx.saturating_add(dx), by.saturating_add(dy)))
                    .and_then(|ids| ids.iter().map(|&i| i as usize).find(|&i| hit(i)))
                    .inspect(|&i| *hint = i)
                    .is_some()
            })
        })
    }

    /// Is the whole disc of radius `rad` at `c` cut already - every
    /// point of it within `r - FIT` of a cut segment? Proved, or `false`.
    pub(super) fn covers(&self, c: Point2, rad: f64) -> bool {
        self.proved(c, c, rad, None, false)
    }

    /// May a floor link run from `a` to `b`? Every point of its swept disc,
    /// less [`LINK_SIDE_FILM`], is cut already or off `stock`: the one
    /// definition of a clear link, the verifier's law V1 reads the same film.
    pub(super) fn link_clear(&self, a: Point2, b: Point2, stock: &Region) -> bool {
        self.proved(a, b, self.r - LINK_SIDE_FILM, Some(stock), true)
    }

    /// May a rapid come down at `c`? The disc a rapid is judged with
    /// ([`EDGE`] under the cutter's) is cut already or off `stock`.
    pub(super) fn column_clear(&self, c: Point2, stock: &Region) -> bool {
        self.proved(c, c, self.r - EDGE, Some(stock), false)
    }

    /// Is the whole square cell of side `h` about `c` cut already? Read off
    /// its centre, so `false` says only that it is not proved.
    pub(super) fn cell_cut(&self, c: Point2, h: f64, hint: &mut usize) -> bool {
        let lim = self.r - FIT - h * std::f64::consts::FRAC_1_SQRT_2;
        lim > 0.0 && self.near(c, lim, hint, true)
    }

    /// Is each point of the capsule of radius `rad` about `a -> b` within
    /// `r - FIT` of a cut segment, or off `stock` (`None`: all is stock)?
    /// `link`: lines are credited with their whole cut.
    fn proved(&self, a: Point2, b: Point2, rad: f64, stock: Option<&Region>, link: bool) -> bool {
        let lim = self.r - FIT;
        if !(a.x.is_finite() && a.y.is_finite() && b.x.is_finite() && b.y.is_finite() && rad.is_finite() && rad >= 0.0 && lim > 0.0) {
            return false;
        }
        Proof::new(self, (a, b, rad), lim, stock, link).holds()
    }

    /// The segments in the buckets within `reach` of `q`, each once.
    pub(super) fn about(&self, q: Point2, reach: f64) -> Vec<u32> {
        let (x0, x1) = (self.bucket(q.x - reach), self.bucket(q.x + reach));
        let (y0, y1) = (self.bucket(q.y - reach), self.bucket(q.y + reach));
        let mut v: Vec<u32> = (x0..=x1).flat_map(|x| (y0..=y1).map(move |y| (x, y))).filter_map(|k| self.grid.get(&k)).flatten().copied().collect();
        v.sort_unstable();
        v.dedup();
        v
    }
}

/// Per chord of the walk `pts`: does the arc fit of a posted level (a
/// quarter of `ARC_FIT_TOL`) leave it the line it is?
fn posted_lines(pts: &[Point2]) -> Vec<bool> {
    let mut out = Vec::with_capacity(pts.len());
    for seg in fit_arcs(pts, 0.25 * ARC_FIT_TOL) {
        match seg {
            Seg::Line(to) => out.extend(to.iter().map(|_| true)),
            Seg::Arc { to, .. } => {
                out.push(false);
                while pts.get(out.len()).is_some_and(|&p| p != to) {
                    out.push(false);
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::super::lift_link::{LinkLaw, Return};
    use super::super::lift_split::Piece;
    use super::super::raster::Raster;
    use super::*;
    use crate::geo2d::{Loop, Region};

    fn p(x: f64, y: f64) -> Point2 {
        Point2::new(x, y)
    }

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
        let Ok(l) = Loop::new(vec![p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]) else { panic!("loop") };
        let Ok(r) = Region::new(vec![l]) else { panic!("region") };
        r
    }

    #[test]
    fn a_disc_is_covered_on_the_cut_and_not_a_hair_past_it() {
        let mut s = Swept::new(5.0);
        assert!(!s.covers(p(10.0, 7.0), 4.99), "nothing cut: nothing covered");
        s.cut(&[p(10.0, 7.0), p(50.0, 7.0)]);
        // A disc inside the cut's capsule less `FIT` is covered ...
        assert!(s.covers(p(30.0, 7.0), 5.0 - 0.02));
        assert!(s.covers(p(30.0, 7.004), 5.0 - 0.02));
        // ... the footprint on the cut's own path is not, by that cut
        // alone (the verifier reads an arc's chords up to `FIT` inside),
        // and off the path its far rim stands on uncut stock.
        assert!(!s.covers(p(30.0, 7.0), 5.0 - EDGE));
        assert!(!s.covers(p(30.0, 7.04), 5.0 - EDGE));
        // A second pass takes the strip: covered between the two.
        s.cut(&[p(50.0, 7.075), p(10.0, 7.075)]);
        assert!(s.covers(p(30.0, 7.04), 5.0 - EDGE));
        assert!(!s.covers(p(30.0, 7.2), 5.0 - EDGE));
        // Off the pass's end: the disc reaches past the end cap.
        assert!(!s.covers(p(9.0, 7.04), 5.0 - EDGE));
        assert!(!s.covers(p(f64::NAN, 7.0), 4.0) && !s.covers(p(30.0, 7.0), f64::INFINITY));
    }

    /// Issue #1169, the narrow slot's landing: a 14 mm slot cleared by a
    /// D10 up to y = 8.96, the lap at y = 9.0 still owed a 0.04 mm strip
    /// along the wall - thinner than the planner's 0.083 mm cell and
    /// between two rows of cell centers, so the cells read a landing
    /// over it as clear (the slot of
    /// `adaptive_hsm::hsm_report_full_resolution` stood 0.075 mm). The
    /// return over the retract plane rapids down to its lift on the
    /// piece's lead (y = 8.98, the strip under its rim): refused on the
    /// swept stock, allowed once the lap has taken the strip.
    #[test]
    fn a_rapid_landing_on_a_sub_cell_wall_strip_is_refused() {
        let reach = rect(0.0, 0.0, 60.0, 14.0);
        let center = rect(5.0, 5.0, 55.0, 9.0);
        let (r, h) = (5.0, 10.0 / 120.0);
        let Ok(mut ras) = Raster::from_region(&reach, h, r) else { panic!("raster") };
        let rim = crate::quality::rim_for(10.0, ras.h);
        let cut = [p(5.0, 5.0), p(55.0, 5.0), p(55.0, 8.96), p(5.0, 8.96)];
        ras.walk(&cut, r, rim, 0.5);
        let mut swept = Swept::new(r);
        swept.cut(&cut);
        let lead: Vec<Point2> = (0..=10).map(|k| p(20.0 - 0.3 * k as f64, 8.98)).collect();
        let piece = Piece { pts: vec![p(17.0, 8.98), p(6.0, 8.98)], lead, tail: Vec::new(), fine: None };
        let land = p(17.9, 8.98);
        // The planner's cells read the landing as clear (the gap) ...
        assert!(ras.stock_clear(land, rim + ras.h), "the fixture no longer hides the strip from the cells");
        // ... the swept stock does not, and the return is refused.
        assert!(!swept.covers(land, r - EDGE));
        let bite = crate::load::deg_at_rim(0.005, 10.0, rim);
        let law = |swept| LinkLaw { ras: &ras, center: &center, links: &[], swept, stock: None, r, rim, step: 0.5, bite, orbit: (p(0.0, 0.0), 0.0), lift: super::super::lift::MICROLIFT, reach: 0.0 };
        assert_eq!(law(&swept).high(&piece), None, "a rapid onto the wall strip");
        // The strip cut (the lap at y = 9 walked): the same return stands.
        let mut after = swept.clone();
        after.cut(&[p(55.0, 9.0), p(5.0, 9.0)]);
        let Some(high) = law(&after).high(&piece) else { panic!("the landing on cut stock") };
        assert!(high.high && after.covers(high.down[0], r - EDGE));
        let mut b = crate::cl::PathBuilder::new(crate::geometry::Point3::new(30.0, 8.96, 0.0));
        crate::machining2d::microlift::link_at(&mut b, &high, 0.0, 5.0, 500.0);
        let path = b.finish();
        assert!(crate::approach::refusal(&path).is_none(), "a planner-proved high return remains allowed");
        assert!(path.moves.iter().any(|m| m.kind == crate::cl::MoveKind::Rapid && m.to.z == high.lift));
        // The hop's landing takes a lead point the pieces swept before
        // one only the cells read clear; with none proved, the cells'.
        let landing = super::super::lift_link::landing;
        assert_eq!(landing(&ras, &swept, &piece, (r, rim)), piece.pts[0], "no point proved: the cells' choice");
        let mut bent = piece.clone();
        bent.lead.insert(0, p(20.0, 8.9));
        assert_eq!(landing(&ras, &swept, &bent, (r, rim)), p(20.0, 8.9), "the swept point of the lead");
        assert_eq!(landing(&ras, &after, &bent, (r, rim)), piece.pts[0], "the strip cut: the piece's own start");
    }

    #[test]
    fn a_crossing_low_return_cannot_rapid_onto_an_uncleared_wall_strip() {
        use crate::cl::{MoveKind, PathBuilder};
        use crate::geometry::Point3;
        use crate::machining2d::microlift::{link_at, profile};

        let reach = rect(0.0, 0.0, 60.0, 14.0);
        let center = rect(5.0, 5.0, 55.0, 9.0);
        let r = 5.0;
        let Ok(mut ras) = Raster::from_region(&reach, 10.0 / 120.0, r) else { panic!("raster") };
        let rim = crate::quality::rim_for(10.0, ras.h);
        let cut = [p(5.0, 5.0), p(55.0, 5.0), p(55.0, 8.96), p(5.0, 8.96)];
        ras.walk(&cut, r, rim, 0.5);
        let mut swept = Swept::new(r);
        swept.cut(&cut);
        let piece = Piece {
            pts: vec![p(17.0, 8.98), p(6.0, 8.98)],
            lead: (0..=10).map(|k| p(20.0 - 0.3 * k as f64, 8.98)).collect(),
            tail: Vec::new(),
            fine: None,
        };
        let law = LinkLaw {
            ras: &ras,
            center: &center,
            links: &[],
            swept: &swept,
            stock: None, r,
            rim,
            step: 0.5,
            bite: crate::load::deg_at_rim(0.005, 10.0, rim),
            orbit: (p(0.0, 0.0), 0.0),
            lift: super::super::lift::MICROLIFT, reach: 0.0,
        };
        let at = p(30.0, 8.96);
        let Some(ret) = law.find(at, &[at, p(28.0, 8.96)], &piece, None) else { panic!("a legal low return") };
        assert!(!ret.high && law.legal(at, &ret));
        assert_eq!(law.high(&piece), None, "the high return has no proved rapid landing");
        let high = Return { high: true, ..ret.clone() };
        let land = profile(at, &high)[0].0;
        let stock = p(land.x, 13.965);
        assert!((stock.x - land.x).hypot(stock.y - land.y) < r - EDGE);
        assert!(cut.windows(2).all(|w| super::super::lift_split::seg_dist(stock, w[0], w[1]) > r));

        let mut b = PathBuilder::new(Point3::new(29.0, 8.7, 0.1));
        b.push(MoveKind::Feed, Point3::new(29.0, 9.0, 0.5), Some(500.0));
        b.push(MoveKind::Rapid, Point3::new(cut[0].x, cut[0].y, 5.0), None);
        b.push(MoveKind::Plunge, Point3::new(cut[0].x, cut[0].y, 0.0), Some(150.0));
        for q in cut.iter().skip(1).chain(std::iter::once(&at)) {
            b.push(MoveKind::Feed, Point3::new(q.x, q.y, 0.0), Some(500.0));
        }
        let low = profile(at, &ret);
        let mut probe = PathBuilder::new(b.at());
        for &(q, z) in low.iter().skip(1) {
            probe.push(MoveKind::Feed, Point3::new(q.x, q.y, z), Some(500.0));
        }
        assert!(crate::machining2d::arc_cross::moves_cross_prior(probe.moves(), b.moves()), "the low climb crosses an earlier feed");
        let before = b.moves_len();
        link_at(&mut b, &ret, 0.0, 5.0, 500.0);
        let path = b.finish();
        assert!(crate::approach::refusal(&path).is_some_and(|why| why.starts_with(crate::approach::MICROLIFT_REFUSAL)));
        assert_eq!(path.moves.len(), before, "an unproved crossing fallback emits no rapid landing or plunge");
    }
}
