//! Issue #1950: the air-side stock ring plan (`air_rings`) never posts
//! a pass that crosses an earlier one. A lead-in that starts one load
//! width back stands on the last front's path, and a run that meets the
//! part wall cuts across the wall laps; each such chord is dropped and
//! the pass goes on as a new piece past it. The test is the plan's own
//! crossing law (`guard::crosses`, the verifier's law (a)), not a
//! weaker one; segments bucketed on a uniform grid. Ours.

use std::collections::HashMap;

use crate::geo2d::Point2;

use super::guard::crosses;

/// Grid cell edge (mm).
const CELL: f64 = 2.0;

/// The chords of the passes kept so far (each with the pass it is of),
/// bucketed by cell.
#[derive(Default)]
pub(super) struct Kept {
    segs: Vec<(Point2, Point2, usize)>,
    cells: HashMap<(i64, i64), Vec<usize>>,
}

/// A kept chord end this near (mm) a chord's interior is taken as its
/// vertex (`snapped`): ten offset roundings, a hundredth of a micron.
const SNAP: f64 = 1e-5;

/// A chord spanning more cells than this on an axis is not bucketed: it
/// reads as a crossing (`split` drops it), never as clear.
const MAX_SPAN: i64 = 4096;

/// The cells chord `ab` spans, or `None` (non-finite or too long).
fn cell_range(a: Point2, b: Point2) -> Option<(i64, i64, i64, i64)> {
    let f = |v: f64| {
        let c = (v / CELL).floor();
        (c.is_finite() && c.abs() < 1e12).then_some(c as i64)
    };
    let (x0, y0, x1, y1) = (f(a.x.min(b.x))?, f(a.y.min(b.y))?, f(a.x.max(b.x))?, f(a.y.max(b.y))?);
    (x1 - x0 <= MAX_SPAN && y1 - y0 <= MAX_SPAN).then_some((x0, y0, x1, y1))
}

impl Kept {
    /// Does chord `ab` cross a kept chord? A non-finite chord always does.
    fn hits(&self, a: Point2, b: Point2) -> bool {
        self.hits_but(a, b, None)
    }

    /// Does chord `ab` cross a kept chord of a pass other than `own`
    /// (`None`: of any pass)?
    fn hits_but(&self, a: Point2, b: Point2, own: Option<usize>) -> bool {
        self.hits_of(a, b, &|w| Some(w) != own)
    }

    /// Does chord `ab` cross a kept chord of a pass `of` names?
    fn hits_of(&self, a: Point2, b: Point2, of: &dyn Fn(usize) -> bool) -> bool {
        let Some((x0, y0, x1, y1)) = cell_range(a, b) else { return true };
        for cx in x0..=x1 {
            for cy in y0..=y1 {
                let Some(ids) = self.cells.get(&(cx, cy)) else { continue };
                if ids.iter().filter_map(|&i| self.segs.get(i)).any(|&(c, d, w)| of(w) && crosses(a, b, c, d)) {
                    return true;
                }
            }
        }
        false
    }

    /// Keep the chords of `pass`.
    pub(super) fn add(&mut self, pass: &[Point2]) {
        self.add_as(pass, usize::MAX);
    }

    /// Keep the chords of `pass` as pass `own`'s.
    pub(super) fn add_as(&mut self, pass: &[Point2], own: usize) {
        for s in pass.windows(2) {
            let Some((x0, y0, x1, y1)) = cell_range(s[0], s[1]) else { continue };
            let id = self.segs.len();
            self.segs.push((s[0], s[1], own));
            for cx in x0..=x1 {
                for cy in y0..=y1 {
                    self.cells.entry((cx, cy)).or_default().push(id);
                }
            }
        }
    }

    /// Does a chord of `pass` cross a kept chord of a pass other than
    /// `own`? A join that grows a pass by its lead is kept only if not.
    pub(super) fn crosses_but(&self, pass: &[Point2], own: usize) -> bool {
        pass.windows(2).any(|s| cell_range(s[0], s[1]).is_none() || self.hits_but(s[0], s[1], Some(own)))
    }

    /// Does a chord of `pass` cross a kept chord of a pass `of` names?
    pub(super) fn crosses_of(&self, pass: &[Point2], of: &dyn Fn(usize) -> bool) -> bool {
        pass.windows(2).any(|s| self.hits_of(s[0], s[1], of))
    }

    /// Does a chord of `pass` cross a kept chord of any pass?
    pub(super) fn crosses_any(&self, pass: &[Point2]) -> bool {
        pass.windows(2).any(|s| self.hits(s[0], s[1]))
    }

    /// `pass` with each kept chord end that stands within [`SNAP`] of
    /// one of its chords' interior made a vertex of it: a walk riding
    /// the same wall as a kept one, past the point where that one left
    /// it (an offset junction, a rounding off the wall's chord), shares
    /// that vertex rather than passing it a rounding to one side.
    pub(super) fn snapped(&self, pass: &[Point2]) -> Vec<Point2> {
        // A vertex a rounding off a kept one is that one.
        let pass: Vec<Point2> = pass.iter().map(|&p| self.vertex_near(p).unwrap_or(p)).collect();
        let mut out: Vec<Point2> = Vec::with_capacity(pass.len());
        for s in pass.windows(2) {
            out.push(s[0]);
            let (a, b) = (s[0], s[1]);
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let l2 = dx * dx + dy * dy;
            let Some((x0, y0, x1, y1)) = cell_range(a, b).filter(|_| l2 > 0.0) else { continue };
            let mut on: Vec<(f64, Point2)> = Vec::new();
            for cx in x0..=x1 {
                for cy in y0..=y1 {
                    let Some(ids) = self.cells.get(&(cx, cy)) else { continue };
                    for &(c, d, _) in ids.iter().filter_map(|&i| self.segs.get(i)) {
                        for p in [c, d] {
                            let t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / l2;
                            let off = ((p.x - a.x) * dy - (p.y - a.y) * dx).abs() / l2.sqrt();
                            let near = |q: Point2| (p.x - q.x).hypot(p.y - q.y) <= SNAP;
                            if t > 0.0 && t < 1.0 && off <= SNAP && !near(a) && !near(b) {
                                on.push((t, p));
                            }
                        }
                    }
                }
            }
            on.sort_by(|x, y| x.0.total_cmp(&y.0));
            on.dedup_by(|x, y| x.1.x == y.1.x && x.1.y == y.1.y);
            out.extend(on.into_iter().map(|(_, p)| p));
        }
        out.extend(pass.last().copied());
        out.dedup_by(|a, b| a.x == b.x && a.y == b.y);
        out
    }

    /// The kept chord end nearest `p` within [`SNAP`], if any.
    fn vertex_near(&self, p: Point2) -> Option<Point2> {
        let (x0, y0, x1, y1) = cell_range(Point2::new(p.x - SNAP, p.y - SNAP), Point2::new(p.x + SNAP, p.y + SNAP))?;
        let mut best: Option<(f64, Point2)> = None;
        for cx in x0..=x1 {
            for cy in y0..=y1 {
                let Some(ids) = self.cells.get(&(cx, cy)) else { continue };
                for &(c, d, _) in ids.iter().filter_map(|&i| self.segs.get(i)) {
                    for q in [c, d] {
                        let e = (p.x - q.x).hypot(p.y - q.y);
                        if e <= SNAP && best.is_none_or(|b| e < b.0) {
                            best = Some((e, q));
                        }
                    }
                }
            }
        }
        best.map(|b| b.1)
    }

    /// The runs of `pass` (first and last point index, one chord at
    /// least) whose chords cross no kept chord nor an earlier chord of
    /// `pass` itself: each crossing chord is dropped (#5568's zone plan).
    pub(super) fn runs(&self, pass: &[Point2]) -> Vec<(usize, usize)> {
        let mut own = Kept::default();
        let mut out = Vec::new();
        let mut start: Option<usize> = None;
        for (i, s) in pass.windows(2).enumerate() {
            if self.hits(s[0], s[1]) || own.hits(s[0], s[1]) {
                if let Some(a) = start.take() {
                    out.push((a, i));
                }
                continue;
            }
            start.get_or_insert(i);
            own.add(s);
        }
        if let Some(a) = start
            && pass.len() > a + 1
        {
            out.push((a, pass.len() - 1));
        }
        out
    }

    /// `pass` cut into the pieces whose chords cross no kept chord: each
    /// crossing chord is dropped, a piece of fewer than two points too.
    /// The pieces are not kept here (`add` each one that is posted).
    pub(super) fn split(&self, pass: &[Point2]) -> Vec<Vec<Point2>> {
        let mut out = Vec::new();
        let mut cur: Vec<Point2> = Vec::new();
        for s in pass.windows(2) {
            if self.hits(s[0], s[1]) {
                if cur.len() >= 2 {
                    out.push(std::mem::take(&mut cur));
                }
                cur.clear();
                continue;
            }
            if cur.is_empty() {
                cur.push(s[0]);
            }
            cur.push(s[1]);
        }
        if cur.len() >= 2 {
            out.push(cur);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A pass across a kept one loses only the crossing chord; a pass
    /// beside it is whole; the pieces cross nothing kept.
    #[test]
    fn a_crossing_chord_is_dropped_and_the_pass_goes_on() {
        let mut k = Kept::default();
        k.add(&[Point2::new(-5.0, 0.0), Point2::new(5.0, 0.0)]);
        let across: Vec<Point2> = (0..=10).map(|i| Point2::new(0.3, -2.25 + 0.5 * i as f64)).collect();
        let pieces = k.split(&across);
        assert_eq!(pieces.len(), 2, "{pieces:?}");
        assert!(pieces.iter().all(|p| p.windows(2).all(|s| !k.hits(s[0], s[1]))));
        assert_eq!(pieces.iter().map(Vec::len).sum::<usize>(), across.len());
        let beside = vec![Point2::new(-5.0, 1.0), Point2::new(5.0, 1.0)];
        assert_eq!(k.split(&beside), vec![beside.clone()]);
        // A walk ending exactly on the kept chord touches, it does not cross.
        let touch = vec![Point2::new(0.0, 3.0), Point2::new(0.0, 0.0)];
        assert_eq!(k.split(&touch).len(), 1);
        assert!(k.split(&[Point2::new(f64::NAN, 0.0), Point2::new(0.0, 1.0)]).is_empty());
    }

    /// #5568: a walk on a kept walk's line takes the kept vertex a
    /// rounding off its chord, so the kept walk leaving that vertex
    /// touches it, never crosses it; a chord that truly crosses is dropped
    /// and the runs either side of it are kept.
    #[test]
    fn a_vertex_a_rounding_off_is_taken_and_a_crossing_chord_is_dropped() {
        let mut k = Kept::default();
        // Along the wall y = 0 to a rounding under it, then off the wall.
        k.add(&[Point2::new(-2.0, 0.0), Point2::new(1.0, -1e-7), Point2::new(2.0, 2.0)]);
        let wall = [Point2::new(-1.0, 0.0), Point2::new(3.0, 0.0)];
        assert_eq!(k.runs(&wall), vec![], "the plain chord crosses the leaving one");
        let snapped = k.snapped(&wall);
        assert_eq!(snapped, vec![wall[0], Point2::new(1.0, -1e-7), wall[1]]);
        assert_eq!(k.runs(&snapped), vec![(0, 2)]);
        // A walk across the kept one: the crossing chord is dropped.
        let across: Vec<Point2> = (0..=6).map(|i| Point2::new(1.5, -0.75 + 0.5 * f64::from(i))).collect();
        assert_eq!(k.runs(&across), vec![(0, 3), (4, 6)]);
        // A walk crossing its own earlier chord is cut there too.
        let fig = [Point2::new(10.0, 0.0), Point2::new(12.0, 2.0), Point2::new(12.0, 0.0), Point2::new(10.0, 2.0)];
        assert_eq!(Kept::default().runs(&fig), vec![(0, 2)]);
    }
}
