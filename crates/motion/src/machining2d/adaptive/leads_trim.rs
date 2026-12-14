//! A walk cut back for its lead (decision DG): a lead arc of a radius under
//! the minimum cutting radius always fits beside a wall where the walk runs
//! along it, not where it runs into it at a slant. The piece cut off is at
//! most [`TRIM`] long, and the rest of the plan cuts all it would have.
//! Provenance: our own design; elementary geometry.

use crate::geo2d::{Point2, Region};

use super::front::dist;
use super::lift_split::seg_dist;

/// The most (mm) a walk is cut back at one end, the step it is tried at, and
/// how often that step is halved for the least cut (to 0.1 um).
pub(super) const TRIM: f64 = 2.0;
pub(super) const TRIM_STEP: f64 = 0.1;
pub(super) const TRIM_HALVES: usize = 10;

/// Half the width (mm) of the widest sliver that counts as no stock: the
/// tessellation of the swept areas compared (their arcs' sagitta) is under
/// it.
const FILM: f64 = 0.005;

/// `walk` less its first (`onto`) or last `cut` mm; `None` where it is too
/// short for that; and the piece cut off, from its free end.
pub(super) fn shorter(walk: &[Point2], onto: bool, cut: f64) -> Option<(Vec<Point2>, Vec<Point2>)> {
    let mut w = walk.to_vec();
    if onto {
        w.reverse();
    }
    let mut off: Vec<Point2> = w.last().copied().into_iter().collect();
    let mut left = cut;
    while let [.., a, b] = w[..] {
        let l = dist(a, b);
        if l > left + 1e-3 {
            let t = left / l;
            w.pop();
            let at = Point2::new(b.x + (a.x - b.x) * t, b.y + (a.y - b.y) * t);
            w.push(at);
            off.push(at);
            if onto {
                w.reverse();
            }
            return Some((w, off));
        }
        left = (left - l).max(0.0);
        w.pop();
        off.push(a);
    }
    None
}

/// Is all the stock that the tool of radius `r` cuts along `off` cut by the
/// walks `rest` too? By exact areas, no grid; a kernel refusal is no.
pub(super) fn covered<'a>(off: &[Point2], rest: impl Iterator<Item = &'a [Point2]>, stock: Option<&Region>, r: f64) -> bool {
    left_of(off, rest, stock, r).and_then(|left| left.offset(-FILM).ok()).is_some_and(|l| l.is_empty())
}

/// The stock that only `off` cuts; `None` where the kernel refuses.
pub(super) fn left_of<'a>(off: &[Point2], rest: impl Iterator<Item = &'a [Point2]>, stock: Option<&Region>, r: f64) -> Option<Region> {
    let near = |a: Point2, b: Point2| off.iter().any(|&o| seg_dist(o, a, b) < 2.0 * r) || off.windows(2).any(|o| seg_dist(a, o[0], o[1]).min(seg_dist(b, o[0], o[1])) < 2.0 * r);
    let mut paths: Vec<Vec<Point2>> = Vec::new();
    for w in rest {
        let mut run: Vec<Point2> = Vec::new();
        for s in w.windows(2) {
            if near(s[0], s[1]) {
                if run.is_empty() {
                    run.push(s[0]);
                }
                run.push(s[1]);
            } else if !run.is_empty() {
                paths.push(std::mem::take(&mut run));
            }
        }
        if !run.is_empty() {
            paths.push(run);
        }
    }
    let gone = Region::sweep(&[off.to_vec()], r).ok()?;
    let gone = match stock {
        Some(s) => gone.intersect(s).ok()?,
        None => gone,
    };
    gone.difference(&Region::sweep(&paths, r).ok()?).ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(x: f64, y: f64) -> Point2 {
        Point2::new(x, y)
    }

    #[test]
    fn a_walk_is_cut_at_the_length_asked_at_either_end() {
        let w = [p(0.0, 0.0), p(1.0, 0.0), p(1.0, 5.0)];
        let Some((s, off)) = shorter(&w, true, 1.5) else { panic!("long enough") };
        assert_eq!(s, [p(1.0, 0.5), p(1.0, 5.0)]);
        assert_eq!(off, [p(0.0, 0.0), p(1.0, 0.0), p(1.0, 0.5)]);
        let Some((s, off)) = shorter(&w, false, 2.0) else { panic!("long enough") };
        assert_eq!(s, [p(0.0, 0.0), p(1.0, 0.0), p(1.0, 3.0)]);
        assert_eq!(off, [p(1.0, 5.0), p(1.0, 3.0)]);
        assert!(shorter(&w, false, 6.0).is_none(), "no walk is left");
    }

    #[test]
    fn a_piece_is_covered_only_where_the_rest_cuts_all_of_it() {
        let off = [p(10.0, 0.0), p(8.0, 0.0)];
        let walk: &[Point2] = &[p(0.0, 0.0), p(8.0, 0.0)];
        let lap: &[Point2] = &[p(10.0, -9.0), p(10.0, 9.0)];
        let aside: &[Point2] = &[p(10.5, -9.0), p(10.5, 9.0)];
        assert!(!covered(&off, [walk].into_iter(), None, 5.0), "the walk alone leaves the front");
        assert!(covered(&off, [walk, lap].into_iter(), None, 5.0), "the lap cuts the front");
        assert!(!covered(&off, [aside].into_iter(), None, 5.0), "half a millimetre stands");
    }
}
