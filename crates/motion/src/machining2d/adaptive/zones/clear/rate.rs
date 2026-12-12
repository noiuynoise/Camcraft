//! The clearing rate and the trim of an open walk (`clear`): the passes a zone
//! would take at the rate it clears, and an open walk cut to its biting run.
//! Our own design, from the in-process stock of `clear` (Stori & Wright 2000).

use super::*;

/// The passes a zone of `area` would take in all, after `passes` with
/// `left` (mm^2) standing, at the mean material a pass took over the
/// last [`RATE_PASSES`] of `taken`, with that rate; `None` before that
/// many passes, or with less than [`LEFT_SHARE`] of the zone standing.
pub(super) fn projected(taken: &[f64], left: f64, area: f64, passes: usize) -> Option<(f64, f64)> {
    let last = taken.get(taken.len().checked_sub(RATE_PASSES)?..)?;
    let rate = last.iter().sum::<f64>() / RATE_PASSES as f64;
    (left > LEFT_SHARE * area && rate > 0.0).then(|| (passes as f64 + left / rate, rate))
}

/// Does `pts` come within the bite region anywhere?
pub(super) fn bites(bite: &Region, pts: &[Point2]) -> Result<bool, ZoneError> {
    if pts.iter().any(|&p| bite.contains(p)) {
        return Ok(true);
    }
    Ok(!bite.clip_polyline(pts, true)?.is_empty())
}

/// Trim the open walk `w` to its biting run (`marks`: its segments'
/// loads; over `bite` cuts) and [`PAD`] of air either side; the air cut
/// off joins its lead and tail. `false` where nothing of it bites.
pub(super) fn trim(w: &mut Walk, marks: &[(f64, Point2)], bite: f64) -> bool {
    let (Some(first), Some(last)) = (marks.iter().position(|m| m.0 > bite), marks.iter().rposition(|m| m.0 > bite)) else { return false };
    let mut a = first;
    while a > 0 && length(&w.pts[a..=first]) < PAD {
        a -= 1;
    }
    let mut b = last + 1;
    while b + 1 < w.pts.len() && length(&w.pts[last + 1..=b]) < PAD {
        b += 1;
    }
    if a > 0 {
        if w.lead.is_empty() {
            w.lead = w.pts[..=a].to_vec();
        } else {
            w.lead.extend_from_slice(&w.pts[1..=a]);
        }
    }
    if b + 1 < w.pts.len() {
        let mut tail = w.pts[b..].to_vec();
        tail.extend(w.tail.iter().skip(1).copied());
        w.tail = tail;
    }
    w.pts = w.pts[a..=b].to_vec();
    true
}

#[cfg(test)]
mod projection_tests {
    use super::*;

    /// The readings of #6102 (a 4 mm tool at the default load): the
    /// 15 x 100 mm channel at pass 8, near its peak (it is cleared within
    /// the cap), is under the bar; the 15 x 200 mm channel (58% standing
    /// at the cap) and the ring round an island in the app's run are
    /// over it.
    #[test]
    fn the_projection_bar_sits_between_the_cleared_and_the_stranded_zones() {
        let bar = OVER_CAP * MAX_PASSES as f64;
        let read = |rate: f64, left: f64, area: f64, passes: usize| projected(&[rate; RATE_PASSES], left, area, passes).map(|p| p.0);
        assert!(read(3.2, 1471.0, 1500.0, 8).is_some_and(|p| p < bar), "the cleared channel");
        assert!(read(3.15, 2974.2, 3000.0, 8).is_some_and(|p| p > bar), "the stranded channel");
        assert!(read(5.7, 4300.0, 5694.0, 85).is_some_and(|p| p > bar), "the ring");
        assert_eq!(read(0.01, 10.0, 5694.0, 300), None, "corner crumbs");
        assert_eq!(projected(&[3.2; RATE_PASSES - 1], 1471.0, 1500.0, 7), None, "too few passes");
    }
}
