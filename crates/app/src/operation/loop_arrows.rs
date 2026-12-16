//! What the page and the viewport say of a 2D Adaptive's loop sides: the
//! arrows from each picked loop into the side that is cleared, the picks
//! that make one loop together, and why the sides contradict each other.
//! The arrows are read off the area law itself (`loop_paint`), so one never
//! points at a side that is not cleared; loops that the law refuses have
//! none.
//! Provenance: our own display design (the open-boundary arrows of the
//! viewport); no vendor material consulted.

use super::loop_paint::{Piece, paint};
use super::*;

/// One arrow on a picked loop, in the setup's XY.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoopArrow {
    /// The foot, on the loop.
    pub at: Point2,
    /// The unit direction into the cleared side.
    pub into: Point2,
    /// The length of the whole loop, for the arrow's size.
    pub loop_len: f64,
    /// The height of the loop's own picks in the setup, where the arrow
    /// stands; `None` stands it on the operation's region plane.
    pub z: Option<f64>,
}

/// Arrows on one loop.
const ARROWS: usize = 8;

/// The arrows of the operation's picks, and the refusal of its sides.
/// Reads the picks and the stock only: what the display memo keys on.
pub(super) fn account(
    world: &World,
    setup: Option<&str>,
    src: &SrcRef,
    items: &[GeoSel],
    params: &OpParams,
) -> (Vec<LoopArrow>, Option<String>) {
    let (OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. }) = params else { return (Vec::new(), None) };
    let pieces = match super::loop_region::pieces_of(world, setup, src, items, params, loops) {
        Ok(p) => p,
        Err(e) => return (Vec::new(), loops.any_outside().then(|| words(e))),
    };
    let stock = || {
        let facets = super::stock_contour::facets(world, setup);
        let picked = super::stock_contour_pick::resolve(world, setup, params, loops, facets.as_deref())?;
        super::stock_contour::outline(loops, &picked, facets.as_deref())
    };
    // A tilted operation folds its heights: its arrows stay on its region
    // plane, which the viewport already folds.
    let upright = OpFrame::new(setup.map(str::to_owned), params.tilt()).checked_frame().is_ok_and(|f| f.is_none_or(|f| f.is_upright()));
    match paint(&pieces, stock) {
        Ok(p) => (pieces.iter().zip(&p.clears).flat_map(|(piece, &clears)| arrows(piece, clears, upright)).collect(), None),
        Err(e) => (Vec::new(), loops.any_outside().then(|| words(e))),
    }
}

/// A refusal without the generator's prefix: the page says it alone.
fn words(e: GenError) -> String {
    match e {
        GenError::Invalid(m) | GenError::Empty(m) => m,
        other => other.to_string(),
    }
}

fn arrows(piece: &Piece, clears: bool, upright: bool) -> Vec<LoopArrow> {
    let mut out = Vec::new();
    for l in piece.area.loops() {
        let pts = l.points();
        let edge = |k: usize| (pts[k], pts[(k + 1) % pts.len()]);
        let len = |(a, b): (Point2, Point2)| (b.x - a.x).hypot(b.y - a.y);
        let total: f64 = (0..pts.len()).map(|k| len(edge(k))).sum();
        if !(total.is_finite() && total > 0.0) {
            continue;
        }
        let step = total / ARROWS as f64;
        let (mut next, mut walked) = (step * 0.5, 0.0);
        for k in 0..pts.len() {
            let (a, b) = edge(k);
            let d = len((a, b));
            while d > 0.0 && next <= walked + d && out.len() < ARROWS * piece.area.loops().len() {
                let t = (next - walked) / d;
                // A region keeps its material on the left of each loop.
                let inward = Point2::new(-(b.y - a.y) / d, (b.x - a.x) / d);
                out.push(LoopArrow {
                    at: Point2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t),
                    into: if clears { inward } else { Point2::new(-inward.x, -inward.y) },
                    loop_len: total,
                    z: piece.z.filter(|_| upright),
                });
                next += step;
            }
            walked += d;
        }
    }
    out
}

/// The arrows the viewport draws for an operation's picks, from the display
/// memo: a still frame walks nothing.
#[must_use]
pub fn loop_side_arrows(world: &World, setup: Option<&str>, src: &SrcRef, params: &OpParams) -> Vec<LoopArrow> {
    match (params, src) {
        (OpParams::Adaptive2D { .. } | OpParams::SteeredAdaptive2D { .. }, SrcRef::Selection(_)) => super::selection_memo::answer(world, setup, src, params).arrows,
        _ => Vec::new(),
    }
}

/// `pick` and the picks that close one loop with it: a side is a side of
/// the whole loop, so they are flipped together.
#[must_use]
pub fn loop_mates(world: &World, setup: Option<&str>, items: &[GeoSel], pick: &GeoSel) -> Vec<GeoSel> {
    let alone = vec![pick.clone()];
    let Some(at) = items.iter().position(|g| g == pick) else { return alone };
    let Ok((_, rings)) = stitch_open_runs(world, setup, items, None) else { return alone };
    let Some(ring) = rings.get(&at) else { return alone };
    items.iter().enumerate().filter(|(i, _)| rings.get(i) == Some(ring)).map(|(_, g)| g.clone()).collect()
}
