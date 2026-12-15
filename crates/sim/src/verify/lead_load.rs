//! Lead load law (user DD2): with `VerifyContext::lead_law` set, a
//! role-Lead move may cut stock, and is judged by the radial engagement it
//! meets instead of law V1's link-in-stock reading.
//! Provenance: the user's overlap definition (the width of standing stock
//! the leading half of the cutter meets, measured across the travel
//! direction, over the tool diameter), our reading of it.
//!
//! At each station along the move (marched as V1 marches, arcs along their
//! own chords) `N` lateral samples are taken evenly over `[-r', r']`; a
//! sample is met when stock the cuts before the move left stands at any
//! point of the leading half-disc along it, read as V1 reads depth. The
//! engagement is `met / N`; past the load (plus [`LEAD_LOAD_TOL`]) the
//! move is named once, at its worst station. A move too long to march
//! fails closed.

use super::feed_link::{FEED_LINK_FILM, LINK_FIT};
use super::probe::Cutter;
use super::rest::Rest;
use super::types::{VerifyContext, Warning};

use crate::cl::Move;
use crate::geo2d::Point2;

/// Slack on the load, as a share of the tool diameter, for the lateral
/// sampling.
pub(super) const LEAD_LOAD_TOL: f64 = 0.01;
/// Sample spacing, mm, across and along the travel.
const SAMPLE: f64 = 0.05;
const MIN_STEP: f64 = 0.01;
const MAX_STATIONS: usize = 1 << 18;
const ARC_TOL: f64 = 0.005;

/// The measuring radius `r'` of [`lead_over_load`].
fn reach(cx: &VerifyContext) -> f64 {
    cx.tool.radius - cx.tightened(cx.gouge_tol) - LINK_FIT
}

/// Can the law read a lead at `load` in `cx`: a finite, non-negative load
/// and a tool with a radius to measure with.
pub(super) fn readable(load: f64, cx: &VerifyContext) -> bool {
    let r = reach(cx);
    load.is_finite() && load >= 0.0 && r.is_finite() && r > 0.0
}

/// The lead's worst engagement as a `LeadOverLoad` finding, or `None`.
pub(super) fn lead_over_load(m: &Move, i: usize, load: f64, cx: &VerifyContext, rest: &Rest, cutter: &Cutter) -> Option<Warning> {
    let r = reach(cx);
    let limit_pct = if load.is_finite() { load.max(0.0) * 100.0 } else { 0.0 };
    let over = |pct: f64| Warning::LeadOverLoad { at: i, pct, limit_pct };
    if !readable(load, cx) {
        return Some(over(100.0)); // fail closed; `feed_link` sends such a move to V1 first
    }
    let n = (((2.0 * r / SAMPLE).ceil()) as usize).max(16);
    let step = (r / 8.0).max(MIN_STEP);
    let mut stations = 0usize;
    let mut worst = 0.0f64;
    let mut dir: Option<(f64, f64)> = None;
    for (pa, pb) in m.segments3(ARC_TOL) {
        let (dx, dy) = (pb.x - pa.x, pb.y - pa.y);
        let len = dx.hypot(dy);
        let k = (len / step).ceil();
        stations = stations.saturating_add(if k.is_finite() { k as usize } else { MAX_STATIONS });
        if !len.is_finite() || !k.is_finite() || stations > MAX_STATIONS || !pa.z.is_finite() || !pb.z.is_finite() {
            return Some(over(100.0)); // fail closed
        }
        if len > 1e-9 {
            dir = Some((dx / len, dy / len));
        }
        let Some((ux, uy)) = dir else { continue }; // vertical so far: no leading half
        let k = (k as usize).max(1);
        for s in 0..=k {
            let t = s as f64 / k as f64;
            let c = Point2::new(pa.x + dx * t, pa.y + dy * t);
            let z = pa.z + (pb.z - pa.z) * t;
            let eng = engagement(c, (ux, uy), z, r, n, i, rest, cutter);
            if eng > worst {
                worst = eng;
            }
        }
    }
    (worst > load.max(0.0) + LEAD_LOAD_TOL).then(|| over(worst * 100.0))
}

/// Met lateral samples over `n` at one station.
#[allow(clippy::too_many_arguments)]
fn engagement(c: Point2, u: (f64, f64), z: f64, r: f64, n: usize, i: usize, rest: &Rest, cutter: &Cutter) -> f64 {
    let (nx, ny) = (-u.1, u.0);
    let mut met = 0usize;
    for k in 0..n {
        let l = -r + 2.0 * r * (k as f64 + 0.5) / n as f64;
        let reach = (r * r - l * l).max(0.0).sqrt();
        let steps = ((reach / SAMPLE).ceil() as usize).max(1);
        let hit = (0..=steps).any(|j| {
            let a = reach * j as f64 / steps as f64;
            let q = Point2::new(c.x + u.0 * a + nx * l, c.y + u.1 * a + ny * l);
            rest.in_stock(q) && rest.surface_before(q, i) - (z + cutter.lift_at(a.hypot(l))) > FEED_LINK_FILM
        });
        if hit {
            met += 1;
        }
    }
    met as f64 / n as f64
}
