//! Close a picked open chain into a stock contour: its two ends run on along
//! their tangents to the first stock outline edge, and the outline between
//! the two hits, on the side the user named, completes the ring.
//! Provenance: our own construction (docs/decisions/adaptive-stock-contour.md);
//! ray-segment intersection and the left-of-travel rule of any polygon walk.

use crate::geo2d::{Loop, Point2, Region};
use crate::machining2d::GenError;

use super::StockSide;
use super::loop_paint::TOUCH_AREA;

/// An end on the outline, or a hit within this, is the same point (mm).
const HIT_TOL: f64 = 1e-6;
/// Slack on the edge parameter, for a hit at a vertex.
const EDGE_SLACK: f64 = 1e-9;
/// Two runs meet where their ends are this close (mm): the weld of the tessellation.
const JOIN_TOL: f64 = 1e-5;

/// Where a ray met the outline: its loop, the position along that loop
/// (edge index plus the fraction on it) and the point.
struct Hit {
    ring: usize,
    pos: f64,
    at: Point2,
}

fn refuse(label: &str, why: &str) -> GenError {
    GenError::Invalid(format!("stock contour {label}: {why}"))
}

fn cross(a: Point2, b: Point2) -> f64 {
    a.x * b.y - a.y * b.x
}

fn minus(a: Point2, b: Point2) -> Point2 {
    Point2::new(a.x - b.x, a.y - b.y)
}

fn unit(from: Point2, to: Point2) -> Option<Point2> {
    let d = minus(to, from);
    let len = d.x.hypot(d.y);
    (len.is_finite() && len > HIT_TOL).then(|| Point2::new(d.x / len, d.y / len))
}

/// The first outline edge the ray from `p` along `t` meets, at distance >= 0.
fn first_hit(stock: &Region, p: Point2, t: Point2) -> Option<Hit> {
    let mut best: Option<(f64, Hit)> = None;
    for (ring, l) in stock.loops().iter().enumerate() {
        let pts = l.points();
        for k in 0..pts.len() {
            let (a, b) = (pts[k], pts[(k + 1) % pts.len()]);
            let e = minus(b, a);
            let denom = cross(t, e);
            if denom.abs() <= 1e-12 * e.x.hypot(e.y) {
                continue;
            }
            let w = minus(a, p);
            let (s, u) = (cross(w, e) / denom, cross(w, t) / denom);
            if s < -HIT_TOL || u < -EDGE_SLACK || u > 1.0 + EDGE_SLACK {
                continue;
            }
            let (s, u) = (s.max(0.0), u.clamp(0.0, 1.0));
            if best.as_ref().is_none_or(|(d, _)| s < *d) {
                let at = Point2::new(a.x + e.x * u, a.y + e.y * u);
                best = Some((s, Hit { ring, pos: k as f64 + u, at }));
            }
        }
    }
    best.map(|(_, h)| h)
}

/// The outline vertices met walking forward from `from` to `to` on one loop.
fn walk(ring: &[Point2], from: f64, to: f64) -> Vec<Point2> {
    let n = ring.len();
    let to = if to > from { to } else { to + n as f64 };
    let mut out = Vec::new();
    let mut k = from.floor() as usize + 1;
    while (k as f64) < to {
        out.push(ring[k % n]);
        k += 1;
    }
    out
}

/// The region of the stock that lies on `side` of the open `chain`.
pub(super) fn close(label: &str, chain: &[Point2], side: StockSide, stock: &Region) -> Result<Region, GenError> {
    let mut pts: Vec<Point2> = Vec::with_capacity(chain.len());
    for p in chain {
        if !(p.x.is_finite() && p.y.is_finite()) {
            return Err(refuse(label, "has a point that is not a number"));
        }
        if pts.last().is_none_or(|q| unit(*q, *p).is_some()) {
            pts.push(*p);
        }
    }
    let n = pts.len();
    if n < 2 {
        return Err(refuse(label, "is a single point or has no length, so it has no direction to close along"));
    }
    let (first, second, prev, last) = (pts[0], pts[1], pts[n - 2], pts[n - 1]);
    let (t0, tn) = match (unit(second, first), unit(prev, last)) {
        (Some(a), Some(b)) => (a, b),
        _ => return Err(refuse(label, "has an end of no length, so it has no direction to close along")),
    };
    let miss = |end: &str| refuse(label, &format!("its {end} end runs out into the air and never meets the stock outline - the chain cannot be closed; pick a closed loop, or an open chain that reaches across the stock"));
    let h0 = first_hit(stock, first, t0).ok_or_else(|| miss("first"))?;
    let hn = first_hit(stock, last, tn).ok_or_else(|| miss("last"))?;
    if h0.ring != hn.ring {
        return Err(refuse(label, "its two ends meet different outlines of the stock, so the side is not one region"));
    }
    let mut ext = Vec::with_capacity(pts.len() + 2);
    if minus(h0.at, first).x.hypot(minus(h0.at, first).y) > HIT_TOL {
        ext.push(h0.at);
    }
    ext.extend_from_slice(&pts);
    if minus(hn.at, last).x.hypot(minus(hn.at, last).y) > HIT_TOL {
        ext.push(hn.at);
    }
    let outline = stock.loops()[h0.ring].points();
    // The stock keeps its material on the left of its outline, so walking the
    // outline forward from one end to the other closes the left of the chain
    // (outline from the last end back to the first), or its right (reversed).
    let ring = match side {
        StockSide::Left => {
            let mut r = ext;
            r.extend(walk(outline, hn.pos, h0.pos));
            r
        }
        StockSide::Right => {
            let mut r: Vec<Point2> = ext.into_iter().rev().collect();
            r.extend(walk(outline, h0.pos, hn.pos));
            r
        }
    };
    let ring = drop_collinear(ring);
    if crosses(&ring) {
        return Err(refuse(label, "crosses itself once its ends are run on to the stock outline, so its side is ambiguous"));
    }
    let region = Loop::new(ring)
        .and_then(|l| Region::new(vec![l]))
        .map_err(|e| refuse(label, &format!("crosses itself once its ends are run on to the stock outline, so its side is ambiguous ({e})")))?;
    if region.area() <= TOUCH_AREA {
        return Err(refuse(label, "encloses no area on that side"));
    }
    Ok(region)
}

/// The ring without the points that lie on the line of their neighbours
/// (a hit on an outline edge, a chain's straight run): the triangulation
/// of the stock prism wants corners only.
fn drop_collinear(ring: Vec<Point2>) -> Vec<Point2> {
    let n = ring.len();
    let keep = |k: usize| {
        let (a, b, c) = (ring[(k + n - 1) % n], ring[k], ring[(k + 1) % n]);
        let (u, v) = (minus(b, a), minus(c, b));
        let tiny = HIT_TOL * (u.x.hypot(u.y) + v.x.hypot(v.y));
        cross(u, v).abs() > tiny || (u.x * v.x + u.y * v.y) < 0.0
    };
    let kept: Vec<Point2> = (0..n).filter(|&k| keep(k)).map(|k| ring[k]).collect();
    if kept.len() >= 3 { kept } else { ring }
}

/// Do two sides of the ring that are not neighbours meet or cross?
fn crosses(ring: &[Point2]) -> bool {
    let n = ring.len();
    let side = |k: usize| (ring[k], ring[(k + 1) % n]);
    let orient = |a: Point2, b: Point2, c: Point2| cross(minus(b, a), minus(c, a));
    let on = |a: Point2, b: Point2, p: Point2| {
        p.x >= a.x.min(b.x) - HIT_TOL && p.x <= a.x.max(b.x) + HIT_TOL && p.y >= a.y.min(b.y) - HIT_TOL && p.y <= a.y.max(b.y) + HIT_TOL
    };
    for i in 0..n {
        let (a, b) = side(i);
        for j in i + 2..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let (c, d) = side(j);
            let (o1, o2, o3, o4) = (orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b));
            let proper = o1 * o2 < 0.0 && o3 * o4 < 0.0;
            let touch = (o1.abs() <= HIT_TOL && on(a, b, c)) || (o2.abs() <= HIT_TOL && on(a, b, d)) || (o3.abs() <= HIT_TOL && on(c, d, a)) || (o4.abs() <= HIT_TOL && on(c, d, b));
            if proper || touch {
                return true;
            }
        }
    }
    false
}

/// Runs that meet end to end, joined into the one chain they make.
pub(super) fn join(label: &str, mut runs: Vec<Vec<Point2>>) -> Result<Vec<Point2>, GenError> {
    let near = |a: Point2, b: Point2| (a.x - b.x).hypot(a.y - b.y) <= JOIN_TOL;
    if runs.is_empty() {
        return Err(refuse(label, "has no edge to follow"));
    }
    let mut chain = runs.remove(0);
    while !runs.is_empty() {
        let (Some(&s), Some(&e)) = (chain.first(), chain.last()) else {
            return Err(refuse(label, "has an edge of no length"));
        };
        let at = runs.iter().position(|r| match (r.first(), r.last()) {
            (Some(&a), Some(&b)) => near(e, a) || near(e, b) || near(s, a) || near(s, b),
            _ => false,
        });
        let Some(i) = at else {
            return Err(refuse(label, "its edge runs do not join into one chain - pick runs that touch end to end"));
        };
        let mut r = runs.remove(i);
        let (Some(&a), Some(&b)) = (r.first(), r.last()) else { continue };
        if near(e, a) {
            chain.extend(r.into_iter().skip(1));
        } else if near(e, b) {
            r.reverse();
            chain.extend(r.into_iter().skip(1));
        } else if near(s, b) {
            r.extend(chain.into_iter().skip(1));
            chain = r;
        } else {
            r.reverse();
            r.extend(chain.into_iter().skip(1));
            chain = r;
        }
    }
    Ok(chain)
}

#[cfg(test)]
#[path = "stock_contour_close_tests.rs"]
mod tests;
