//! The link planner of the steered prototype: where the next pass starts
//! (at the beginning of a front of the standing stock: a sliver against the
//! wall or a corner, `front`), how the tool gets there (straight at the
//! floor where the swept disc meets no standing stock and the centre stays
//! legal, else up to clearance, straight over and down), and, where no
//! legal centre stands clear of the stock at all, a helix or a plunge in.
//! The concept is the user's (2D Adaptive ledger, DM, 2026-12-14); the
//! search is ours.

use std::f64::consts::TAU;

use crate::geo2d::Point2;

use super::fence::{Fence, distances};
use super::front::{Field, STEP, Stop, settle, trace, turn_at};
use super::stock::{Squares, Stock};
use super::path::{Pose, Start};

/// The clearance height of a link over the stock (mm above the floor).
pub(super) const CLEAR_Z: f64 = 15.0;
/// The operation's gouge tolerance (mm) as the planner takes it: the
/// verifier's value for the standard operation.
pub(in crate::machining2d) const GOUGE_TOL: f64 = 0.01;
/// What the feed-link check adds to the footprint of a link (mm): its
/// fit plus the arc tolerance.
pub(in crate::machining2d) const LINK_FIT: f64 = 0.0075;
/// How far inside the tool's radius (mm) a link's footprint is taken, as the
/// feed-link check takes it: no stock may stand in the capsule of this
/// radius about the link.
pub(in crate::machining2d) const SIDE_FILM: f64 = GOUGE_TOL + LINK_FIT;
/// The side (mm) of the squares the start is looked for on.
const SQUARE: f64 = 1.0;
/// A square counts as stock where this share of its cells stand: thinner
/// films (one cell along a wall) start no pass.
const MIN_SHARE: f64 = 0.05;
/// The gap (mm) between the start's disc and the stock: at least, at most.
const GAP_MIN: f64 = 0.05;
const GAP_MAX: f64 = 1.5;
/// The start heads this far (deg) in to the stock from along it.
const INTO: f64 = 30.0;
/// Most legal squares tried for one start.
const TRIES: usize = 600;
/// The stock is felt for on rings this far apart (mm), with points this
/// far apart (mm) on each ring.
const RING_STEP: f64 = 0.05;
const RING_PITCH: f64 = 0.1;

/// One straight leg: from (x, y, z) to (x, y, z).
#[derive(Clone, Copy, Debug)]
pub(in crate::machining2d) struct Leg {
    pub a: Point2,
    pub za: f64,
    pub b: Point2,
    pub zb: f64,
}

impl Leg {
    pub fn len(&self) -> f64 {
        let (dx, dy, dz) = (self.b.x - self.a.x, self.b.y - self.a.y, self.zb - self.za);
        (dx * dx + dy * dy + dz * dz).sqrt()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::machining2d) enum LinkKind {
    /// Straight at the floor.
    Floor,
    /// Up to clearance, over, down.
    Over,
    /// Up to clearance, over, down a helix into the stock.
    Helix,
    /// Up to clearance, over, straight down into the stock.
    Plunge,
}

#[derive(Clone, Debug)]
pub(in crate::machining2d) struct Link {
    pub kind: LinkKind,
    pub legs: Vec<Leg>,
    /// What kept an over link off the floor: the straight leaves the
    /// legal centres (the part is in the way), and stock stands in it.
    pub by_part: bool,
    pub by_stock: bool,
}

/// The link from `a` to `b` (both at the floor) for a cutter of radius `r`
/// on the standing stock `grid`, its centre kept to `hard`.
pub(super) fn link(grid: &impl Stock, hard: &Fence, r: f64, a: Point2, b: Point2) -> Link {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let len = dx.hypot(dy);
    let (by_part, by_stock) = if len <= 1e-9 {
        (false, false)
    } else {
        let u = Point2::new(dx / len, dy / len);
        // A cell (or the feed-link film, where that is more) less than the
        // radius: the cells the passes' capsules left standing at their very
        // edge are not met by a disc that only grazes them.
        (!hard.ray(a, u, len, 0.05), !grid.clear(a, b, r - grid.margin().min(SIDE_FILM)))
    };
    if !by_part && !by_stock {
        Link { kind: LinkKind::Floor, legs: vec![Leg { a, za: 0.0, b, zb: 0.0 }], by_part, by_stock }
    } else {
        Link {
            kind: LinkKind::Over,
            legs: vec![Leg { a, za: 0.0, b: a, zb: CLEAR_Z }, Leg { a, za: CLEAR_Z, b, zb: CLEAR_Z }, Leg { a: b, za: CLEAR_Z, b, zb: 0.0 }],
            by_part,
            by_stock,
        }
    }
}

/// The nearest standing stock seen from `p` past `from` (mm), up to `most`
/// (mm): its distance and the unit way to it (the mean of the ways on the
/// first ring that meets stock).
fn nearest(grid: &impl Stock, p: Point2, from: f64, most: f64) -> Option<(f64, Point2)> {
    let mut rr = from.max(0.0);
    while rr <= most {
        let n = ((TAU * rr / RING_PITCH).ceil() as usize).max(16);
        let (mut sx, mut sy, mut hits) = (0.0, 0.0, 0usize);
        for k in 0..n {
            let (s, c) = (TAU * k as f64 / n as f64).sin_cos();
            if grid.at(Point2::new(p.x + rr * c, p.y + rr * s)) {
                (sx, sy, hits) = (sx + c, sy + s, hits + 1);
            }
        }
        if hits > 0 {
            let l = sx.hypot(sy);
            return (l > 1e-9).then(|| (rr, Point2::new(sx / l, sy / l)));
        }
        rr += RING_STEP;
    }
    None
}


/// What a start was found at.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Feature {
    /// Where a front comes off the wall: a sliver of stock against the part.
    Sliver,
    /// Where a front turns sharply, or the sharpest corner of a front that
    /// closes round the stock.
    Corner,
    /// The beginning of a front that is neither (it fades out, or runs long).
    Front,
    /// No front gave a start: the nearest place beside the stock.
    Near,
}

/// The gap (mm) between the stock and the disc of a cutter on a front.
const GAP_FRONT: f64 = 0.75;
/// Most fronts traced for one start.
const MAX_FRONTS: usize = 48;
/// Most length (mm) of one trace either way.
const MAX_TRACE: f64 = 600.0;
/// A front counts for this much of its length (mm) at most.
const FRONT_CAP: f64 = 60.0;
/// A start may move this far (in radii) along its front from the first
/// one found, where that one is reached only over the plane and this one at
/// the floor: the sliver it skips is left for a later pass.
const SLIDE_PER_R: f64 = 2.0;
/// What a link over the clearance plane costs, in mm of floor travel.
const OVER_COST: f64 = 30.0;
/// A corner of a closed front turns this much (deg) over [`CORNER_SPAN`]
/// points either way at least.
const CORNER: f64 = 30.0;
const CORNER_SPAN: usize = 4;
/// Points of a front tried for its start, from its beginning, every
/// second one ([`STEP`] mm apart).
const FRONT_TRIES: usize = 80;

/// What the start finder is given.
pub(super) struct Want<'a, S: Stock> {
    pub grid: &'a S,
    /// The legal centres less the steering's inset.
    pub fence: &'a Fence,
    /// The legal centres.
    pub hard: &'a Fence,
    pub r: f64,
    pub climb: bool,
    /// Where the tool is.
    pub tool: Point2,
    /// Starts that cleared nothing, not tried again within `ban` (mm).
    pub banned: &'a [Point2],
    pub ban: f64,
}

impl<S: Stock> Want<'_, S> {
    fn is_banned(&self, p: Point2) -> bool {
        self.banned.iter().any(|b| (b.x - p.x).hypot(b.y - p.y) < self.ban)
    }

    /// A start at about `p`: a legal centre whose disc stands clear of the
    /// stock by [`GAP_MIN`] to [`GAP_MAX`], heading along the stock with it
    /// on the right (`climb`) or the left, turned in to it by [`INTO`].
    fn fine(&self, p0: Point2) -> Option<Start> {
        let (grid, r) = (self.grid, self.r);
        let mut p = p0;
        let mut seen = nearest(grid, p, 0.5 * r, r + GAP_MAX + 1.0);
        // Too near: back off along the way to the stock, once.
        if let Some((dd, n)) = seen.filter(|s| s.0 < r + GAP_MIN) {
            let back = r + 0.5 * (GAP_MIN + GAP_MAX) - dd;
            p = Point2::new(p.x - back * n.x, p.y - back * n.y);
            seen = nearest(grid, p, 0.5 * r, r + GAP_MAX + 1.0);
        }
        let (dd, n) = seen?;
        if self.is_banned(p) || !(r + GAP_MIN..=r + GAP_MAX).contains(&dd) || self.fence.depth(p).is_none() || !grid.clear(p, p, r + GAP_MIN) {
            return None;
        }
        // The pass then turns in to the stock by itself and holds the
        // target: its first bite is light.
        let t = if self.climb { Point2::new(-n.y, n.x) } else { Point2::new(n.y, -n.x) };
        let (si, co) = INTO.to_radians().sin_cos();
        let u = Point2::new(co * t.x + si * n.x, co * t.y + si * n.y);
        Some(Start { pose: Pose { p, u }, straight: 0.0 })
    }

    /// Would the link from the tool to `p` go over the clearance plane?
    fn lifts(&self, p: Point2) -> bool {
        link(self.grid, self.hard, self.r, self.tool, p).kind == LinkKind::Over
    }

    /// What a start at `p` on a front `front` mm long costs: whether its
    /// link lifts, then the distance less the front's length.
    fn cost(&self, p: Point2, front: f64) -> (bool, f64) {
        let d = (p.x - self.tool.x).hypot(p.y - self.tool.y);
        let lifts = self.lifts(p);
        (lifts, d - front.min(FRONT_CAP) + if lifts { OVER_COST } else { 0.0 })
    }
}

/// A start as found: where, at what, and whether the link from the tool to
/// it goes over the clearance plane.
#[derive(Clone, Copy, Debug)]
pub(super) struct Found {
    pub start: Start,
    pub feature: Feature,
    pub lifts: bool,
}

/// Where the next pass starts, and at what. The fronts of the standing
/// stock ([`super::front`]) are traced back to where each begins: off the
/// wall (a sliver), at a kink (a corner), or, where a front closes round
/// the stock, at its sharpest corner. The start is at a front's beginning,
/// so a pass runs along the stock, not across it; between fronts the one
/// that is reached at the floor wins over one behind stock or the part,
/// however near; then the near and long one. `None` where no square beside
/// the standing stock gives a start.
pub(super) fn start<S: Stock>(w: &Want<S>) -> Option<Found> {
    let (grid, r) = (w.grid, w.r);
    let side = grid.square(SQUARE);
    let far = ((r + GAP_MAX) / side).ceil() as usize + 2;
    let Squares { o, side, sx, sy, counts: count, full } = grid.squares(SQUARE, far);
    let full = f64::from(full);
    let on: Vec<bool> = count.iter().map(|&c| f64::from(c) >= MIN_SHARE * full).collect();
    if !on.iter().any(|&b| b) {
        return None;
    }
    let d = distances(&on, (sx, sy), far);
    let centre = |i: usize| Point2::new(o.x + ((i % sx) as f64 + 0.5) * side, o.y + ((i / sx) as f64 + 0.5) * side);
    let field = Field { o, side, sx, sy, d: &d, far: far as f64 };
    let iso = (r + GAP_FRONT) / side + 0.5;
    let dist = |p: Point2| (p.x - w.tool.x).hypot(p.y - w.tool.y);
    let mut seeds: Vec<(f64, usize)> = d
        .iter()
        .enumerate()
        .filter(|&(_, &v)| (f64::from(v) - iso).abs() < 0.75)
        .map(|(i, _)| (dist(centre(i)), i))
        .filter(|&(_, i)| w.fence.depth(centre(i)).is_some())
        .collect();
    seeds.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut covered = vec![false; sx * sy];
    let cover = |pts: &[Point2], covered: &mut Vec<bool>| {
        for p in pts {
            let (fx, fy) = ((p.x - o.x) / side, (p.y - o.y) / side);
            if !(fx >= 1.0 && fy >= 1.0) {
                continue;
            }
            let (ix, iy) = (fx as usize, fy as usize);
            for jy in iy - 1..=iy + 1 {
                for jx in ix - 1..=ix + 1 {
                    if jx < sx && jy < sy {
                        covered[jx + jy * sx] = true;
                    }
                }
            }
        }
    };
    let slide = SLIDE_PER_R * r;
    let better = |a: (bool, f64), b: (bool, f64)| (!a.0 & b.0) || (a.0 == b.0 && a.1 < b.1);
    let mut best: Option<((bool, f64), Start, Feature)> = None;
    let mut fronts = 0;
    for &(_, i) in &seeds {
        if fronts >= MAX_FRONTS {
            break;
        }
        if covered[i] {
            continue;
        }
        let Some(p0) = settle(&field, centre(i), iso).filter(|p| w.fence.depth(*p).is_some()) else { continue };
        fronts += 1;
        let (back, why) = trace(&field, w.fence, p0, iso, w.climb, false, MAX_TRACE);
        let (fwd, _) = if why == Stop::Closed { (vec![p0], Stop::Closed) } else { trace(&field, w.fence, p0, iso, w.climb, true, MAX_TRACE) };
        cover(&back, &mut covered);
        cover(&fwd, &mut covered);
        // The front in the way a pass travels, from its beginning.
        let mut pts: Vec<Point2> = back.iter().rev().chain(fwd.iter().skip(1)).copied().collect();
        let len = pts.len().saturating_sub(1) as f64 * STEP;
        let feature = match why {
            Stop::Wall => Feature::Sliver,
            Stop::Kink => Feature::Corner,
            Stop::Closed => {
                // Begin at the corner nearest the tool, else the nearest point.
                let n = pts.len();
                let pick = (0..n)
                    .filter(|&j| turn_at(&pts, j, CORNER_SPAN, w.climb) >= CORNER.to_radians())
                    .min_by(|&a, &b| dist(pts[a]).total_cmp(&dist(pts[b])))
                    .or_else(|| (0..n).min_by(|&a, &b| dist(pts[a]).total_cmp(&dist(pts[b]))));
                let corner = pick.is_some_and(|j| turn_at(&pts, j, CORNER_SPAN, w.climb) >= CORNER.to_radians());
                pts.rotate_left(pick.unwrap_or(0));
                if corner { Feature::Corner } else { Feature::Front }
            }
            Stop::Lost | Stop::Long => Feature::Front,
        };
        // The first start along the front; where its link lifts, one up to
        // [`SLIDE_PER_R`] radii further on that is reached at the floor.
        let mut first: Option<((bool, f64), Start, usize)> = None;
        for (j, &p) in pts.iter().enumerate().take(FRONT_TRIES).step_by(2) {
            if first.is_some_and(|f| j as f64 * STEP > f.2 as f64 * STEP + slide) {
                break;
            }
            if w.is_banned(p) {
                // A start here cleared nothing (the stock near it has not
                // changed since): a little further along the front.
                continue;
            }
            if let Some(s) = w.fine(p) {
                let c = w.cost(s.pose.p, len);
                match first {
                    None => first = Some((c, s, j)),
                    Some(_) if !c.0 => first = Some((c, s, j)),
                    Some(_) => continue,
                }
                if !c.0 {
                    break;
                }
            }
        }
        if let Some((c, s, _)) = first
            && best.as_ref().is_none_or(|b| better(c, b.0))
        {
            best = Some((c, s, feature));
        }
    }
    if let Some(((lifts, _), start, feature)) = best {
        return Some(Found { start, feature, lifts });
    }
    // No front gave one: the nearest square about a radius off the stock.
    let (lo, hi) = ((r + GAP_MIN) / side - 1.5, (r + GAP_MAX) / side + 1.5);
    let mut cand: Vec<(f64, Point2)> = d
        .iter()
        .enumerate()
        .filter(|&(_, &v)| f64::from(v) >= lo && f64::from(v) <= hi)
        .map(|(i, _)| centre(i))
        .filter(|p| w.fence.depth(*p).is_some() && !w.is_banned(*p))
        .map(|p| (dist(p), p))
        .collect();
    cand.sort_by(|a, b| a.0.total_cmp(&b.0));
    cand.iter().take(TRIES).find_map(|&(_, p)| w.fine(p)).map(|s| Found { start: s, feature: Feature::Near, lifts: w.lifts(s.pose.p) })
}

/// How the tool goes down where no legal centre stands clear of the stock
/// (a closed pocket): a helix of radius `helix_r` (mm), or, at 0, a straight
/// plunge, which only a centre-cutting tool may make. An operation setting.
#[derive(Clone, Copy, Debug)]
pub(super) struct Entry {
    pub helix_r: f64,
    pub centre_cut: bool,
}

/// The height (mm over the floor) the prototype's helix starts down from:
/// a stand-in for the cut's depth, which the 2D plan does not know.
pub(super) const HELIX_TOP: f64 = 5.0;
/// The drop (mm) of one turn of the helix.
const HELIX_PITCH: f64 = 1.0;
/// Chords a turn of the helix.
const HELIX_CHORDS: usize = 32;

/// Does a legal centre (`fence`) stand anywhere with its disc clear of the
/// stock: in air or on cleared floor, where a pass can begin without
/// going down into stock?
pub(super) fn open_floor(grid: &impl Stock, fence: &Fence, r: f64) -> bool {
    let side = grid.square(SQUARE);
    let far = ((r + GAP_MAX) / side).ceil() as usize + 2;
    let Squares { o, side, sx, counts: count, .. } = grid.squares(SQUARE, far);
    let on: Vec<bool> = count.iter().map(|&c| c > 0).collect();
    let d = distances(&on, (sx, on.len() / sx.max(1)), far);
    let clear = (r + GAP_MIN) / side + 1.0;
    d.iter().enumerate().any(|(i, &v)| f64::from(v) >= clear && fence.depth(Point2::new(o.x + ((i % sx) as f64 + 0.5) * side, o.y + ((i / sx) as f64 + 0.5) * side)).is_some())
}

/// The way in where [`open_floor`] finds no place: over to the legal
/// centre deepest in the legal centres (`hard`) under standing stock (the
/// nearest to `tool` of the deepest), down a helix of radius `e.helix_r`
/// or a plunge. The link, the disc it clears (centre, radius) and the
/// start of the pass, which leaves the helix along its last turn. `Err`
/// names why there is none: a plunge with a tool that is not centre
/// cutting, a helix tighter than the minimum cutting radius `turn`, or no
/// legal centre with room for the helix. With `tool` `None` (the plan's
/// first move) the link begins at the clearance plane over the entry.
pub(super) fn entry(grid: &impl Stock, hard: &Fence, r: f64, turn: f64, climb: bool, e: Entry, tool: Option<Point2>) -> Result<(Link, (Point2, f64), Start), String> {
    let rh = e.helix_r;
    if !(rh.is_finite() && rh >= 0.0) {
        return Err(format!("entry refused: the helix radius must be a number of at least 0, not {rh}"));
    }
    if rh == 0.0 && !e.centre_cut {
        return Err(format!("{}: no start is reachable from air or cleared floor, and a straight plunge needs a centre-cutting tool", crate::approach::CENTER_CUT_REFUSAL));
    }
    if rh > 0.0 && rh < turn {
        return Err(format!("entry refused: the helix radius {rh} mm is under the minimum cutting radius {turn} mm"));
    }
    let Squares { o, side, sx, counts: count, .. } = grid.squares(SQUARE, 0);
    let mut site: Option<(f64, f64, Point2)> = None;
    for (i, _) in count.iter().enumerate().filter(|(_, c)| **c > 0) {
        let c = Point2::new(o.x + ((i % sx) as f64 + 0.5) * side, o.y + ((i / sx) as f64 + 0.5) * side);
        let Some(depth) = hard.depth(c) else { continue };
        // The helix's circle and the cutter on it stay legal.
        if depth < rh + 0.05 && !(0..32).all(|j| hard.depth(Point2::new(c.x + rh * (TAU * j as f64 / 32.0).cos(), c.y + rh * (TAU * j as f64 / 32.0).sin())).is_some()) {
            continue;
        }
        let dt = tool.map_or(0.0, |t| (c.x - t.x).hypot(c.y - t.y));
        if site.is_none_or(|s| depth > s.0 + 1e-9 || (depth >= s.0 - 1e-9 && dt < s.1)) {
            site = Some((depth, dt, c));
        }
    }
    let Some((_, _, c)) = site else { return Err(format!("entry refused: no legal centre under the stock has room for a helix of radius {rh} mm")) };
    // Up from where the tool is and over to `to`, at the clearance plane.
    let over = |to: Point2| match tool {
        Some(t) => vec![Leg { a: t, za: 0.0, b: t, zb: CLEAR_Z }, Leg { a: t, za: CLEAR_Z, b: to, zb: CLEAR_Z }],
        None => Vec::new(),
    };
    if rh == 0.0 {
        let mut legs = over(c);
        legs.push(Leg { a: c, za: CLEAR_Z, b: c, zb: 0.0 });
        return Ok((Link { kind: LinkKind::Plunge, legs, by_part: false, by_stock: false }, (c, r), Start { pose: Pose { p: c, u: Point2::new(1.0, 0.0) }, straight: 0.0 }));
    }
    // Counter-clockwise for climb: the stock outside the helix is then on
    // the right of the pass that leaves it. It leaves on the west side, at
    // `c - (rh, 0)`: the ladder that posts it looks for the helix centre due
    // east of the pass start first, so it finds `c`.
    let s = if climb { 1.0 } else { -1.0 };
    let n = ((HELIX_TOP / HELIX_PITCH).ceil() as usize).max(1) * HELIX_CHORDS;
    let at = |j: usize| {
        let a = std::f64::consts::PI + s * TAU * (j as f64 - n as f64) / HELIX_CHORDS as f64;
        (Point2::new(c.x + rh * a.cos(), c.y + rh * a.sin()), HELIX_TOP * (n - j) as f64 / n as f64)
    };
    let (h0, _) = at(0);
    let mut legs = over(h0);
    legs.push(Leg { a: h0, za: CLEAR_Z, b: h0, zb: HELIX_TOP });
    for j in 0..n {
        let ((a, za), (b, zb)) = (at(j), at(j + 1));
        legs.push(Leg { a, za, b, zb });
    }
    let (p, _) = at(n);
    let start = Start { pose: Pose { p, u: Point2::new(0.0, -s) }, straight: 0.0 };
    Ok((Link { kind: LinkKind::Helix, legs, by_part: false, by_stock: false }, (c, r + rh), start))
}

/// Study (phase 3, `CAMCRAFT_STEER_DIAG_DIR`): why [`start`] finds nothing
/// for `w`. The same search, each try's outcome counted by its reason, with
/// the squares it reads; changes nothing.
pub(super) fn start_reasons<S: Stock>(w: &Want<S>) -> serde_json::Value {
    use serde_json::json;
    let (grid, r) = (w.grid, w.r);
    let side = grid.square(SQUARE);
    let far = ((r + GAP_MAX) / side).ceil() as usize + 2;
    let Squares { o, side, sx, sy, counts: count, full } = grid.squares(SQUARE, far);
    let full = f64::from(full);
    let centre = |i: usize| Point2::new(o.x + ((i % sx) as f64 + 0.5) * side, o.y + ((i / sx) as f64 + 0.5) * side);
    let squares: Vec<serde_json::Value> = count.iter().enumerate().filter(|(_, c)| **c > 0).map(|(i, &c)| { let p = centre(i); json!([p.x, p.y, f64::from(c) / full.max(1.0)]) }).collect();
    let on: Vec<bool> = count.iter().map(|&c| f64::from(c) >= MIN_SHARE * full).collect();
    let on_n = on.iter().filter(|&&b| b).count();
    // One try's outcome by its reason.
    let why = |p0: Point2| -> (&'static str, Point2, f64) {
        let mut p = p0;
        let mut seen = nearest(grid, p, 0.5 * r, r + GAP_MAX + 1.0);
        if let Some((dd, n)) = seen.filter(|s| s.0 < r + GAP_MIN) {
            let back = r + 0.5 * (GAP_MIN + GAP_MAX) - dd;
            p = Point2::new(p.x - back * n.x, p.y - back * n.y);
            seen = nearest(grid, p, 0.5 * r, r + GAP_MAX + 1.0);
        }
        let Some((dd, _)) = seen else { return ("no stock in reach", p, -1.0) };
        if w.is_banned(p) {
            ("banned", p, dd)
        } else if dd < r + GAP_MIN {
            ("too near", p, dd)
        } else if dd > r + GAP_MAX {
            ("too far", p, dd)
        } else if w.fence.depth(p).is_none() {
            ("off the fence", p, dd)
        } else if !grid.clear(p, p, r + GAP_MIN) {
            ("disc meets stock", p, dd)
        } else {
            ("ok", p, dd)
        }
    };
    let mut counts: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
    let mut tries: Vec<serde_json::Value> = Vec::new();
    let mut note = |stage: &str, at: Point2, (k, p, dd): (&'static str, Point2, f64), tries: &mut Vec<serde_json::Value>| {
        *counts.entry(format!("{stage}: {k}")).or_insert(0) += 1;
        if tries.len() < 400 {
            tries.push(json!({"stage": stage, "at": [at.x, at.y], "p": [p.x, p.y], "why": k, "dist": dd}));
        }
    };
    let mut seeds_n = 0;
    let mut fronts = 0;
    if on_n > 0 {
        let d = distances(&on, (sx, sy), far);
        let field = Field { o, side, sx, sy, d: &d, far: far as f64 };
        let iso = (r + GAP_FRONT) / side + 0.5;
        let seeds: Vec<usize> = d.iter().enumerate().filter(|&(_, &v)| (f64::from(v) - iso).abs() < 0.75).map(|(i, _)| i).filter(|&i| w.fence.depth(centre(i)).is_some()).collect();
        seeds_n = seeds.len();
        for &i in seeds.iter().take(MAX_FRONTS * 4) {
            let Some(p0) = settle(&field, centre(i), iso).filter(|p| w.fence.depth(*p).is_some()) else { continue };
            fronts += 1;
            let (back, stop) = trace(&field, w.fence, p0, iso, w.climb, false, MAX_TRACE);
            let (fwd, _) = if stop == Stop::Closed { (vec![p0], Stop::Closed) } else { trace(&field, w.fence, p0, iso, w.climb, true, MAX_TRACE) };
            let pts: Vec<Point2> = back.iter().rev().chain(fwd.iter().skip(1)).copied().collect();
            for &p in pts.iter().take(FRONT_TRIES).step_by(2) {
                if w.is_banned(p) {
                    note("front", p, ("banned (front)", p, 0.0), &mut tries);
                    continue;
                }
                note("front", p, why(p), &mut tries);
            }
        }
        let (lo, hi) = ((r + GAP_MIN) / side - 1.5, (r + GAP_MAX) / side + 1.5);
        let mut cand: Vec<(f64, Point2)> = d.iter().enumerate().filter(|&(_, &v)| f64::from(v) >= lo && f64::from(v) <= hi).map(|(i, _)| centre(i)).map(|p| ((p.x - w.tool.x).hypot(p.y - w.tool.y), p)).collect();
        cand.sort_by(|a, b| a.0.total_cmp(&b.0));
        for &(_, p) in cand.iter().take(TRIES) {
            if w.fence.depth(p).is_none() {
                note("near", p, ("square off the fence", p, 0.0), &mut tries);
            } else if w.is_banned(p) {
                note("near", p, ("square banned", p, 0.0), &mut tries);
            } else {
                note("near", p, why(p), &mut tries);
            }
        }
    }
    json!({
        "found": start(w).map(|f| [f.start.pose.p.x, f.start.pose.p.y]),
        "square": side, "full": full, "min_share": MIN_SHARE, "squares_on": on_n, "squares": squares,
        "seeds": seeds_n, "fronts": fronts, "counts": counts, "tries": tries, "banned": w.banned.iter().map(|b| [b.x, b.y]).collect::<Vec<_>>(),
    })
}
