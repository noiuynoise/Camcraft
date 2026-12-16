//! The map of one level (`zones`): the stock to keep (stock less the
//! picked area; the tool never enters it), the stock to remove (stock
//! and area), the air (outside the stock), the legal cutter centres
//! (outside the keep grown by the tool radius) and the zones the remove
//! splits into - spiral zones where a cut of the min-cut width fits, the
//! necks between them - each edge typed wall, open or bridge.
//! Provenance: morphological opening (Serra 1982) for the width test;
//! our own design.

use crate::geo2d::{Loop, Point2, Region};

use super::{Ask, ZoneError, refuse};
use crate::machining2d::min_turn::{corners, fine};
use crate::machining2d::opening::Opening;

/// The window past the remove's bounds (in tool radii): room for the
/// descent in the air and the links round the zones.
pub(crate) const WINDOW_PER_R: f64 = 5.0;

/// The keep is grown this much (mm) past the tool for the legal centres:
/// past the offsets' arc tolerance (5 um).
const ARC_MARGIN: f64 = 0.006;
/// A piece of the remove smaller than this (mm^2) is no zone.
const MIN_ZONE: f64 = 1.0;
/// A material loop or lobe of a boolean smaller than this (mm^2) is
/// sliver noise (#2766, #6102): far below `MIN_ZONE` and a neck's 2 r^2.
const SLIVER: f64 = 1e-4;

/// The level's regions and zones.
#[derive(Clone, Debug)]
pub struct Map {
    pub keep: Region,
    /// The window less the stock.
    pub air: Region,
    /// Cutter centres whose disc stays out of the keep (and its leave).
    pub legal: Region,
    /// The stock in the corners the minimum cutting radius leaves.
    pub corners: Region,
    /// `legal` with the disc at each of its boundary points, where a
    /// minimum cutting radius opened it: an arc of a smaller radius on that
    /// boundary fits (decision DG).
    #[cfg_attr(not(test), allow(dead_code, reason = "read by adaptive-2d/arc-leads (the arc leads fit a disc to it); pinned by opening_tests until then"))]
    pub round: Option<Opening>,
    /// The remove a legal disc reaches.
    pub reach: Region,
    /// The legal centres where a cut of the min-cut width fits (their
    /// opening); the rest of them are necks' lanes.
    pub wide: Region,
    pub spiral: Vec<Region>,
    pub troch: Vec<Region>,
}

/// One zone's edges, as segments: keep across, air across, another zone
/// across (read by the plan dump).
#[cfg(test)]
#[derive(Clone, Debug, Default)]
pub struct Edges {
    pub troch: bool,
    pub wall: Vec<[Point2; 2]>,
    pub open: Vec<[Point2; 2]>,
    pub bridge: Vec<[Point2; 2]>,
}

fn rect(lo: Point2, hi: Point2) -> Result<Region, ZoneError> {
    let pts = vec![Point2::new(lo.x, lo.y), Point2::new(hi.x, lo.y), Point2::new(hi.x, hi.y), Point2::new(lo.x, hi.y)];
    Ok(Region::new(vec![Loop::new(pts)?])?)
}

/// The connected pieces of `reg`: each outer loop with the holes inside it.
/// A loop that crosses itself is refused. (The lobe pass
/// `Region::without_pinched_slivers` is held out of here until a synthetic
/// boolean needs it: N is fixed by the outer-sliver drop on `rest` in
/// [`Map::new`], #6102.)
pub fn pieces(reg: &Region) -> Result<Vec<Region>, ZoneError> {
    let (outers, holes): (Vec<&Loop>, Vec<&Loop>) = reg.loops().iter().partition(|l| l.area() > 0.0);
    // A shell of a boolean's output may touch itself at a vertex (a needle
    // on a tessellated wall): read as sliced output, its even-odd pieces
    // are its fill, not a refusal.
    let shells = outers.iter().map(|o| Region::from_slices(vec![(*o).clone()])).collect::<Result<Vec<_>, _>>()?;
    let mut cut: Vec<Region> = vec![Region::empty(); shells.len()];
    // A hole goes to the smallest shell that holds all of it, by area: a
    // vertex of the hole may lie on its shell (T's diamond touches the
    // stock edge), where a point test cannot tell. It is taken out by a
    // boolean: `Region::new` would read such a hole as a second shell.
    for h in holes {
        // A hole of a normalized region may touch itself: its even-odd
        // pieces are its fill.
        let fill = Region::from_slices(vec![Loop::new(h.points().iter().rev().copied().collect())?])?;
        let mut best: Option<(usize, f64)> = None;
        for (i, s) in shells.iter().enumerate() {
            let a = s.area();
            if best.is_some_and(|b| b.1 <= a) {
                continue;
            }
            if fill.difference(s)?.area().abs() < HOLE_OUT * fill.area().abs().max(1.0) {
                best = Some((i, a));
            }
        }
        if let Some(c) = best.and_then(|(i, _)| cut.get_mut(i)) {
            *c = c.union(&fill)?;
        }
    }
    let mut out = Vec::with_capacity(shells.len());
    for (s, c) in shells.iter().zip(&cut) {
        out.push(if c.is_empty() { s.clone() } else { s.difference(c)? });
    }
    Ok(out)
}

/// A hole is in a shell when less than this share of it lies outside.
const HOLE_OUT: f64 = 1e-6;

impl Map {
    /// The map of `area` picked on `stock` for the tool of `ask`.
    pub fn new(area: &Region, stock: &Region, ask: &Ask) -> Result<Map, ZoneError> {
        ask.check()?;
        let r = ask.r;
        let keep = stock.difference(area)?;
        let remove = stock.intersect(area)?;
        let Some((lo, hi)) = remove.bounds() else { return refuse("the area holds no stock to remove") };
        let m = WINDOW_PER_R * r;
        let window = rect(Point2::new(lo.x - m, lo.y - m), Point2::new(hi.x + m, hi.y + m))?;
        let air = window.difference(stock)?;
        // Grown past the offset's arc tolerance: its chords cut inside
        // the true arcs, so the legal centres keep the tool radius.
        let plain = window.difference(&keep.offset(r + ask.leave + ARC_MARGIN)?)?;
        // No pass may turn tighter than the minimum cutting radius: the
        // centres are opened by it (plan A8), and the corners that gives
        // up are no stock of this plan but named for a rest pass.
        let (legal, corners, round) = match ask.tune.min_radius {
            Some(rho) => {
                let drawn = window.difference(&keep.offset_round(r + ask.leave + ARC_MARGIN, fine(rho))?)?;
                let open = Opening::new(&drawn, rho, &plain)?;
                let corners = corners(&plain, &open.area, &remove, r)?;
                (open.area.clone(), corners, Some(open))
            }
            None => (plain, Region::empty(), None),
        };
        let reach = remove.intersect(&legal.offset(r)?)?;
        // Spiral zones: where a disc of the min-cut width fits the legal
        // centres grown by the tool; the rest is necks and slivers.
        let k = (0.5 * ask.min_cut - r).max(0.0);
        let wide = if k > 0.0 { legal.offset(-k)?.offset(k)? } else { legal.clone() };
        let spiral_all = reach.intersect(&wide.offset(r)?)?;
        // The two follow a curved wall with differently rounded arc
        // polygons: their difference is mostly material slivers (#6102).
        // ... and needles pinched into a loop at its own vertices (a 3D
        // Adaptive level on a STEP part, where the reach follows a
        // tessellated slice).
        let rest = reach.difference(&spiral_all)?.without_outer_slivers(SLIVER)?.without_pinched_slivers(SLIVER)?;
        let mut troch = Vec::new();
        for p in pieces(&rest)? {
            // A neck has its own centre lane: the tool passes through it.
            let lane = legal.intersect(&p.offset(0.98 * r)?)?.intersect(&p.offset(-0.01)?.offset(r)?)?;
            if p.area() > 2.0 * r * r && lane.area() > 0.5 {
                troch.push(p);
            }
        }
        let mut necks = Region::empty();
        for t in &troch {
            necks = necks.union(t)?;
        }
        let spiral = pieces(&reach.difference(&necks)?)?.into_iter().filter(|z| z.area() > MIN_ZONE).collect();
        Ok(Map { keep, air, legal, corners, round, reach, wide, spiral, troch })
    }

    /// Every zone, spiral first: (is a neck, zone).
    pub fn zones(&self) -> Vec<(bool, &Region)> {
        self.spiral.iter().map(|z| (false, z)).chain(self.troch.iter().map(|z| (true, z))).collect()
    }

    /// Each zone's edges typed by what lies across them (`stock`: the
    /// stock the map was made on).
    #[cfg(test)]
    pub fn edges(&self, stock: &Region) -> Result<Vec<Edges>, ZoneError> {
        let zones = self.zones();
        let mut out = Vec::with_capacity(zones.len());
        for (i, (troch, z)) in zones.iter().enumerate() {
            let mut e = Edges { troch: *troch, ..Edges::default() };
            let mut others = Region::empty();
            for (j, (_, o)) in zones.iter().enumerate() {
                if j != i {
                    others = others.union(o)?;
                }
            }
            let others = others.offset(0.06)?;
            for l in z.loops() {
                let pts = l.points();
                for (k, &a) in pts.iter().enumerate() {
                    let b = pts[(k + 1) % pts.len()];
                    let len = (b.x - a.x).hypot(b.y - a.y);
                    if len < 1e-9 {
                        continue;
                    }
                    let (mx, my) = (0.5 * (a.x + b.x), 0.5 * (a.y + b.y));
                    let (nx, ny) = (-(b.y - a.y) / len * 0.05, (b.x - a.x) / len * 0.05);
                    let p1 = Point2::new(mx + nx, my + ny);
                    let across = if z.contains(p1) { Point2::new(mx - nx, my - ny) } else { p1 };
                    let seg = [a, b];
                    if !stock.contains(across) {
                        e.open.push(seg);
                    } else if others.contains(across) {
                        e.bridge.push(seg);
                    } else {
                        e.wall.push(seg);
                    }
                }
            }
            out.push(e);
        }
        Ok(out)
    }
}
