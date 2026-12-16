//! The acceptance fixtures ACC-1 to ACC-6 of the 2D Adaptive plan (A10):
//! plain data, no product type but the entry. A fixture says what the user
//! has (a part, a setup stock), what he picks (loops with a machining side,
//! at will a stock contour) and what he asks; `lower` turns it into an
//! operation, `check` judges the result against the fixture alone.
//! Provenance: our own synthetic geometry; no user part, no vendor material.

use super::geom::{P2, arc, area, circle, edges, inside, offset_convex, pedestal, pocketed, prism, pt_seg, rect, stepped};
use camcraft_app::geometry::Mesh;
use camcraft_app::machining2d::DEFAULT_MAX_ENGAGEMENT;

/// The planner a fixture asks for: a method of 2D Adaptive, or the Steered
/// 2D Adaptive operation (`lower` makes the operation of that kind).
#[allow(dead_code)] // each test binary uses some of the planners
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AdaptiveMethod {
    Spiral,
    Trochoidal,
    Steered,
}

/// The side of a picked loop that is machined.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MachiningSide {
    Inside,
    Outside,
}

/// A loop of the part's edges the user picks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Loop {
    /// The part's outer outline.
    Outline,
    /// The outline of the hole through the part.
    Hole,
    /// The border of the shelf's floor face.
    Shelf,
}

#[derive(Clone, Copy, Debug)]
pub struct LoopPick {
    pub at: Loop,
    pub side: MachiningSide,
}

/// What the user asks beyond clearing. The default asks nothing more.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Asks {
    /// A tangent arc onto each walk, its radius (mm).
    pub lead_in: Option<f64>,
    /// A tangent arc off each walk, its radius (mm).
    pub lead_out: Option<f64>,
    /// The radius of the upright arc that ends the Z part before a walk,
    /// and starts the one after it (mm, DD6).
    pub rise_in: Option<f64>,
    pub rise_out: Option<f64>,
    /// The tightest radius the cutter centre may turn (mm).
    pub min_radius: Option<f64>,
    /// The feed of the moves that cut nothing (mm/min).
    pub link_feed: Option<f64>,
}

/// The part: one wall section through the whole cut band.
#[derive(Clone, Debug)]
pub struct Part {
    /// The material beside the cut, at every cut depth.
    pub wall: Vec<P2>,
    pub hole: Option<Vec<P2>>,
    /// The shelf's floor face, where the part goes on below the cut.
    pub shelf: Option<Vec<P2>>,
    /// The block under a shelf.
    pub base: Option<Vec<P2>>,
}

/// The stock an earlier operation left (ACC-6, decision DD5).
#[derive(Clone, Copy, Debug)]
pub struct Rough {
    /// The skin over the whole floor (mm).
    pub skin: f64,
    /// What stands on the pocket's wall, full height (mm).
    pub side: f64,
}

#[derive(Clone, Debug)]
pub struct Fixture {
    pub id: &'static str,
    pub what: &'static str,
    pub part: Part,
    /// The setup stock box in XY, (lower, upper) corner.
    pub stock: (P2, P2),
    pub picks: Vec<LoopPick>,
    /// What an earlier operation left, where the stock is no plain box.
    pub rough: Option<Rough>,
    pub method: AdaptiveMethod,
    /// The stock contour the user selects (DA: trusted as the stock).
    pub contour: Option<Vec<P2>>,
    pub tool_d: f64,
    /// Stock to leave on the walls (mm).
    pub leave: f64,
    pub top: f64,
    pub bottom: f64,
    pub stepdown: f64,
    /// Target load, ae/D.
    pub load: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub helix_radius: f64,
    /// Climb milling: the stock on the right hand of the cutter's way.
    pub climb: bool,
    pub asks: Asks,
}

impl Fixture {
    fn new(id: &'static str, what: &'static str, wall: Vec<P2>, half: f64) -> Self {
        Fixture {
            id,
            what,
            part: Part { wall, hole: None, shelf: None, base: None },
            stock: ((-half, -half), (half, half)),
            picks: vec![LoopPick { at: Loop::Outline, side: MachiningSide::Outside }],
            rough: None,
            method: AdaptiveMethod::Spiral,
            contour: None,
            tool_d: 10.0,
            leave: 0.0,
            top: 10.0,
            bottom: 0.0,
            stepdown: 5.0,
            load: camcraft_app::load::DEFAULT_OPTIMAL_LOAD,
            feed: 1200.0,
            plunge_feed: 300.0,
            helix_radius: 2.0,
            climb: true,
            asks: Asks::default(),
        }
    }

    #[must_use]
    pub fn asking(mut self, asks: Asks) -> Self {
        self.asks = asks;
        self
    }

    pub fn r(&self) -> f64 {
        0.5 * self.tool_d
    }

    /// The nearest a cutter centre may come to the part.
    pub fn off(&self) -> f64 {
        self.r() + self.leave
    }

    /// The most a cut may engage, ae/D: the Spiral's load, or the
    /// Trochoidal method's own Max engagement (half its versine).
    pub fn target(&self) -> f64 {
        match self.method {
            AdaptiveMethod::Spiral => self.load,
            AdaptiveMethod::Trochoidal => 0.5 * (1.0 - DEFAULT_MAX_ENGAGEMENT.to_radians().cos()),
            AdaptiveMethod::Steered => self.load,
        }
    }

    /// The stock's top at `p` before the operation.
    pub fn top_at(&self, p: P2) -> f64 {
        match self.rough {
            Some(r) if r.side > 0.0 && self.part.hole.as_deref().is_some_and(|h| edges(h).any(|(a, b)| pt_seg(p, a, b) < r.side)) => self.top,
            Some(r) => self.bottom + r.skin,
            None => self.top,
        }
    }

    /// Where the operation starts down from: the tallest stock it cuts.
    pub fn op_top(&self) -> f64 {
        self.rough.filter(|r| r.side <= 0.0).map_or(self.top, |r| self.bottom + r.skin)
    }

    /// The stock an earlier operation left, as a solid.
    pub fn rough_mesh(&self) -> Option<Mesh> {
        let (r, base) = (self.rough?, self.part.base.as_deref()?);
        let floor = self.bottom + r.skin;
        Some(match &self.part.hole {
            Some(h) => pocketed(base, &offset_convex(h, -r.side), 0.0, floor, self.top),
            None => pedestal(base, &self.part.wall, 0.0, floor, self.top),
        })
    }

    /// The part's solid. Its top is the stock's top, its bottom the stock's.
    pub fn mesh(&self) -> Mesh {
        match (&self.part.base, &self.part.shelf) {
            (Some(base), _) if self.part.hole.is_some() => pocketed(base, self.part.hole.as_deref().unwrap_or(&[]), 0.0, self.bottom, self.top),
            (Some(base), Some(shelf)) if shelf == base => pedestal(base, &self.part.wall, 0.0, self.bottom, self.top),
            (Some(base), Some(shelf)) => stepped(base, &self.part.wall, shelf, 0.0, self.bottom, self.top),
            _ => prism(&self.part.wall, self.part.hole.as_deref(), self.bottom, self.top),
        }
    }

    /// The outline of the stock the operation cuts: the selected contour
    /// (decision DA), else the setup stock.
    pub fn stock_outline(&self) -> Vec<P2> {
        let ((x0, y0), (x1, y1)) = self.stock;
        self.contour.clone().unwrap_or_else(|| rect(x0, y0, x1, y1))
    }

    /// The loops that bound the part beside the cut.
    pub fn walls(&self) -> Vec<&[P2]> {
        std::iter::once(&self.part.wall[..]).chain(self.part.hole.as_deref()).collect()
    }

    /// Is `p` in the part's material beside the cut?
    pub fn in_wall(&self, p: P2) -> bool {
        inside(&self.part.wall, p) && !self.part.hole.as_deref().is_some_and(|h| inside(h, p))
    }

    /// Is `p` in the area the picks ask to clear (the stock's outline not
    /// read)?
    pub fn picked(&self, p: P2) -> bool {
        self.picks.iter().any(|k| {
            let l = match k.at {
                Loop::Outline => Some(&self.part.wall),
                Loop::Hole => self.part.hole.as_ref(),
                Loop::Shelf => self.part.shelf.as_ref(),
            };
            l.is_some_and(|l| inside(l, p) == (k.side == MachiningSide::Inside))
        })
    }

    /// Must a descent at `p` go down in air? Everywhere but in a closed
    /// pocket: there the tool has no way in but through the stock.
    pub fn air_owed(&self, p: P2) -> bool {
        !self.part.hole.as_deref().is_some_and(|h| inside(h, p))
    }
}

/// The seven-sided part of ACC-2, ACC-3 and ACC-3b, 60 x 60 over all.
fn heptagon() -> Vec<P2> {
    vec![(30.0, 0.0), (18.0, 26.0), (-10.0, 30.0), (-30.0, 12.0), (-28.0, -16.0), (-6.0, -30.0), (20.0, -24.0)]
}

/// ACC-1: a ring in square stock; the hole Inside and the outline Outside
/// in one operation. The hole takes a helix in material, the outside air.
pub fn acc1() -> Fixture {
    let mut f = Fixture::new("ACC-1", "ring, hole Inside + outline Outside, one operation", circle((0.0, 0.0), 34.0, 72), 48.0);
    f.part.hole = Some(circle((0.0, 0.0), 17.0, 72));
    f.picks.insert(0, LoopPick { at: Loop::Hole, side: MachiningSide::Inside });
    f
}

/// ACC-2: a solid polygon in square stock, the outline Outside, no hole.
pub fn acc2() -> Fixture {
    Fixture::new("ACC-2", "solid polygon in square stock, outline Outside", heptagon(), 44.0)
}

/// ACC-3: ACC-2 with a selected stock contour 2 mm outside the part.
pub fn acc3() -> Fixture {
    Fixture { id: "ACC-3", what: "ACC-2 with a selected stock contour 2 mm outside the part", contour: Some(offset_convex(&heptagon(), 2.0)), ..acc2() }
}

/// ACC-3b (A4): ACC-2 in a setup stock only 2 mm past the part per side.
pub fn acc3b2() -> Fixture {
    Fixture::new("ACC-3b/2", "ACC-2, setup stock 2 mm per side", heptagon(), 32.0)
}

/// ACC-3b (A4): the same, 3 mm per side.
pub fn acc3b3() -> Fixture {
    Fixture::new("ACC-3b/3", "ACC-2, setup stock 3 mm per side", heptagon(), 33.0)
}

/// ACC-4: an L outline whose inside corner is sharp (minimum radius).
pub fn acc4() -> Fixture {
    let l = vec![(-30.0, -30.0), (30.0, -30.0), (30.0, -5.0), (-5.0, -5.0), (-5.0, 30.0), (-30.0, 30.0)];
    Fixture::new("ACC-4", "L outline with a sharp inside corner, Outside", l, 44.0)
}

/// ACC-5: an open shelf, a step on a block: open at +X and -Y, walled at
/// -X and +Y, the wall with a round r 12 inside corner and a round r 8 bump
/// (both tessellated as a mesh is), 20 levels of 1 mm.
pub fn acc5() -> Fixture {
    let mut wall = vec![(-45.0, 35.0), (-45.0, -35.0), (-20.0, -35.0)];
    wall.extend(arc((-8.0, 0.0), 12.0, 180.0, 90.0, 24));
    wall.extend(arc((20.0, 12.0), 8.0, 180.0, 360.0, 48));
    wall.extend([(45.0, 12.0), (45.0, 35.0)]);
    let mut shelf: Vec<P2> = vec![(-20.0, -35.0), (45.0, -35.0)];
    shelf.extend(wall[3..wall.len() - 1].iter().rev());
    assert!(area(&wall) > 0.0 && area(&shelf) > 0.0, "counter-clockwise");
    let mut f = Fixture::new("ACC-5", "open shelf, step on a block, open on two sides, 20 levels", wall, 45.0);
    f.part.shelf = Some(shelf);
    f.part.base = Some(vec![(-45.0, 35.0), (-45.0, -35.0), (-20.0, -35.0), (45.0, -35.0), (45.0, 12.0), (45.0, 35.0)]);
    f.stock = ((-45.0, -35.0), (45.0, 35.0));
    f.picks = vec![LoopPick { at: Loop::Shelf, side: MachiningSide::Inside }];
    (f.top, f.bottom, f.stepdown) = (25.0, 5.0, 1.0);
    f
}

/// ACC-6 (DD5), floor finishing: the boss of ACC-2 on a plate, its walls at
/// size, one level of a 0.2 mm skin over the floor, which runs out to the
/// stock's edge all round.
pub fn acc6() -> Fixture {
    let floor = rect(-44.0, -44.0, 44.0, 44.0);
    let mut f = Fixture::new("ACC-6", "floor finishing round a boss, 0.2 mm skin, open all round", heptagon(), 44.0);
    (f.part.shelf, f.part.base) = (Some(floor.clone()), Some(floor));
    f.picks = vec![LoopPick { at: Loop::Shelf, side: MachiningSide::Inside }];
    f.rough = Some(Rough { skin: 0.2, side: 0.0 });
    (f.top, f.bottom, f.stepdown) = (15.0, 5.0, 10.0);
    f
}

/// ACC-6 (DD5), closed: the floor of a pocket with round corners, a 0.2 mm
/// skin on it and 0.3 mm left on its wall.
pub fn acc6c() -> Fixture {
    let (x, y, r) = (30.0, 20.0, 8.0);
    let pocket: Vec<P2> = [(x - r, y - r, 0.0), (r - x, y - r, 90.0), (r - x, r - y, 180.0), (x - r, r - y, 270.0)].into_iter().flat_map(|(cx, cy, a)| arc((cx, cy), r, a, a + 90.0, 12)).collect();
    let mut f = Fixture { part: Part { wall: rect(-40.0, -30.0, 40.0, 30.0), hole: Some(pocket), shelf: None, base: None }, ..acc6() };
    (f.id, f.what) = ("ACC-6c", "floor finishing in a pocket, 0.2 mm skin, 0.3 mm on the wall");
    (f.part.shelf, f.part.base) = (f.part.hole.clone(), Some(f.part.wall.clone()));
    f.stock = ((-40.0, -30.0), (40.0, 30.0));
    f.rough = Some(Rough { skin: 0.2, side: 0.3 });
    f
}

/// ACC-3c (A4): a near-square part in a setup stock 2 mm past it all round,
/// no contour: the whole cut is a band under the tool's radius.
pub fn acc3c() -> Fixture {
    let mut f = Fixture::new("ACC-3c", "60 x 58 block, setup stock 2 mm all round", rect(-30.0, -29.0, 30.0, 29.0), 32.0);
    f.stock = ((-32.0, -31.0), (32.0, 31.0));
    f
}

/// ACC-2s: ACC-2 with 0.3 mm of stock to leave on the wall.
pub fn acc2s() -> Fixture {
    Fixture { id: "ACC-2s", what: "ACC-2 with 0.3 mm of stock to leave", leave: 0.3, ..acc2() }
}

/// ACC-7: an outside wall that curves all the way, in a selected stock
/// contour that curves with it 3 mm outside.
pub fn acc7() -> Fixture {
    let lobed: Vec<P2> = (0..120).map(|k| f64::from(k) * std::f64::consts::TAU / 120.0).map(|a| (26.0 + 2.0 * (3.0 * a).cos(), a)).map(|(r, a)| (r * a.cos(), r * a.sin())).collect();
    let contour = Some(offset_convex(&lobed, 3.0));
    Fixture { contour, ..Fixture::new("ACC-7", "curved outside wall, curved stock contour 3 mm outside", lobed, 40.0) }
}

pub fn all() -> Vec<Fixture> {
    vec![acc1(), acc2(), acc2s(), acc3(), acc3b2(), acc3b3(), acc3c(), acc4(), acc5(), acc6(), acc6c(), acc7()]
}
