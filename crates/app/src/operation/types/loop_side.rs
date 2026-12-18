//! The machined side of each picked loop of a 2D Adaptive, and its stock
//! contour: a loop set to Inside clears what it encloses (what every
//! operation before this did), a loop set to Outside clears from the loop
//! out to the stock contour. The sides may be mixed in one operation.
//! Plain data only; the region law is `operation::loop_region`.
//!
//! Provenance: our own design notes (`docs/decisions/adaptive-loop-side.md`);
//! "machine inside or outside a profile" is general 2D machining practice.
//! No vendor material consulted.

use super::sel::{FeatureSel, GeoSel};

/// Which side of a picked loop is machined.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum LoopSide {
    /// The area the loop encloses, less the part standing in it.
    #[default]
    Inside,
    /// The stock round the loop, out to the stock contour; all that the
    /// loop encloses is kept.
    Outside,
}

impl LoopSide {
    #[must_use]
    pub const fn word(self) -> &'static str {
        match self {
            Self::Inside => "inside",
            Self::Outside => "outside",
        }
    }

    /// The other side: what the flip toggle sets.
    #[must_use]
    pub const fn flipped(self) -> Self {
        match self {
            Self::Inside => Self::Outside,
            Self::Outside => Self::Inside,
        }
    }
}

/// The side of one pick of the operation's selection (a model edge loop or
/// run, a face's boundary, a sketch chain or layer).
#[derive(Clone, Debug, PartialEq)]
pub struct LoopSideRow {
    pub pick: GeoSel,
    pub side: LoopSide,
}

/// Which side of a picked open chain is stock, looking along the chain
/// from its first to its last point. Closed loops and faces have an inside
/// and take no side.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum StockSide {
    #[default]
    Left,
    Right,
}

impl StockSide {
    #[must_use]
    pub const fn word(self) -> &'static str {
        match self {
            Self::Left => "left",
            Self::Right => "right",
        }
    }

    /// The other side: what the flip toggle sets.
    #[must_use]
    pub const fn flipped(self) -> Self {
        match self {
            Self::Left => Self::Right,
            Self::Right => Self::Left,
        }
    }
}

/// One declared outline of the stock.
#[derive(Clone, Debug, PartialEq)]
pub enum StockContour {
    /// The setup stock's outline, said by the user.
    StockOutline,
    /// One picked contour: a closed loop, face or sketch chain (the stock is
    /// what it encloses), or an open chain that `side` says the stock lies on,
    /// closed by running its ends on along their tangents to the stock
    /// outline. The edge runs of one loop or chain are the picks of one
    /// contour. They may be on any model or drawing, not only the machined one.
    Picked { picks: Vec<GeoSel>, side: StockSide },
}

impl StockContour {
    /// The word of the project file and the MCP surface.
    #[must_use]
    pub const fn key(&self) -> &'static str {
        match self {
            Self::StockOutline => "stock_outline",
            Self::Picked { .. } => "picked",
        }
    }

    /// The picks of a picked contour.
    #[must_use]
    pub fn picks(&self) -> &[GeoSel] {
        match self {
            Self::Picked { picks, .. } => picks,
            Self::StockOutline => &[],
        }
    }
}

/// The sides and the stock contour of a 2D Adaptive. `Default` is every
/// earlier operation: each pick Inside, no stock contour chosen.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AdaptiveLoops {
    /// A pick with no row is Inside.
    pub sides: Vec<LoopSideRow>,
    /// The declared stock outlines; their union is the stock. Empty is
    /// "not chosen": the setup stock's outline is assumed, and said.
    pub stock_contour: Vec<StockContour>,
}

impl AdaptiveLoops {
    /// The side of `pick`.
    #[must_use]
    pub fn side_of(&self, pick: &GeoSel) -> LoopSide {
        self.sides.iter().find(|r| r.pick == *pick).map_or(LoopSide::Inside, |r| r.side)
    }

    /// Set the side of `pick`. Inside is the default and keeps no row, so
    /// a loop flipped there and back leaves the operation as it was.
    pub fn set_side(&mut self, pick: &GeoSel, side: LoopSide) {
        self.sides.retain(|r| r.pick != *pick);
        if side == LoopSide::Outside {
            self.sides.push(LoopSideRow { pick: pick.clone(), side });
        }
    }

    /// Some pick is machined on its Outside.
    #[must_use]
    pub fn any_outside(&self) -> bool {
        self.sides.iter().any(|r| r.side == LoopSide::Outside)
    }

    /// Some contour is a picked one: the stock is what the user declared,
    /// not the setup's stock body.
    #[must_use]
    pub fn stock_declared(&self) -> bool {
        self.stock_contour.iter().any(|c| matches!(c, StockContour::Picked { .. }))
    }

    /// The picked contours, in the order declared.
    pub fn picked(&self) -> impl Iterator<Item = (&[GeoSel], StockSide)> {
        self.stock_contour.iter().filter_map(|c| match c {
            StockContour::Picked { picks, side } => Some((picks.as_slice(), *side)),
            StockContour::StockOutline => None,
        })
    }

    /// The setup stock is assumed to be the stock contour: some loop is
    /// Outside and the user chose no contour.
    #[must_use]
    pub fn setup_stock_assumed(&self) -> bool {
        self.any_outside() && self.stock_contour.is_empty()
    }

    /// Drop the rows of the picks that left the selection.
    pub fn keep_picks(&mut self, picks: &[GeoSel]) {
        self.sides.retain(|r| picks.contains(&r.pick));
    }

    /// Well-formed on its own: one row for each pick, each on a feature
    /// that can bound an area, each stock contour named one time.
    #[must_use]
    pub fn is_sane(&self) -> bool {
        self.sides.iter().enumerate().all(|(i, r)| {
            !r.pick.entity.is_empty()
                && !matches!(r.pick.feature, FeatureSel::Vertex(_))
                && !self.sides[..i].iter().any(|p| p.pick == r.pick)
        }) && self.stock_contour.iter().enumerate().all(|(i, c)| {
            let same = |p: &StockContour| p == c || (!c.picks().is_empty() && p.picks() == c.picks());
            let picked = matches!(c, StockContour::Picked { .. });
            !self.stock_contour[..i].iter().any(same)
                && (!picked || !c.picks().is_empty())
                && c.picks().iter().all(|g| !g.entity.is_empty() && !matches!(g.feature, FeatureSel::Vertex(_)))
        })
    }
}
