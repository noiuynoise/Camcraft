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

/// One declared outline of the stock, for the loops set to Outside. Only
/// the setup stock's own outline can be chosen yet; an area and an open
/// chain with a stock side join this list without a change of its shape.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum StockContour {
    /// The setup stock's outline, said by the user.
    StockOutline,
}

impl StockContour {
    /// The word of the project file and the MCP surface.
    #[must_use]
    pub const fn key(self) -> &'static str {
        match self {
            Self::StockOutline => "stock_outline",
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
        }) && self.stock_contour.iter().enumerate().all(|(i, c)| !self.stock_contour[..i].contains(c))
    }
}
