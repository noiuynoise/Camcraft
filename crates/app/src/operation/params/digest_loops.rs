//! The digest of a 2D Adaptive's loop sides and stock contour.
//! Provenance: our own staleness model (`stamp`); no vendor material.

/// The loop sides and the stock contour of a 2D Adaptive: written only when
/// a loop is Outside, so every earlier operation (and one whose rows all
/// say Inside, which cuts the same path) keeps its digest.
pub(super) fn write_loops(l: &crate::operation::AdaptiveLoops, h: &mut std::hash::DefaultHasher) {
    use std::hash::{Hash, Hasher};
    if !l.any_outside() {
        // No Outside loop: only a picked contour changes what is read.
        for (picks, side) in l.picked() {
            write_picked(picks, side, h);
        }
        return;
    }
    h.write(b"adaptive-loop-side");
    for r in l.sides.iter().filter(|r| r.side == crate::operation::LoopSide::Outside) {
        r.pick.entity.hash(h);
        r.pick.feature.hash(h);
    }
    h.write_usize(l.stock_contour.len());
    for c in &l.stock_contour {
        match c {
            // The bytes of the one value this list held before picks joined it.
            crate::operation::StockContour::StockOutline => Earlier::StockOutline.hash(h),
            crate::operation::StockContour::Picked { picks, side } => write_picked(picks, *side, h),
        }
    }
}

#[derive(Hash)]
enum Earlier {
    StockOutline,
}

fn write_picked(picks: &[crate::operation::GeoSel], side: crate::operation::StockSide, h: &mut std::hash::DefaultHasher) {
    use std::hash::{Hash, Hasher};
    h.write(b"adaptive-stock-picked");
    h.write_usize(picks.len());
    for g in picks {
        g.entity.hash(h);
        g.feature.hash(h);
    }
    side.hash(h);
}
