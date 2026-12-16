//! The lifetime of a 2D Adaptive's loop side rows at the pick, edit and
//! generation doors: a row speaks of a pick of the operation, or it is
//! refused by name. A row that names nothing would let a loop the user set
//! to Outside be cut on its Inside.
//! Provenance: our own per-chain override doors (`contour_chain_rows`).

use flecs_ecs::prelude::World;

use super::{GeoSel, LoopSideRow, OpParams, SrcRef};

fn picks(src: &SrcRef) -> &[GeoSel] {
    match src {
        SrcRef::Selection(items) => items,
        SrcRef::Stock | SrcRef::Entity(_) => &[],
    }
}

/// The first row that speaks of no pick of `src`, said by its name.
pub(super) fn orphan(world: &World, src: &SrcRef, rows: &[LoopSideRow]) -> Option<String> {
    let row = rows.iter().find(|r| !picks(src).contains(&r.pick))?;
    Some(format!(
        "{} (entity '{}', {}) is set to {} but is not a pick of this operation - pick the loop again, then set its side",
        crate::pick::geo_label(world, &row.pick),
        row.pick.entity,
        row.pick.feature,
        row.side.word()
    ))
}

/// The refusal of the whole operation's rows.
pub(super) fn refusal(world: &World, src: &SrcRef, params: &OpParams) -> Option<String> {
    let (OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. }) = params else { return None };
    orphan(world, src, &loops.sides)
}

/// The rows that an edit brings: a row that it did not change cannot hold
/// an edit of some other parameter.
pub(super) fn edit_refusal(world: &World, src: &SrcRef, params: &OpParams, prev: &OpParams) -> Option<String> {
    let (OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. }) = params else { return None };
    let old = match prev {
        OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. } => loops.sides.as_slice(),
        _ => &[],
    };
    let new: Vec<LoopSideRow> = loops.sides.iter().filter(|r| !old.contains(r)).cloned().collect();
    orphan(world, src, &new)
}

/// One pick named with both sides in one command: refused, so that neither
/// side wins by its place in the list.
pub(crate) fn conflict(world: &World, rows: &[LoopSideRow]) -> Option<String> {
    let twice = rows.iter().enumerate().find(|(i, r)| rows[..*i].iter().any(|p| p.pick == r.pick && p.side != r.side))?.1;
    Some(format!(
        "{} (entity '{}', {}) is set to both inside and outside - give it one side",
        crate::pick::geo_label(world, &twice.pick),
        twice.pick.entity,
        twice.pick.feature
    ))
}

/// A re-pick drops the rows of the picks that left, in the same command.
pub(crate) fn reconcile(src: &SrcRef, params: &mut OpParams) {
    if let OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. } = params {
        loops.keep_picks(picks(src));
    }
}
