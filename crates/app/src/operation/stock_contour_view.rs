//! What the page and the viewport say of a 2D Adaptive's picked stock
//! contours: each as outlines in the setup's XY, or the name of why it does
//! not resolve; and the digest term that moves the stamp when a picked
//! model or drawing moves. A still frame asks the memo, not the walk.
//! Provenance: our own display design (`loop_side_viz`, `selection_memo`);
//! no vendor material consulted.

use std::cell::RefCell;
use std::hash::{DefaultHasher, Hash, Hasher};

use super::*;

/// One picked contour as the page lists it.
#[derive(Clone, Debug, PartialEq)]
pub struct StockContourRow {
    /// The pick's name for the list.
    pub label: String,
    /// An open chain closed along its end tangents: its stock side counts.
    pub open: bool,
    /// The closed outlines of the region, empty when refused.
    pub outlines: Vec<Vec<Point2>>,
    /// Why it cannot work, by name.
    pub refusal: Option<String>,
}

thread_local! {
    static MEMO: RefCell<Vec<(u64, Vec<StockContourRow>)>> = const { RefCell::new(Vec::new()) };
}

const CAP: usize = 4;

/// One row for each picked stock contour of `params`, in the order declared
/// (empty on every other kind and where nothing is picked).
#[must_use]
pub fn stock_contour_rows(world: &World, setup: Option<&str>, params: &OpParams) -> Vec<StockContourRow> {
    let (OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. } | OpParams::Adaptive3D { loops, .. }) = params else { return Vec::new() };
    if !loops.stock_declared() {
        return Vec::new();
    }
    let mut h = DefaultHasher::new();
    if digest(world, setup, loops, &mut h).is_none() {
        return fresh(world, setup, params, loops);
    }
    h.write_u64(stock_sig(world, setup));
    h.write_u64(units_key(world));
    let key = h.finish();
    if let Some(hit) = MEMO.with(|m| m.borrow().iter().find(|(k, _)| *k == key).map(|(_, r)| r.clone())) {
        return hit;
    }
    let rows = fresh(world, setup, params, loops);
    MEMO.with(|m| {
        let mut m = m.borrow_mut();
        if m.len() >= CAP {
            m.remove(0);
        }
        m.push((key, rows.clone()));
    });
    rows
}

fn units_key(world: &World) -> u64 {
    let mut h = DefaultHasher::new();
    format!("{:?}", crate::units::of(world)).hash(&mut h);
    h.finish()
}

fn stock_sig(world: &World, setup: Option<&str>) -> u64 {
    model::find_by_name(world, &crate::setup::stock_entity_name(world, setup))
        .and_then(|e| model::geometry_signature(world, &e))
        .unwrap_or(0)
}

/// The pick's name for the list: its first run, and how many there are.
pub(super) fn label_of(world: &World, picks: &[GeoSel]) -> String {
    match picks {
        [] => "an empty contour".to_owned(),
        [one] => crate::pick::geo_label(world, one),
        [first, rest @ ..] => format!("{} and {} more", crate::pick::geo_label(world, first), rest.len()),
    }
}

fn fresh(world: &World, setup: Option<&str>, params: &OpParams, loops: &AdaptiveLoops) -> Vec<StockContourRow> {
    let stock = super::stock_contour::facets(world, setup);
    let each = super::stock_contour_pick::each(world, setup, params, loops, stock.as_deref());
    loops
        .picked()
        .zip(each)
        .map(|((picks, _), one)| {
            let label = label_of(world, picks);
            match one {
                Ok(r) => StockContourRow { label, open: r.open, outlines: r.region.loops().iter().map(|l| l.points().to_vec()).collect(), refusal: None },
                Err(e) => StockContourRow { label, open: false, outlines: Vec::new(), refusal: Some(match e {
                    GenError::Invalid(m) | GenError::Empty(m) => m,
                    other => other.to_string(),
                }) },
            }
        })
        .collect()
}

/// The stamp's term of the picked contours: the picks, the side, and the
/// pose and geometry of each picked model or drawing. `None`: one has no
/// geometry to digest, so the stamp does not resolve. Nothing is written
/// where no contour is picked, so every earlier operation keeps its digest.
pub(super) fn digest(world: &World, setup: Option<&str>, loops: &AdaptiveLoops, h: &mut DefaultHasher) -> Option<()> {
    if !loops.stock_declared() {
        return Some(());
    }
    h.write(b"adaptive-stock-picked");
    for (picks, side) in loops.picked() {
        h.write_usize(picks.len());
        side.hash(h);
        for pick in picks {
            pick.entity.hash(h);
            pick.feature.hash(h);
            pose_and_shape(world, setup, &pick.entity, h)?;
        }
    }
    Some(())
}

fn pose_and_shape(world: &World, setup: Option<&str>, name: &str, h: &mut DefaultHasher) -> Option<()> {
    let e = model::find_by_name(world, name)?;
    let w = |h: &mut DefaultHasher, v: f64| h.write(&v.to_bits().to_le_bytes());
    if let Some(sketch) = crate::sketch::sketch_of(world, &e) {
        let pose = crate::sketch::world_pose(world, &e)?;
        for v in [pose.pos.x, pose.pos.y, pose.pos.z, pose.rot[0], pose.rot[1], pose.rot[2], pose.rot[3]] {
            w(h, v);
        }
        h.write_u64(sketch.data.primitive_signature());
    } else {
        let loc = crate::setup_align::pose_in(world, &e, setup).unwrap_or_default();
        for v in [loc.pos.x, loc.pos.y, loc.pos.z, loc.rot[0], loc.rot[1], loc.rot[2], loc.rot[3]] {
            w(h, v);
        }
        h.write_u64(model::geometry_signature(world, &e)?);
    }
    Some(())
}
