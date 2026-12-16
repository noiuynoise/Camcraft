//! The region of a 2D Adaptive with a loop set to Outside: the picks read
//! one by one with their side, the area law of `loop_paint`, then the part
//! standing in it taken out at every plane the ladder cuts - the same
//! island law as every pocket (`area::minus_standing`), read from every
//! part of the setup, because the area reaches past the picked one.
//! With no Outside loop this file answers nothing and the region is built
//! as it always was.
//!
//! Provenance: our own design (`docs/decisions/adaptive-loop-side.md`). No
//! vendor material consulted.

use std::cell::RefCell;

use super::loop_paint::{Piece, TOUCH_AREA, paint};
use super::pocket_memo::Answer;
use super::*;
use crate::units::{self, Unit};

/// Everything the region is made of. Compared whole, so a kept answer is
/// the answer a new walk gives (the law of `pocket_memo`: the viewport asks
/// on every frame).
#[derive(Clone, PartialEq)]
struct Input {
    pieces: Vec<Piece>,
    loops: AdaptiveLoops,
    stock: Option<Vec<Triangle>>,
    /// The region of each picked stock contour (`stock_contour_pick`).
    picked: Vec<Region>,
    parts: Vec<Triangle>,
    /// `None`: a height does not resolve; the generator refuses it by name.
    planes: Option<Vec<f64>>,
    unit: Unit,
}

/// The sided region, and if it was read off the setup stock's outline.
pub(super) struct SidedRegion {
    pub(super) region: Region,
    pub(super) around_stock: bool,
}

thread_local! {
    static MEMO: RefCell<Vec<(Input, Answer, bool)>> = const { RefCell::new(Vec::new()) };
}

/// How many inputs the memo remembers (each holds the parts' facets).
const CAP: usize = 4;

/// Does `op` state an Outside loop?
#[must_use]
pub(super) fn has_outside(params: &OpParams) -> bool {
    matches!(params, OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. } if loops.any_outside())
}

/// The region of `op` by the sides of its loops; `None` where no loop is
/// set to Outside.
pub(super) fn of_op(world: &World, op: &Operation) -> Option<Result<SidedRegion, GenError>> {
    let (OpParams::Adaptive2D { loops, .. } | OpParams::SteeredAdaptive2D { loops, .. }) = &op.params else { return None };
    let SrcRef::Selection(items) = &op.src else { return None };
    loops.any_outside().then(|| resolve(world, op, items, loops))
}

fn resolve(world: &World, op: &Operation, items: &[GeoSel], loops: &AdaptiveLoops) -> Result<SidedRegion, GenError> {
    if let Some(why) = area_refusal(&op.area) {
        return Err(GenError::Invalid(why));
    }
    let input = input_of(world, op.setup.as_deref(), &op.src, items, &op.params, loops)?;
    let hit = MEMO.with(|m| {
        let mut m = m.borrow_mut();
        let i = m.iter().position(|(k, ..)| *k == input)?;
        let entry = m.remove(i);
        let kept = (entry.1.clone(), entry.2);
        m.push(entry);
        Some(kept)
    });
    if let Some((answer, around_stock)) = hit {
        return answer.into_result().map(|region| SidedRegion { region, around_stock });
    }
    let made = solve(&input);
    let around_stock = made.as_ref().is_ok_and(|s| s.around_stock);
    if let Some(answer) = Answer::of(made.as_ref().map(|s| &s.region)) {
        MEMO.with(|m| {
            let mut m = m.borrow_mut();
            if m.len() >= CAP {
                m.remove(0);
            }
            m.push((input, answer, around_stock));
        });
    }
    made
}

/// Boundary settings that answer the same question as a loop's side.
fn area_refusal(area: &AreaControls) -> Option<String> {
    let what = match area.containment {
        Some(Containment::On) => "Containment On",
        Some(Containment::Outside) => "Containment Outside",
        _ if area.open.is_some() => "an open boundary",
        _ => return None,
    };
    Some(format!(
        "{what} in the Boundary settings cannot be combined with a loop set to Outside: the side of the loop already says where the tool goes - reset it, or set the loops to Inside"
    ))
}

/// The picks as boundaries with a side, of a drawing or of models.
pub(super) fn pieces_of(
    world: &World,
    setup: Option<&str>,
    src: &SrcRef,
    items: &[GeoSel],
    params: &OpParams,
    loops: &AdaptiveLoops,
) -> Result<Vec<Piece>, GenError> {
    if super::area_sketch::is_sketch_area(world, src, params) {
        super::area_sketch::sided_pieces(world, src, items, params, loops)
    } else {
        super::loop_picks::pieces(world, setup, items, params, loops)
    }
}

fn input_of(
    world: &World,
    setup: Option<&str>,
    src: &SrcRef,
    items: &[GeoSel],
    params: &OpParams,
    loops: &AdaptiveLoops,
) -> Result<Input, GenError> {
    let pieces = pieces_of(world, setup, src, items, params, loops)?;
    let parts = if picks_on_part(world, setup, src, params) {
        let mut own = material_of(world, setup, src)?.facets;
        own.extend(super::keep_law::neighbour_parts(world, setup, params, src, true));
        own
    } else {
        super::keep_law::parts_in_stock(world, setup, params, false).0
    };
    let stock = super::stock_contour::facets(world, setup);
    let picked = super::stock_contour_pick::resolve(world, setup, params, loops, stock.as_deref())?;
    Ok(Input {
        planes: planes_of(world, setup, src, params, &parts),
        stock,
        picked,
        unit: units::of(world),
        loops: loops.clone(),
        pieces,
        parts,
    })
}

/// Are the picks on models (the picked parts are material to keep), not on
/// a drawing or on the stock?
fn picks_on_part(world: &World, setup: Option<&str>, src: &SrcRef, params: &OpParams) -> bool {
    let SrcRef::Selection(items) = src else { return false };
    let stock = crate::setup::stock_entity_name(world, setup);
    !super::area_sketch::is_sketch_area(world, src, params) && items.iter().all(|g| g.entity != stock)
}

/// The stamp's term of the parts that the area is cleared round, beside
/// the picked ones (the source's own term). `None`: a part has no geometry
/// to digest, so the stamp does not resolve.
pub(super) fn stamp_parts(
    world: &World,
    setup: Option<&str>,
    src: &SrcRef,
    params: &OpParams,
    h: &mut std::hash::DefaultHasher,
) -> Option<()> {
    use std::hash::Hasher;
    if !has_outside(params) {
        return Some(());
    }
    h.write(b"adaptive-loop-parts");
    for (name, e) in super::keep_law::kept_models(world, setup, params, src, picks_on_part(world, setup, src, params)) {
        h.write_usize(name.len());
        h.write(name.as_bytes());
        let loc = crate::setup_align::pose_in(world, &e, setup).unwrap_or_default();
        for v in [loc.pos.x, loc.pos.y, loc.pos.z, loc.rot[0], loc.rot[1], loc.rot[2], loc.rot[3]] {
            h.write(&v.to_bits().to_le_bytes());
        }
        h.write_u64(model::geometry_signature(world, &e)?);
    }
    Some(())
}

/// The planes the ladder cuts at, as `area::pocket_ladder` reads them.
fn planes_of(world: &World, setup: Option<&str>, src: &SrcRef, params: &OpParams, parts: &[Triangle]) -> Option<Vec<f64>> {
    let (OpParams::Adaptive2D { top_z, bottom_z, stepdown, .. } | OpParams::SteeredAdaptive2D { top_z, bottom_z, stepdown, .. }) = params else { return None };
    let t = resolve_height(world, setup, Some(src), *top_z)?;
    let b = resolve_height(world, setup, Some(src), *bottom_z)?;
    let top = parts.iter().flat_map(|f| [f.a.z, f.b.z, f.c.z]).fold(f64::NEG_INFINITY, f64::max);
    let mt = super::area::stock_top(world, setup, parts, top, None);
    Some(super::area::ladder_planes(t, mt, b, params.ladder_stepdown(t, b, *stepdown)))
}

fn solve(input: &Input) -> Result<SidedRegion, GenError> {
    for p in &input.pieces {
        if p.area.area() <= TOUCH_AREA {
            return Err(GenError::Invalid(format!("{} encloses no area", p.label)));
        }
    }
    let stock = || super::stock_contour::outline(&input.loops, &input.picked, input.stock.as_deref());
    let painted = paint(&input.pieces, stock)?;
    let at = |z: f64| units::len(z, input.unit, 3);
    let enclosed = cleared(&painted.enclosed, input, |z| {
        format!(
            "the part fills the whole of the loops set to Inside at Z {} - Bottom Z sits below the selected pocket's floor; raise Bottom Z to the floor",
            at(z)
        )
    })?;
    let Some(around) = painted.around else {
        if enclosed.area() <= TOUCH_AREA {
            return Err(GenError::Invalid("the sides of the picked loops leave no area to clear".into()));
        }
        return Ok(SidedRegion { region: enclosed, around_stock: false });
    };
    if around.area() <= TOUCH_AREA {
        return Err(GenError::Invalid(
            "nothing of the stock stands outside the loops set to Outside - make the stock larger than the part, or set the loops to Inside".into(),
        ));
    }
    let around = cleared(&around, input, |z| {
        format!(
            "the parts fill the stock outside the loops set to Outside at Z {} - raise Bottom Z, or pick the loop at the level to cut",
            at(z)
        )
    })?;
    let region = if enclosed.is_empty() { around } else { around.union(&enclosed)? };
    Ok(SidedRegion { region, around_stock: true })
}

/// `area` less the part standing in it at each plane.
fn cleared(area: &Region, input: &Input, full: impl Fn(f64) -> String) -> Result<Region, GenError> {
    match &input.planes {
        Some(planes) if !input.parts.is_empty() && !area.is_empty() => {
            Ok(super::area::minus_standing(area, &input.parts, planes, full)?.unwrap_or_else(|| area.clone()))
        }
        _ => Ok(area.clone()),
    }
}
