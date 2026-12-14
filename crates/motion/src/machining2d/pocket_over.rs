//! The body of every planar pocket over a known cutter-centre area (split
//! from `pocket.rs`): the strategy chosen, the passes planned or handed
//! in, then emitted - provenance as `pocket.rs`.

use crate::cl::{PathBuilder, Toolpath};
use crate::geo2d::Region;
use crate::geometry::Point3;

use crate::machining3d::LevelSeam;
use super::corner_relief::ResolvedRelief;
use super::face::GenError;
use super::arcs::ARC_FIT_TOL;
use super::level_rings::ring_plan;
use super::pass_start::{PassStart, StartSide};
use super::pocket_emit::{PocketWalks, emit_pocket_passes};
use super::pocket_zigzag::rest_passes;
use super::predrilled::PreHole;
use super::pocket_strategy::PocketStrategy;
use super::pocket::PocketParams;

/// The pocket passes over a given cutter-center area: [`pocket`]'s body
/// once the area is known, shared with rest machining (`rest2d`, #1446),
/// whose area is the part of the pocket's own that touches the rest
/// material. `center` must lie inside `region` eroded by the tool radius
/// plus the stock to leave; `notes` are said first on the path.
/// `hold_crossings` holds every fitted arc to the crossing law on the
/// posted path (`arc_cross`): rest areas have thin horns where two
/// fitted arcs can cross within tolerance. `holes` are the proved
/// pre-drilled entries (#1449; rest machining passes none).
#[allow(clippy::too_many_arguments)] // the body of every planar pocket: area, plan inputs and the #3316 pass start, with its #3355 stock outline, threaded once
pub(super) fn pocket_over_with_relief(
    region: &Region,
    center: &Region,
    p: &PocketParams,
    notes: Vec<String>,
    hold_crossings: bool,
    holes: &[PreHole],
    corner_reliefs: &[ResolvedRelief],
    side: &StartSide,
    seam: &LevelSeam,
) -> Result<Toolpath, GenError> {
    pocket_over_planned(region, center, p, notes, hold_crossings, holes, corner_reliefs, side, seam, None)
}

/// [`pocket_over_with_relief`]; `pre`: an Adaptive plan made already,
/// with the open centre area its moves keep to (the Trochoidal method's
/// zone plan, #6102), posted in place of the one planned here.
#[allow(clippy::too_many_arguments)] // [`pocket_over_with_relief`]'s, and the plan made already
pub(super) fn pocket_over_planned(
    region: &Region,
    center: &Region,
    p: &PocketParams,
    notes: Vec<String>,
    hold_crossings: bool,
    holes: &[PreHole],
    corner_reliefs: &[ResolvedRelief],
    side: &StartSide,
    seam: &LevelSeam,
    pre: Option<(super::pocket_hsm::Planned, Region)>,
) -> Result<Toolpath, GenError> {
    pocket_over_opened(region, center, p, notes, hold_crossings, holes, corner_reliefs, side, seam, pre).map(|(path, _)| path)
}

/// [`pocket_over_planned`] with the open centre area of a zone plan from
/// the air (`Some`), the area its moves keep to past the region's open
/// edge; `None` for every other plan.
#[allow(clippy::too_many_arguments)] // [`pocket_over_planned`]'s
pub(super) fn pocket_over_opened(
    region: &Region,
    center: &Region,
    p: &PocketParams,
    notes: Vec<String>,
    hold_crossings: bool,
    holes: &[PreHole],
    corner_reliefs: &[ResolvedRelief],
    side: &StartSide,
    seam: &LevelSeam,
    pre: Option<(super::pocket_hsm::Planned, Region)>,
) -> Result<(Toolpath, Option<Region>), GenError> {
    // Auto commits to a shape here, from the region's own outline - the
    // outermost loop (largest area; holes and islands never decide the
    // pocket's strategy). The panel quotes the same law on the same
    // points, so what was cut is what was said.
    let strategy = match p.strategy {
        PocketStrategy::Auto => {
            let outer = region
                .loops()
                .iter()
                .max_by(|a, b| a.area().abs().total_cmp(&b.area().abs()))
                .map(|l| l.points())
                .unwrap_or(&[]);
            p.strategy.resolve(outer, p.stepover, p.tool_diameter, ARC_FIT_TOL)
        }
        s => s,
    };
    let mut b = PathBuilder::approached(Point3::new(0.0, 0.0, p.clearance_z));
    notes.into_iter().for_each(|n| b.note(n));
    // #3744: Auto round a part picks Inside or Outside of the one ring
    // set here, so the rings, the links and the entry read one side.
    let asked = side.start;
    let side = &super::ring_side::resolve(center, strategy, p.tool_diameter * 0.5, side)?;
    // The HSM plan may choose where its entry stands (`pocket_hsm`); a
    // proved hole seats it, or no hole is handed on (`adaptive_predrilled`).
    let mut holes = holes;
    let mut open = None;
    let (mut passes, strategy, room, joins) = match strategy {
        PocketStrategy::Adaptive => {
            let ((passes, notes, s, room, joins), air) = match pre {
                Some((planned, air)) => (planned, Some(air)),
                None => {
                    let (planned, served) =
                        super::adaptive_predrilled::passes_from(region, center, p, "this pocket", side, holes)?;
                    holes = served;
                    // #5568: an Outside area open past the stock edge,
                    // refused the air start above, is planned by zones from
                    // the air; its moves keep to its open centre area, the
                    // emitter's too.
                    super::pocket_air_seat::instead(region, p, side, planned)?
                }
            };
            if air.is_some() {
                (holes, open) = (&[], air);
            }
            notes.into_iter().for_each(|n| b.note(n));
            (passes, s, room, joins)
        }
        s => {
            let (passes, notes) = ring_plan(region, center, p, s, side)?;
            notes.into_iter().for_each(|n| b.note(n));
            (passes, s, None, Vec::new())
        }
    };
    let opened = open.clone();
    let center = open.as_ref().unwrap_or(center);
    // #5671: the helix of an Adaptive entry leaves a ramp ring; its pitch
    // keeps the lap that cuts the ring inside the planner's own load cap.
    let pitched = super::adaptive_helix_pitch::capped(p, strategy)?;
    let p = match &pitched {
        Some((held, note)) => {
            b.note(note.clone());
            held
        }
        None => p,
    };
    // #3021: rows alone leave a cusp between row ends on every wall and
    // island; each Zigzag pocket closes with the area's boundary rings.
    // A blended row turn can cross a ring, so the blends obey the
    // crossing law as the rest pocket's do.
    let zigzag = strategy == PocketStrategy::Zigzag;
    if zigzag {
        passes = rest_passes(center, p.tiling_step(), p.climb)?;
        // #3354: rows have no inside or outside; say so by name.
        if side.start != PassStart::Auto {
            b.note(super::pass_start::PASS_START_ZIGZAG_NOTE.to_owned());
        }
    }
    // The arc leads of the 2D Adaptive operation, on its finished plan.
    let mut leads = Vec::new();
    let mut joins = joins;
    if let Some(ask) = super::pocket_leads::asked(p).filter(|_| p.strategy == PocketStrategy::Adaptive) {
        if strategy == PocketStrategy::Adaptive {
            (passes, joins, leads) = super::pocket_leads::put(&mut b, (passes, joins), &ask, p, center, room.as_ref(), side.stock.as_ref())?;
        } else {
            b.note(super::pocket_leads::none_taken("Offset rings", passes.len()));
        }
    }
    let hold_crossings = hold_crossings || zigzag;
    // #3746: a start-side ring plan round a part enters from the air
    // outside the stock box.
    let air = super::air_entry::AirRoom::for_side(side, strategy, center, p.tool_diameter * 0.5, p.links.approach.approach_distance);
    // #3884: a selected Arc on an Outside ring pass with no air room is
    // refused by name (no automatic ramp or helix).
    // An Adaptive op on its ring fallback too (#3884 review).
    let rings = matches!(strategy, PocketStrategy::Waterline | PocketStrategy::OffsetRings);
    super::entry_warn::refuse_outside_arc(asked, p.entry, rings, air.is_some())?;
    // #3748: the user's Inside or Outside with a lead-in other than Arc:
    // used as selected, named. #3884: the air room is not the gate.
    // Not for an Adaptive op on its ring fallback: its page has no advice.
    if rings
        && p.strategy != PocketStrategy::Adaptive
        && let Some(n) = super::pass_start::entry_advice_note(asked, p.entry)
    {
        b.note_once(&n);
    }
    emit_pocket_passes(
        b,
        p,
        PocketWalks {
            center,
            links_center: center,
            strategy,
            passes,
            room,
            joins,
            leads,
            hold_crossings,
            holes,
            corner_reliefs,
            cleared_links: side.start != PassStart::Auto,
            ring_links: match side.start {
                PassStart::Auto => None,
                _ => super::ring_links::for_side(side, strategy, p.tool_diameter * 0.5, None)?,
            },
            air,
            seam: *seam,
        },
    )
    .map(|path| (path, opened))
}
