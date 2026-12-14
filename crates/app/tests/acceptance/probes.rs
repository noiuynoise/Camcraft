//! Today's ways round the features the fixtures ask for, to learn the true
//! state of the engine before they land. A probe is never a pin: it says
//! what a user gets today by the nearest road.
//! Provenance: our own test support; no vendor material consulted.

use super::fixture::Fixture;
use super::lower::{Lowered, flat_face, params, pick};
use camcraft_app::machining2d::{AdaptiveMethod, PassStart};
use camcraft_app::operation::{AreaControls, BoundaryMode, BoundaryShape, Containment, ExtraBoundary, OpParams, SrcRef};
use flecs_ecs::prelude::World;

/// The area of a probe.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Area {
    /// The part picked, with Containment Outside.
    Outside,
    /// The stock picked, with the part's top face as an Exclude boundary.
    StockLessPart,
    /// The part's bottom face picked, the stock outline an Include boundary.
    PlusStock,
    /// The whole part picked: the stock less the part is cleared.
    WholePart,
    /// The shelf's floor face picked.
    ShelfFace,
}

#[derive(Clone, Copy, Debug)]
pub struct Probe {
    pub area: Area,
    pub start: PassStart,
    pub method: AdaptiveMethod,
}

impl Probe {
    pub fn lower(&self, world: &World, f: &Fixture) -> Result<Lowered, &'static str> {
        let extra = |mode, shape| AreaControls { extra: vec![ExtraBoundary { mode, shape }], ..Default::default() };
        let (src, area) = match self.area {
            Area::Outside => {
                let a = AreaControls { containment: Some(Containment::Outside), ..Default::default() };
                (SrcRef::Selection(pick(flat_face(world, f.bottom))), a)
            }
            Area::StockLessPart => (SrcRef::Stock, extra(BoundaryMode::Exclude, BoundaryShape::Picks(pick(flat_face(world, f.top))))),
            Area::WholePart => (SrcRef::Entity(super::lower::PART.into()), AreaControls::default()),
            Area::PlusStock => (SrcRef::Selection(pick(flat_face(world, f.bottom))), extra(BoundaryMode::Include, BoundaryShape::Stock)),
            Area::ShelfFace => (SrcRef::Selection(pick(flat_face(world, f.bottom))), AreaControls::default()),
        };
        let mut p = params(f);
        if let OpParams::Adaptive2D { pass_start, method, .. } = &mut p {
            (*pass_start, *method) = (self.start, self.method);
        }
        Ok(Lowered { src, params: p, area })
    }
}
