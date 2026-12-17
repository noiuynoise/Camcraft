//! The 3D Adaptive's file mirror: the op's parameters as plain keys, under
//! the file word `adaptive3d`. Additive - no older file names the kind, so
//! an older build refuses a file that holds one and no version step is
//! needed. The keys are the Steered 2D Adaptive's, less tilt and picks,
//! plus `fine_stepdown` and `axial_stock_to_leave`.
//! Provenance: our own file format (`project/mod.rs`); the names are ours.

use super::*;

use crate::machining3d::Entry3D;

#[derive(Serialize, Deserialize, Clone, Debug, PartialEq)]
pub struct Adaptive3DDto {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub links: Option<LinksDto>,
    pub stepover: f64,
    /// Radial stock to leave (walls), mm.
    pub stock_to_leave: f64,
    /// Axial stock to leave (floors), mm; absent is 0.
    #[serde(default)]
    pub axial_stock_to_leave: f64,
    pub clearance_z: HeightDto,
    pub top_z: HeightDto,
    pub bottom_z: HeightDto,
    /// The coarse stepdown, mm.
    pub stepdown: f64,
    /// The fine stepdown, mm; 0 turns the fine levels off.
    pub fine_stepdown: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub climb: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub retract_z: Option<HeightDto>,
    #[serde(default)]
    pub entry: EntryDto,
    #[serde(default = "default_helix_radius_3d")]
    pub helix_radius: f64,
    /// The optimal load, ae/D.
    pub optimal_load: f64,
    /// No cut turns tighter than this radius (mm); absent keeps the plan's own.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_cutting_radius: Option<f64>,
    /// The lift (mm) of a link over the cleared floor; absent is 0.3 mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub microlift_height: Option<f64>,
    /// The feed (mm/min) of the links between passes; absent is the cutting `feed`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub link_feed: Option<f64>,
    /// Vertical lead-in radius (mm); absent is the default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vertical_lead_in: Option<f64>,
    /// Vertical lead-out radius (mm); absent is the default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vertical_lead_out: Option<f64>,
    /// XY lead radius (mm), in and out; absent is the default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub xy_lead_radius: Option<f64>,
    /// The optimal load as a width ae (mm); absent reads `optimal_load` (ae/D).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optimal_load_width: Option<f64>,
    /// The smoothing tolerance of the posted cutting walk (mm): the most
    /// the smoothing may change the width of cut; absent is 0.05 mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub path_smoothing_tolerance: Option<f64>,
    /// Path smoothing off: written only as `false`; absent smooths.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub path_smoothing: Option<bool>,
    #[serde(default, skip_serializing_if = "PassStartDto::is_auto")]
    pub pass_start: PassStartDto,
    /// The machined side of each picked loop (empty until area filters exist).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub loop_sides: Vec<LoopSideRowDto>,
    /// The declared stock contour the coarse levels clear out to.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub stock_contour: Vec<StockContourDto>,
}

fn default_helix_radius_3d() -> f64 {
    1.0
}

impl Adaptive3DDto {
    /// Another kind is read through the retype law first, as the probe's
    /// mirror does.
    pub(super) fn from_params(p: &OpParams) -> Self {
        let OpParams::Adaptive3D {
            links,
            stepover,
            stock_to_leave,
            axial_stock_to_leave,
            clearance_z,
            retract_z,
            top_z,
            bottom_z,
            stepdown,
            fine_stepdown,
            feed,
            plunge_feed,
            climb,
            entry,
            helix_radius,
            optimal_load,
            tune,
            pass_start,
            loops,
        } = p
        else {
            return Adaptive3DDto::from_params(&crate::operation::retype_params(
                p,
                crate::operation::OpType::Adaptive3D.ordinal(),
            ));
        };
        Adaptive3DDto {
            links: links_to_dto(links, &p.default_links()),
            stepover: *stepover,
            stock_to_leave: *stock_to_leave,
            axial_stock_to_leave: *axial_stock_to_leave,
            clearance_z: (*clearance_z).into(),
            top_z: (*top_z).into(),
            bottom_z: (*bottom_z).into(),
            stepdown: *stepdown,
            fine_stepdown: *fine_stepdown,
            feed: *feed,
            plunge_feed: *plunge_feed,
            climb: *climb,
            retract_z: (*retract_z).map(Into::into),
            entry: match entry {
                Entry3D::Plunge => EntryDto::Plunge,
                Entry3D::Ramp => EntryDto::Ramp,
                Entry3D::Helix => EntryDto::Helix,
                Entry3D::Arc => EntryDto::Arc,
            },
            helix_radius: *helix_radius,
            optimal_load: *optimal_load,
            min_cutting_radius: tune.min_radius,
            microlift_height: tune.microlift,
            link_feed: tune.link_feed,
            vertical_lead_in: tune.vlead_in,
            vertical_lead_out: tune.vlead_out,
            xy_lead_radius: tune.xy_lead,
            optimal_load_width: tune.load_width,
            path_smoothing_tolerance: tune.smoothing,
            path_smoothing: tune.smoothing_off.then_some(false),
            pass_start: (*pass_start).into(),
            loop_sides: loop_sides_dto(loops),
            stock_contour: stock_contour_dto(loops),
        }
    }

    pub(super) fn to_params(&self) -> OpParams {
        OpParams::Adaptive3D {
            links: links_from_dto(self.links.as_ref(), crate::links::Links::PLANAR),
            stepover: self.stepover,
            stock_to_leave: self.stock_to_leave,
            axial_stock_to_leave: self.axial_stock_to_leave,
            clearance_z: self.clearance_z.into(),
            retract_z: self.retract_z.map(Into::into),
            top_z: self.top_z.into(),
            bottom_z: self.bottom_z.into(),
            stepdown: self.stepdown,
            fine_stepdown: self.fine_stepdown,
            feed: self.feed,
            plunge_feed: self.plunge_feed,
            climb: self.climb,
            entry: match self.entry {
                EntryDto::Plunge => Entry3D::Plunge,
                EntryDto::Ramp => Entry3D::Ramp,
                EntryDto::Helix => Entry3D::Helix,
                EntryDto::Arc => Entry3D::Arc,
            },
            helix_radius: self.helix_radius,
            optimal_load: self.optimal_load,
            tune: crate::links::AdaptiveTune {
                min_radius: self.min_cutting_radius,
                microlift: self.microlift_height,
                link_feed: self.link_feed,
                vlead_in: self.vertical_lead_in,
                vlead_out: self.vertical_lead_out,
                xy_lead: self.xy_lead_radius,
                load_width: self.optimal_load_width,
                smoothing: self.path_smoothing_tolerance,
                smoothing_off: self.path_smoothing == Some(false),
            },
            pass_start: self.pass_start.into(),
            loops: loops_of(&self.loop_sides, &self.stock_contour),
        }
    }
}
