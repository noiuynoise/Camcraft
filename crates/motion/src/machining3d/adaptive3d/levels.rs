//! The pass schedule of 3D Adaptive: coarse Z levels from the ladder law,
//! and the fine levels that climb each slab from its coarse level.
//!
//! Provenance: our own design (docs/decisions/adaptive3d-motion-core.md, the
//! 3D adaptive roughing design); Z-level step-down roughing with step-up
//! rest levels is general machining practice. No vendor material consulted.

use crate::machining2d::{cut_levels, GenError, MAX_PASSES};

/// A fine level closer to the slab top than this share of the fine step is
/// dropped: the band it would cut is thinner than the step it saves.
pub const MIN_FINE_GAP: f64 = 0.1;

/// One pass of the operation: a one-level cut at `z`, under the material
/// that stands up to `slab_top`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pass {
    /// The cut plane.
    pub z: f64,
    /// The coarse level above (Top Z for the first slab): the top of the
    /// material this pass is asked to cut.
    pub slab_top: f64,
    /// A fine pass (true) or the slab's coarse pass (false).
    pub fine: bool,
}

/// Every pass in cut order: slab by slab from the top, each slab's coarse
/// level first, then its fine levels bottom-up.
///
/// Coarse levels are [`cut_levels`]`(top, bottom, coarse)`: Top Z is never
/// a level and the last level snaps to Bottom Z. Fine levels of a slab are
/// `zk + i * fine` for `i = 1, 2, ..` while they stay more than
/// [`MIN_FINE_GAP`]` * fine` under the slab top. A fine step of zero, or one
/// at or over the coarse step, means no fine levels.
///
/// Refused by name: a non-finite input, a negative fine step, a coarse
/// step [`cut_levels`] refuses, and more than [`MAX_PASSES`] passes.
pub fn schedule(top: f64, bottom: f64, coarse: f64, fine: f64) -> Result<Vec<Pass>, GenError> {
    if !(top.is_finite() && bottom.is_finite()) {
        return Err(GenError::Invalid("3D adaptive: Top Z and Bottom Z must be finite".into()));
    }
    if !fine.is_finite() || fine < 0.0 {
        return Err(GenError::Invalid(format!("3D adaptive: the fine stepdown is {fine} mm; it must be 0 or more")));
    }
    let levels = cut_levels(top, bottom, coarse)?;
    let fines = fine > 0.0 && fine < coarse;
    let mut out = Vec::with_capacity(levels.len());
    let mut slab_top = top;
    for zk in levels {
        out.push(Pass { z: zk, slab_top, fine: false });
        if fines {
            let stop = slab_top - MIN_FINE_GAP * fine;
            let mut i = 1u32;
            loop {
                let zf = zk + f64::from(i) * fine;
                if !(zf < stop) {
                    break;
                }
                out.push(Pass { z: zf, slab_top, fine: true });
                if out.len() as f64 > MAX_PASSES {
                    return Err(too_many());
                }
                i = i.saturating_add(1);
            }
        }
        if out.len() as f64 > MAX_PASSES {
            return Err(too_many());
        }
        slab_top = zk;
    }
    Ok(out)
}

fn too_many() -> GenError {
    GenError::Invalid(format!(
        "3D adaptive: the coarse and fine stepdowns need more than {MAX_PASSES} levels - raise the fine stepdown"
    ))
}
