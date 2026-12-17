//! The picks of a sided 2D Adaptive on a model, one boundary each: a face,
//! a closed edge loop or a wall gives the area inside its rim, and open
//! runs give the ring that the runs of one side close together.
//! Provenance: our own selection walk (`selection`, `stitch`); no vendor
//! material consulted.

use super::loop_paint::{Piece, TOUCH_AREA};
use super::*;

/// Relative slack between the signed and the enclosed area of a loop that
/// does not cross itself.
const SIMPLE_AREA_REL: f64 = 1e-6;

/// The area inside every ring of one boundary. A loop that crosses itself
/// has no one inside, so it has no side: refused by name. (The signed area
/// of a loop equals the area it encloses only where it winds once.)
pub(super) fn interior(label: &str, loops: &[Loop]) -> Result<Region, GenError> {
    let mut all = Region::empty();
    for l in loops {
        let one = Region::new(vec![l.clone()])?;
        let (signed, enclosed) = (l.area().abs(), one.area());
        if (signed - enclosed).abs() > TOUCH_AREA + SIMPLE_AREA_REL * enclosed {
            return Err(GenError::Invalid(format!("{label} crosses itself, so it has no inside and no outside - pick a loop that does not cross itself")));
        }
        all = if all.is_empty() { one } else { all.union(&one)? };
    }
    Ok(all)
}

pub(super) fn pieces(
    world: &World,
    setup: Option<&str>,
    items: &[GeoSel],
    params: &OpParams,
    loops: &AdaptiveLoops,
) -> Result<Vec<Piece>, GenError> {
    let mut out = Vec::new();
    for side in [LoopSide::Outside, LoopSide::Inside] {
        let (runs, closed): (Vec<GeoSel>, Vec<GeoSel>) =
            items.iter().filter(|g| loops.side_of(g) == side).cloned().partition(|g| is_open_run(world, g));
        for g in &closed {
            let (rings, _) = selection_geometry(world, setup, std::slice::from_ref(g), params)?;
            let label = crate::pick::geo_label(world, g);
            let z = picks_top(world, setup, std::slice::from_ref(g));
            out.push(Piece { area: interior(&label, &rings)?, label, side, drawing: None, z });
        }
        let (rings, used) = stitch_open_runs(world, setup, &runs, None)?;
        if let Some((_, run)) = runs.iter().enumerate().find(|(i, _)| !used.contains_key(i)) {
            return Err(GenError::Invalid(format!(
                "{} is an open run on the {} side, and only a closed loop has sides - pick the other edges of the loop and give them all one side",
                crate::pick::geo_label(world, run),
                side.word()
            )));
        }
        for (k, (label, pts, _)) in rings.into_iter().enumerate() {
            let (mut ring, mut rims) = (Vec::new(), Vec::new());
            push_loop(&label, pts, &mut ring, &mut rims)?;
            let spell: Vec<GeoSel> = runs.iter().enumerate().filter(|(i, _)| used.get(i) == Some(&k)).map(|(_, g)| g.clone()).collect();
            let z = picks_top(world, setup, &spell);
            out.push(Piece { area: interior(&label, &ring)?, label, side, drawing: None, z });
        }
    }
    Ok(out)
}

/// The highest Z of `picks` (the top of their selection span), or `None`
/// when they give no finite height.
fn picks_top(world: &World, setup: Option<&str>, picks: &[GeoSel]) -> Option<f64> {
    super::selection_z_range(world, setup, &SrcRef::Selection(picks.to_vec())).ok().map(|(_, hi)| hi)
}

/// Is `g` an edge chain that does not close on its own? A pick that does
/// not resolve is not: the selection walk refuses it by name.
fn is_open_run(world: &World, g: &GeoSel) -> bool {
    let FeatureSel::Chain(id) = g.feature else { return false };
    model::find_by_name(world, &g.entity)
        .and_then(|e| model::features_of(world, &e))
        .and_then(|f| crate::model::resolve_chain(&f, id))
        .is_some_and(|c| !c.closed)
}
