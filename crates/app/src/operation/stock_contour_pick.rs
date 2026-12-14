//! The picked stock contours of a 2D Adaptive as regions: a closed loop, a
//! face's boundary or a closed sketch chain is the area it encloses; an open
//! chain is closed along its end tangents to the setup stock outline, on the
//! side that the user named (`stock_contour_close`). A pick that no longer
//! resolves is refused by name; nothing stands in for it.
//! Provenance: our own design (docs/decisions/adaptive-stock-contour.md).

use super::loop_paint::TOUCH_AREA;
use super::*;

/// A picked contour as a region, and whether it was an open chain that the
/// stock outline closed (its stock side then matters).
pub(super) struct Resolved {
    pub(super) region: Region,
    pub(super) open: bool,
}

/// What each picked contour of `loops` resolves to, in the order declared.
/// `stock` is the setup stock body, read only to close an open chain.
pub(super) fn each(
    world: &World,
    setup: Option<&str>,
    params: &OpParams,
    loops: &AdaptiveLoops,
    stock: Option<&[Triangle]>,
) -> Vec<Result<Resolved, GenError>> {
    loops.picked().map(|(pick, side)| one(world, setup, params, pick, side, stock)).collect()
}

/// One region for each picked contour; the first that does not resolve refuses.
pub(super) fn resolve(
    world: &World,
    setup: Option<&str>,
    params: &OpParams,
    loops: &AdaptiveLoops,
    stock: Option<&[Triangle]>,
) -> Result<Vec<Region>, GenError> {
    each(world, setup, params, loops, stock).into_iter().map(|r| r.map(|r| r.region)).collect()
}

fn lost(label: &str, why: &str) -> GenError {
    GenError::Invalid(format!(
        "stock contour {label}: {why} - the model changed since it was picked; pick the contour again, or choose the setup stock outline"
    ))
}

fn one(
    world: &World,
    setup: Option<&str>,
    params: &OpParams,
    picks: &[GeoSel],
    side: StockSide,
    stock: Option<&[Triangle]>,
) -> Result<Resolved, GenError> {
    let label = super::stock_contour_view::label_of(world, picks);
    if picks.is_empty() {
        return Err(GenError::Invalid(format!("stock contour {label} has no pick")));
    }
    for pick in picks {
        if model::find_by_name(world, &pick.entity).is_none() {
            return Err(lost(&label, &format!("'{}' is no longer in the document", pick.entity)));
        }
    }
    let (closed, open) = raw(world, setup, params, picks, &label)?;
    if closed.is_empty() && open.is_empty() {
        return Err(lost(&label, "it no longer resolves to an edge or a face"));
    }
    let mut all = if closed.is_empty() { Region::empty() } else { super::loop_picks::interior(&label, &closed)? };
    for chain in &open {
        let Some(outline) = stock.and_then(super::stock_contour::silhouette) else {
            return Err(GenError::Invalid(format!(
                "stock contour {label} is an open chain, and closing it needs the setup stock outline - this setup has no stock"
            )));
        };
        let one = super::stock_contour_close::close(&label, chain, side, &outline)?;
        all = if all.is_empty() { one } else { all.union(&one)? };
    }
    if all.area() <= TOUCH_AREA {
        return Err(GenError::Invalid(format!("stock contour {label} encloses no area")));
    }
    Ok(Resolved { region: all, open: !open.is_empty() })
}

/// The closed loops and the open chains the picks stand for. Open runs
/// that close one ring together are that ring; the ones left over are
/// joined end to end into one chain.
fn raw(world: &World, setup: Option<&str>, params: &OpParams, picks: &[GeoSel], label: &str) -> Result<(Vec<Loop>, Vec<Vec<Point2>>), GenError> {
    let sketch = |g: &GeoSel| super::area_sketch::is_sketch_area(world, &SrcRef::Selection(vec![g.clone()]), params);
    let (mut closed, mut open) = (Vec::new(), Vec::new());
    let mut runs: Vec<GeoSel> = Vec::new();
    for g in picks {
        if sketch(g) {
            for (_, is_closed, pts) in super::area_sketch::chains_of(world, g, params).map_err(|e| GenError::Invalid(format!("stock contour {label}: {}", words(&e))))? {
                if is_closed {
                    closed.push(Loop::new(pts)?);
                } else {
                    open.push(pts);
                }
            }
        } else if is_open_run(world, g) {
            runs.push(g.clone());
        } else {
            let (rings, _) = selection_geometry(world, setup, std::slice::from_ref(g), params)
                .map_err(|e| GenError::Invalid(format!("stock contour {label}: {}", words(&e))))?;
            closed.extend(rings);
        }
    }
    if !runs.is_empty() {
        let (rings, used) = stitch_open_runs(world, setup, &runs, None)?;
        for (name, pts, _) in rings {
            let (mut ring, mut rims) = (Vec::new(), Vec::new());
            push_loop(&name, pts, &mut ring, &mut rims)?;
            closed.extend(ring);
        }
        let left: Vec<Vec<Point2>> = gather_runs(world, setup, &runs, None)
            .into_iter()
            .filter(|r| !r.items.iter().any(|i| used.contains_key(i)))
            .map(|r| r.pts)
            .collect();
        if !left.is_empty() {
            open.push(super::stock_contour_close::join(label, left)?);
        }
    }
    Ok((closed, open))
}

/// Is `g` an edge chain that does not close on its own?
fn is_open_run(world: &World, g: &GeoSel) -> bool {
    let FeatureSel::Chain(id) = g.feature else { return false };
    model::find_by_name(world, &g.entity)
        .and_then(|e| model::features_of(world, &e))
        .and_then(|f| crate::model::resolve_chain(&f, id))
        .is_some_and(|c| !c.closed)
}

fn words(e: &GenError) -> String {
    match e {
        GenError::Invalid(m) | GenError::Empty(m) => m.clone(),
        other => other.to_string(),
    }
}
