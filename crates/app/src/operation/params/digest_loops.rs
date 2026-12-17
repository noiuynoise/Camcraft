//! The digest of a 2D Adaptive's loop sides, stock contour and planner
//! settings (`write_tune`, moved from `digest.rs` for the line law).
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

/// 2D Adaptive's settings over its planners (plan A8, A9): each written only
/// when set, so every earlier operation keeps its digest.
pub(super) fn write_tune(t: &crate::links::AdaptiveTune, h: &mut std::hash::DefaultHasher) {
    use std::hash::Hasher;
    for (tag, v) in [(0xA7, t.microlift), (0xA8, t.link_feed), (0xA9, t.min_radius), (0xAA, t.vlead_in), (0xAB, t.vlead_out), (0xAC, t.xy_lead), (0xAD, t.load_width), (0xAE, t.smoothing)] {
        if let Some(v) = v {
            h.write_u8(tag);
            super::digest::w(h, v);
        }
    }
    if t.smoothing_off {
        h.write_u8(0xAF);
    }
}

/// The digest of a Steered 2D Adaptive (after its kind tag, which sets it
/// apart from 2D Adaptive): every field its plan reads. A 3D Adaptive (whose
/// every level is a steered plan) takes its own writer.
pub(super) fn write_steered(
    p: &crate::operation::OpParams,
    world: &flecs_ecs::prelude::World,
    setup: Option<&str>,
    src: Option<&crate::operation::SrcRef>,
    h: &mut std::hash::DefaultHasher,
) {
    if matches!(p, crate::operation::OpParams::Adaptive3D { .. }) {
        return super::digest_adaptive3d::write_adaptive3d(p, world, setup, src, h);
    }
    use super::digest::{w, wh, wh_opt, wt};
    use crate::machining3d::Entry3D;
    use std::hash::Hasher;
    let crate::operation::OpParams::SteeredAdaptive2D {
        links: _,
        stepover,
        stock_to_leave,
        clearance_z,
        retract_z,
        top_z,
        bottom_z,
        stepdown,
        feed,
        plunge_feed,
        climb,
        entry,
        helix_radius,
        optimal_load,
        tune,
        tilt,
        pass_start,
        picks: _,
        loops,
    } = p
    else {
        return;
    };
    w(h, *stepover);
    w(h, *stock_to_leave);
    wh(world, setup, src, h, *clearance_z);
    wh(world, setup, src, h, *top_z);
    wh(world, setup, src, h, *bottom_z);
    for v in [*stepdown, *feed, *plunge_feed, *helix_radius, *optimal_load] {
        w(h, v);
    }
    h.write_u8(u8::from(*climb));
    h.write_u8(match entry {
        Entry3D::Plunge => 0,
        Entry3D::Ramp => 1,
        Entry3D::Helix => 2,
        Entry3D::Arc => 3,
    });
    wh_opt(world, setup, src, h, *retract_z);
    wt(h, *tilt);
    write_tune(tune, h);
    super::digest::write_pass_start(*pass_start, h);
    write_loops(loops, h);
}
