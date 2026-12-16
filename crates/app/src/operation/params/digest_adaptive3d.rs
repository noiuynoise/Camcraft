//! The digest of a 3D Adaptive (after its kind tag, which sets it apart
//! from every other kind): every field its plan reads, the fine stepdown
//! and both allowances included.
//! Provenance: our own staleness model (`stamp`); no vendor material.

pub(super) fn write_adaptive3d(
    p: &crate::operation::OpParams,
    world: &flecs_ecs::prelude::World,
    setup: Option<&str>,
    src: Option<&crate::operation::SrcRef>,
    h: &mut std::hash::DefaultHasher,
) {
    use super::digest::{w, wh, wh_opt};
    use crate::machining3d::Entry3D;
    use std::hash::Hasher;
    let crate::operation::OpParams::Adaptive3D {
        links: _,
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
        return;
    };
    w(h, *stepover);
    w(h, *stock_to_leave);
    w(h, *axial_stock_to_leave);
    wh(world, setup, src, h, *clearance_z);
    wh(world, setup, src, h, *top_z);
    wh(world, setup, src, h, *bottom_z);
    for v in [*stepdown, *fine_stepdown, *feed, *plunge_feed, *helix_radius, *optimal_load] {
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
    super::digest_loops::write_tune(tune, h);
    super::digest::write_pass_start(*pass_start, h);
    super::digest_loops::write_loops(loops, h);
}
