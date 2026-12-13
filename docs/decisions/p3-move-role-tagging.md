## #p3 - 2D Adaptive emitters state a MoveRole on every link, lead and descent

**Decided:** the Spiral ladder and Trochoidal emitters tag each move they
push through `PathBuilder::set_role`, at the call site, with the helpers of
`machining2d/move_role.rs`. Cutting walk: Cut. Lead onto or off a walk
(including the Trochoidal rise off a cut's end): Lead. A same-level feed
link (keep-down traverse, microlift ride, routed floor link, retrace arcs):
FloorLink. Retract, clearance hop, fed lift and rapids between walks:
AwayLink. Plunge, helix, ramp, zig, stand-in dive and the feed down to a
pass start: Descent. `in_air` is true only where the code already proves
free air (air_entry dive, zone-plan seat); elsewhere false. The role is set
around the call and reset to None after it, so no tag leaks. Posted moves
and G-code do not change; only `Toolpath.roles` does.

**Why:** verify law V1 (`FeedLinkInStock`) judges only tagged moves, so an
untagged emitter is never checked. Tagging at the call site keeps the
role a statement of intent, never inferred from geometry.

**Dropped:** inferring roles from move geometry (can mislabel and hide a
real defect). Tagging inside the shared helpers (`helix_about`, `push_zig`,
`push_zig_ring`, `lift_approach`): other emitters share them, so the
caller tags. The Trochoidal microlift rise is a sloped feed, so it is Lead,
not FloorLink (a FloorLink is flat). `circular_flat.rs` is left untagged.

**Cost to change later:** low. Each tag is one call site; a role can be
retagged without a path change.
