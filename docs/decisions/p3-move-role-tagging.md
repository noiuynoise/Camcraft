## #p3 - 2D Adaptive emitters state a MoveRole on every link, lead and descent

**Decided:** the Spiral ladder and Trochoidal emitters tag each move they
push through `PathBuilder::set_role`, at the call site, with the helpers of
`machining2d/move_role.rs`. Cutting walk: Cut. Lead onto or off a walk
in air or over cleared floor (air_entry lead and arc, arc lead-ins/outs): Lead.
A lead that enters material is a Cut (rule: the role says what the move is
for; V1 is unchanged). Cut-tagged site (the only one): `descent_dive.rs:85`, the straight
lead from a descent's end (helix bore, plunge) to the pass start. Every lead
meant for air or cleared floor stays Lead. The Trochoidal
microlift rise is a non-cutting move over cleared floor: FloorLink. A same-level feed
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
caller tags. A FloorLink may rise (microlift), so the pins check Feed, not flat. `circular_flat.rs` is left untagged.

**Cost to change later:** low. Each tag is one call site; a role can be
retagged without a path change.

**Findings:** lead into material (bore exit to pass start): gouge judged by laws (b)/(b2) like any feed; engagement not verified (A3 measures posted Spiral engagement later; until then unverified).

The horizontal arc entry (`descent_xy.rs` `push_xy`) descends inside the pocket, then arcs through material onto the first pass: a Cut, not a Lead.

**Findings:** horizontal arc entry: gouge judged by (b)/(b2); engagement unverified until A3.

## Keep-down links: FloorLink only for the Adaptive plan

A FloorLink claims "runs over floor already cleared"; only the Adaptive
planner makes that claim (guarantee G3). `Motion.floor_links` is set only
when the strategy is Adaptive (`pocket_emit`, `pocket_avoid`); the level
keep-down, the same-level pass keep-down and the ring-link walk go through
`move_role::link_feed`, which tags FloorLink when it is set and Cut when
not. The classic Pocket (Zigzag/Waterline) keep-down link is meant to cut,
so it is a Cut. Microlift rides and Trochoidal links stay FloorLink
(Adaptive-only). AwayLink and Descent tagging do not depend on it. The
existing `cleared_links` flag was not reused: it is set by a start-side
choice, which any strategy may make.

**Findings:** classic Pocket keep-down links can cut through standing stock at slot engagement (center_cut_law island/round Zigzag): not judged by V1 by design; engagement unverified.
