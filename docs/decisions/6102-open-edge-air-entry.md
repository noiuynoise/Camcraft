## #6102 - 2D Adaptive open-edge entry from the air (Trochoidal #6102, Spiral #5568)

**Decided:** Under "Pass starts at" Outside, a 2D Adaptive area that runs
past the stock outline, or ends on it, is entered from the air outside the
stock and walked into from the open side. Trochoidal does this for #6102,
slice A of #1587. Spiral does it for #5568 with a zone plan: one descent
in the air a level, every other pass reached by a floor link. Auto
stays byte for byte, and a closed pocket keeps its entry under every
setting. Fixtures and clamps are not read: the stock outline is the only
judge of "open".

**Where the logic lives (kernel-first, thin adapters):** #1587 says to build
this in the path kernel and not to extend the old planner. The kernel does
not plan 2D Adaptive yet (#4895), so this PR does both:
- The decisions sit in `crates/pathkernel`, with tests there:
  - `region_air`: the air side, descent area, descent check and narrow
    mouth;
  - `entry/air_open`: the tangent arc lead from a descent in air;
  - `load/trochoid_open`: the entry loops from the air and their
    engagement read against the stock edge.
- The Spiral zone plan is `machining2d/adaptive/zones` (#5568). It is
  written to move into `crates/pathkernel` as it is: it imports only
  `geo2d` and std, has its own error type, and asks its caller for the
  load (trait `LoadOracle`) and for the floor links and the crossing law
  (trait `FloorRouter`). Its adapter is `adaptive/air_zones.rs`: the
  planner's raster and contact law (`rim_for`, `load_at_rim`), the
  microlift return law (`LinkLaw`, routed by `route` where the straight
  return is not legal) and `air_uncross`. It replaces the air-seeded
  growth, which is removed (`grow_from_air`, `plan_open_air`, the kernel's
  `region_air_grow`).
- The old planner calls them through thin adapters only:
  - `machining2d/kernel_air.rs`, `pocket_air_seat.rs` (Spiral);
  - `adaptive_troch_air.rs`, `adaptive_troch_lane.rs` (Trochoidal).

This goes against the letter of #1587's "do not extend the old planner",
on purpose: without the adapters nothing would reach a user before #4895.
Porting to the kernel planner is then deleting the adapters. The pins on
the old-planner output are the migration targets. No existing kernel
stage signature changed; the kernel code is in new sibling files.

**Why:** It respects the maintainer's line (the logic is in the kernel),
and still ships a visible, pinned behaviour. Both modes share one air-side
reading. Making it opt-in under Outside keeps the default output unchanged
(the safety floor of `crates/motion`).

**Safety rules held:**
- Every descent disc is clear of the stock by `AIR_GAP` (5 um) at every
  level. The pins check it with the old `pocket_hsm::in_air` as an
  independent oracle.
- Every move below the retract plane stays in the open centre area: the
  pocket area joined with the air within reach past the stock, kept r +
  leave off the part walls.
- What cannot be proved keeps today's entry and gives a named note, never
  a silent plunge:
  - Spiral keeps the ring fallback.
  - Trochoidal keeps the bore helix.
  - Cases covered: a narrow mouth, entry loops over the engagement limit,
    Spiral Ramp and Arc entries, a Spiral zone plan that fails a gate
    (load, rest, crossing, non-cut budget, retract hop) or cannot reach a
    zone from cleared space, "Do not touch" items, several open pieces
    (Spiral), and closed lanes (Trochoidal).
- The crossing law, the load bound, HOP_BUDGET and NONCUT_PER_CUT are
  unchanged. The Spiral zone plan is held to the pocket's own gates
  before it is used: the worst load read on a fresh raster at most the
  optimal load times (1 + PLAN_TOL), at most HSM_REST_MAX of the
  reachable stock left, no crossing (`first_crossing`), the non-cut
  budget (`over_budget`), and no retract hop.
- Every Spiral walk and link leg is in the legal centres: the keep (the
  stock less the area) grown by r + leave, and 6 um more, past the
  offsets' arc tolerance (their chords cut inside the true arcs).
- The Outside ring fallback of #3934 and its pins are untouched.

**Chosen inside the work (with what was dropped):**
- The air side joins the area with the air within a reach past the stock,
  then erodes, so a slot picked from a part that ends exactly on the stock
  edge is open. Dropped: needing the picked area to run past the stock,
  which no part pick does.
- Spiral plans the open area by zones (the approved prototype of #5568):
  - The legal centres are opened by the narrowest cut a spiral zone
    holds (1.5 D); what the opening drops is necks (trochoidal zones)
    and slivers. Zones are taken by the longest side on cleared space.
  - Each pass is the edge of the free centres (the legal centres less
    the standing material grown by r less the pass depth), opened by a
    staged fillet (1.5 r down to none). It is walked on a copy of the
    planner's raster first; over the load its depth shrinks (x 0.7, down
    to 0.01 r) and it is tried again. Where no depth holds, the tool is
    held off the spot (a corner crumb is left, never overloaded); a
    held spot belongs to its zone.
  - One descent a level, in the air nearest the first pass, with a
    straight lead-in from the open side. Every other pass is reached by a
    floor link (a microlift return), so there are no retract hops. Links
    ride in the joins, not in the walks.
  - A link is the old return law twice: climbing along the last pass's
    air tail and landing down the next pass's lead, and climbing straight
    up and landing down the chord. The shorter of the two legal returns
    is taken. A one-way climb pass on an L-shaped front (the corner
    notch) otherwise runs on past both ends and back; at the default load
    that alone put the notch over the non-cut gate (1.62 against 1.46).
    Dropped: changing the order inside `LinkLaw::find` (the old planner's
    output would change).
  - A walk rides a wall on the free centres' own chords; it takes a
    walked vertex that stands a rounding off one of its chords; a chord
    that still crosses a walk is dropped and the walk goes on as a new
    run past it. A morph turn between two rings that leaves the legal
    centres is not taken. A run no floor link reaches is left standing,
    with a note, for later passes; the rest gate reads what stays (no
    fixture leaves one now). The lead chose this lenient reading;
    dropped: refusing the plan there (it refuses the narrow mouth at 0.5
    and the default-load slot, bay and plunge).
  - Dropped: the prototype's grid and its Dijkstra links (the planner's
    raster and `route` are used); its trochoidal loops in a neck (v1
    clears a neck with the same load-held passes, or refuses); the
    air-seeded growth (the bay needed a retract hop in the stock);
    retract hops onto cleared floor.
  - A plunge entry descends in the air as a helix does: the plan leads
    in from the open side, with no bore to grow out of. A ramp or an arc
    entry keeps the ring fallback by name.
- Trochoidal orients each lane toward the air before planning.
  - It enters with a tangent arc from a descent in the air.
  - The kernel lays the entry loops as front arcs (widened `loops()` made
    the loops cross).
  - Where no lane can enter from the air, it re-plans as Auto, which gives
    today's bores. Dropped: oriented lanes with bores (a different path
    than today's).
- Trochoidal is allowed under Outside: the refusal in
  `trochoidal_pass_start_refusal` is lifted for Outside only, and Inside
  stays refused. #6102 says an open region "is entered from the air"
  automatically. Dropped: doing that under Auto (it changes the default
  output, and that is the maintainer's call), and a new flag (no new
  parameter is needed).
- Entry loops over the engagement limit keep the bore and a note.
  Dropped: refusing the operation.

**Not verified:**
- fixtures and clamps;
- a part that reaches out of the stock (#4241);
- the stock simulation of the post;
- stock to leave above 0;
- "Do not touch" together with Outside (notes only);
- the Trochoidal retry fallback;
- the heavy and light lanes on the merged head;
- Spiral at the default load (0.146) on the narrow mouth: it keeps the
  ring fallback by name (see below).

**Pinned** (`adaptive/air_zones_tests.rs`: a 70 x 70 stock, tool Ø 10, a
load of 0.5): the slot that ends on the stock edge, the open bay, the
corner notch, the 30° edge, the narrow mouth to a bay and the area round a
boss each plan from the air and pass every gate above; the closed pocket
is refused. Measured:

| Fixture | Worst load | Left | Non-cut / cut | Air share |
|---|---|---|---|---|
| Slot (A), bay (B) | 0.491 | 0.00 % | 1.16 | 0.094 |
| Corner notch (C) | 0.522 | 0.00 % | 1.24 | 0.164 |
| 30° edge (D) | 0.522 | 0.00 % | 0.97 | 0.200 |
| Narrow mouth (E) | 0.522 | 0.23 % | 1.17 | 0.258 |
| Boss (G) | 0.509 | 0.00 % | 0.12 | 0.085 |

At the default load (0.146; the load gate is 0.154):

| Fixture | Worst load | Left | Non-cut / cut | Air share |
|---|---|---|---|---|
| Slot (A), bay (B) | 0.151 | 0.73 % | 1.02 | 0.060 |
| Corner notch (C), pinned | 0.151 | 0.82 % | 1.45 | 0.199 |
| 30° edge (D), pinned | 0.154 | 1.84 % | 0.97 | 0.179 |
| Narrow mouth (E) | refused, pinned | | | |
| Boss (G) | 0.154 | 0.00 % | 0.24 | 0.151 |

- The 30° edge (D) left its slot's square end corners (2.38 %) with a
  depth floor of 0.04 r: at 0.35 r and under, a pass into the concave
  front that the 0.5 r fillet leaves reads 0.19 at 0.2 mm deep. A floor
  of 0.01 r (0.05 mm) clears them to 1.84 %, and it leaves every
  load-0.5 plan but the narrow mouth's as it was. Dropped: two more
  fillet rungs (0.35 r, 0.25 r). They give 1.27 %, but they change every
  load-0.5 plan and raise its non-cut (the slot's 1.16 -> 1.30).
- The narrow mouth (E) keeps the ring fallback by name, because its
  neck cuts nothing. It is not a refused link. A 10 mm tool in the
  12 wide neck has a 2 mm band of centres and rides a concave front
  about 6 mm round. At the mouth the oracle reads 0.26 to 0.28 at a
  0.2 mm depth, and still 0.17 to 0.20 at the 0.05 mm floor. The rim,
  read 1.5 cells past the tool, keeps it over 0.154. The spots held
  (0.3 r) close the band, so the bay has 1.3 mm of open side and is
  refused by name. Trochoidal loops in the neck are the fix (stage 3).

`air_zones_dump` (ignored) writes each plan as JSON for the prototype's
renderer.

**Seen on drawings, not pinned** (at 39d64bb29, before the zone plan):
Trochoidal enters from the air on the bay, the corner notch and the 30°
edge. A 40-wide slot whose lanes run across the slot gets no lane end at
the open edge, so it keeps its bores and a note.

**Cost to change:**
- Making it automatic (Auto) is one condition in each adapter, plus new
  goldens. It needs the maintainer.
- Moving to the kernel planner (#4895) deletes the two adapter sets and
  keeps the kernel modules and their tests. The Spiral zone plan moves
  into `crates/pathkernel` as it is; its two traits are then implemented
  by the kernel's stock and link law.
- Trochoidal loops in a Spiral neck, and the two default-load fallbacks
  above, are each about one worker session.
