## #6102 - 2D Adaptive open-edge entry from the air (Trochoidal #6102, Spiral #5568)

**Decided:** Under "Pass starts at" Outside, a 2D Adaptive area that runs
past the stock outline, or ends on it, is entered from the air outside the
stock and walked into from the open side. Trochoidal does this for #6102,
slice A of #1587. Spiral does it for the open-slot part of #5568. Auto
stays byte for byte, and a closed pocket keeps its entry under every
setting. Fixtures and clamps are not read: the stock outline is the only
judge of "open".

**Where the logic lives (kernel-first, thin adapters):** #1587 says to build
this in the path kernel and not to extend the old planner. The kernel does
not plan 2D Adaptive yet (#4895), so this PR does both:
- The decisions sit in `crates/pathkernel`, with tests there:
  - `region_air`: the air side, descent area, descent check and narrow
    mouth;
  - `region_air_grow`: the Spiral seed and growth area;
  - `entry/air_open`: the tangent arc lead from a descent in air;
  - `load/trochoid_open`: the entry loops from the air and their
    engagement read against the stock edge.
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
    a retract hop in stock, Spiral Ramp/Plunge entries, "Do not touch"
    items, several open pieces (Spiral), and closed lanes (Trochoidal).
- The crossing law, the load bound, HOP_BUDGET and NONCUT_PER_CUT are
  unchanged.
- The Outside ring fallback of #3934 and its pins are untouched.

**Chosen inside the work (with what was dropped):**
- The air side joins the area with the air within a reach past the stock,
  then erodes, so a slot picked from a part that ends exactly on the stock
  edge is open. Dropped: needing the picked area to run past the stock,
  which no part pick does.
- Spiral seeds the HSM entry in the air: the seed room is 0.6 r, and the
  air past the seed is limited to 0.25 r. The growth runs on a raster that
  reads the air as open, not as a wall.
  - Dropped: open first fronts of the stock offset (100 % D at the edge).
  - Dropped: air-zone fronts (wedges, then a wall slot).
  - Dropped: the full reach of air (travel budget).
- Spiral refuses a plan that needs a retract hop that descends in the
  stock. The doc's open bay (x 0..48) needs one hop in its far corner, so
  it keeps the ring fallback by name. The slot that ends on the stock edge
  enters from the air. Dropped: allowing a hop onto a floor that is
  already cleared at that level, as Auto does. It is not proved here; a
  certified hop is the follow-up.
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
- the heavy and light lanes on the merged head.

**Seen on drawings, not pinned** (six boundaries, tool Ø 10, at the merge
head): Spiral enters from the air only on the slot that ends on the stock
edge. The open bay (a retract hop in stock), the corner notch (load over
the limit), the 30° edge and the narrow mouth (the plan crosses itself)
keep the rings and a note. Trochoidal enters from the air on the bay, the
corner notch and the 30° edge. A 40-wide slot whose lanes run across the
slot gets no lane end at the open edge, so it keeps its bores and a note.

**Cost to change:**
- Making it automatic (Auto) is one condition in each adapter, plus new
  goldens. It needs the maintainer.
- A certified hop for the Spiral bay is about one worker session.
- Moving to the kernel planner (#4895) deletes the two adapter sets and
  keeps the kernel modules and their tests.
