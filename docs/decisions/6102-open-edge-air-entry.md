## #6102 - 2D Adaptive open-edge entry from the air (Trochoidal #6102, Spiral #5568)

Each decision below has what was chosen, why, and what was dropped.
Measurements, fixture tables and the history of tries are in the PR and the
commits.

**1. Entry from the air under Outside.**
- Chosen: under "Pass starts at" Outside, a 2D Adaptive area that runs past
  the stock outline, or ends on it, is entered from the air outside the
  stock and walked into from the open side. Trochoidal does this for #6102
  (slice A of #1587). Spiral does it for #5568 with a zone plan: one descent
  in the air a level, every other pass reached by a floor link. A closed
  pocket keeps its entry under every setting.
- Why: #6102 says an open region is entered from the air. The stock outline
  is the only judge of "open".
- Dropped: reading fixtures and clamps (not modelled; a note says so).

**2. The zone plan lives in the old planner, built to move to the kernel.**
- Chosen: #1587 says to build this in the path kernel. The user decided
  otherwise (2026-12-10: "I want the code to live in the current 2d adaptive
  code now, and be portable to the path kernel in the future"). The zone
  plan is `machining2d/adaptive/zones`. It imports only `geo2d` and std and
  asks its caller for the load (`LoadOracle`) and the floor links
  (`FloorRouter`). Its adapter is `adaptive/air_zones.rs`; the air side
  stays in the kernel's `region_air`. Moving to the kernel (#4895) means
  moving `zones/` and implementing the two traits there.
- Why: the user approved the prototype's toolpath and asked for it in the
  current code.
- Dropped: the first attempt on this branch (air-seeded growth, the first
  Trochoidal air entry and their kernel changes), whose loops swept the air.

**3. Auto defaults to Outside where every gate holds (BREAKING).**
- Chosen (the user, 2026-12-11: "I want auto to default to outside if
  possible then inside"; "inside" is the old Auto plan): the 2D Adaptive
  operation's plain planners (Spiral, Trochoidal) plan an area with an air
  side from the air as Outside does, move for move, and keep the old Auto
  plan everywhere else. The default output changes for an area that runs
  past or ends on the stock outline. Closed pockets, areas round the part,
  rest passes, "Do not touch" and an open-edge band or blind slot (#1735)
  keep their output byte for byte.
- A band or blind slot says so (`ADAPTIVE_AUTO_IN_BAND`): its edges and the
  stock outline plus the extension bound the cut, and a plan from the air
  enters and sweeps past them (found by the gate: `blind_slot`,
  `open_band`). Those moves were in the air, not on a wall.
- Notes say "Pass starts at Auto", never "Outside", and carry
  `AUTO_FROM_AIR`. Any failure falls back to the old Auto plan with one
  note, `AUTO_AIR_NOT_USED`, which says why. In this operation Auto now
  tries the #1950 plan of every piece first, then the zone plan. The 3-D
  ladder's Auto is unchanged.
- Why: the plan is used only where it passes every gate of Outside (the
  safety floor of `crates/motion`).
- Cost: an open area whose plan from the air fails is planned twice.
- Dropped: keying the hook on a stock outline under Auto (the 2D Pocket
  passes one for #3744, so its Adaptive strategy would change); a new
  `StartSide` field (53 constructors); loosening `air_side_of` for Auto.

**4. Trochoidal under Outside.**
- Chosen: the refusal in `trochoidal_pass_start_refusal` is lifted for
  Outside only; Inside stays refused. The plan is the zone plan with loops
  (`zones/troch.rs`): one lane of loops along the medial line of each
  channel, then the zone's passes. The advance shrinks until the lane holds
  the Max engagement; else the lane takes no loops, by name. It goes down
  by a plunge in the air; Entry, Return and Return feed are not read, and a
  note says so. A Return of Retract keeps the bores, by name.
- Why: the user asked for it under Auto too. Max engagement is a cap the
  user set, so it has no planning tolerance.
- Dropped: a new flag; a floor link a loop (it failed after a few loops).

**5. Spiral plans the open area by zones.**
- Chosen (the approved prototype of #5568): zones on the legal centres,
  each pass walked on a copy of the raster first, its depth shrunk until
  the load holds. One descent a level in the air, then floor links (a
  microlift return), so there are no retract hops. A run no link reaches is
  left standing, with a note. A ramp or an arc entry keeps the ring
  fallback by name. The narrow mouth at the default load keeps it too;
  Trochoidal loops in the neck are the fix (about one worker session).
- Why: the planner's own raster and link law keep the plan inside the
  gates of the pocket.
- Dropped: the prototype's grid and Dijkstra links; its loops in a Spiral
  neck; changing `LinkLaw::find` (the old output would change); refusing
  the plan where a run is unreached (the lead chose the lenient reading);
  two more fillet rungs (they raise non-cut on every load-0.5 plan).

**6. The verify window is built from inputs only.**
- Chosen: 2D Adaptive is verified in Area mode, where law (b) reads the
  open edge as a wall, so the example catalog's U pocket was held as "cuts
  past the finish surface". A plan from the air says so
  (`machining2d::WithAir`), and `generate` hands law (b) the region joined
  with the air the plan may use (`zone_verify_region`): the rectangle round
  the part on the stock, grown by the zone window plus r, the leave and a
  margin, less the stock outline. Inside the stock every wall stays a wall.
- Why: built from inputs, it cannot depend on what the planner did.
- Dropped: the air swept by the plan's own open area (it read the
  planner's output); the region grown by `gate_reach` (an Auto helix stood
  11 mm past it); changing law (b) in `crates/sim`; holding the plan r off
  the open edge (no entry from the air at all).

**7. Safety rules held.**
- Every descent disc is clear of the stock by `AIR_GAP` (5 um); every move
  below the retract plane stays r + leave off the part walls.
- What cannot be proved keeps today's entry (Spiral the ring fallback,
  Trochoidal the bore helix) with a named note, never a silent plunge.
- The crossing law, load bound, `HOP_BUDGET` and `NONCUT_PER_CUT` are
  unchanged.

**8. A pass-cap early refusal.**
- Chosen: a zone is cleared in at most 400 passes. A zone that a narrow
  front clears a sliver a pass is refused early, by name, when the
  projected passes stay over 1.5 times the cap for 8 passes in a row. Under
  Auto the old plan stands with its note; under Outside the named fallback
  stands.
- Why: a DXF ring round an island on the stock edge ran for minutes and was
  projected to leave 40 to 60% at the cap, far over the 2% the rest gate
  allows. Cleared channels peak at 1.18 times the cap, the fixtures at 0.30.
- Dropped: refusing at 1 times the cap (it refuses a channel that clears); a
  wall-clock budget (machine-dependent output); faster floor links (the
  ring needs more than the cap anyway).

**8a. A floor-link route budget.**
- Chosen: a level's zone plan is refused by name, and the fallbacks of
  decision 8 apply, when its routed floor links have missed 256 times
  (`ROUTE_MISSES_MAX`), or have missed at least 64 times and 12 times for
  every link that landed, plus one (`ROUTE_MISSES_PER_LINK`).
  Superseded: the spent budget ends the search, not the plan
  (`p3-v1-feed-link-in-stock.md`).
- Measured on every zone-plan fixture (motion `machining2d`, and the app's
  air-verify, part-out-of-stock, zero-margin-island and DXF suites): the
  most misses is 160, on the neighbour past the stock (19 landed, the plan
  is made), and its rate never passes 8.0 a link. Every other plan misses
  at most 39 times, at 2.1 a link or less. The band under Outside reads 10
  to 16 a link from its 32nd miss on.
- Why: on the band under Outside, nearly every link of every pass failed.
  Each miss is an A* search on a fresh clearance map at D / 120 cells,
  about 1 minute a pass in debug, and the zone cleared about 4 mm^2 a pass,
  so the pass-cap projection never fired. It ran for hours.
- Dropped: a wall-clock budget (machine-dependent output); a cap on misses
  in a row (on the band a direct link lands every 13 to 26 misses, so the
  run never grows, while the neighbour's longest run is 36); skipping A*
  between disconnected parts (measured: no gain, because the routes are
  found and then fail the return's legal-path checks).

**9. A narrow open area is planned from the air; the rest is a warning.**
- Chosen (found by the user's test: the part's bottom face at Z0, so the
  area was the stock margin round the part): where the centre area (the
  area less r + leave) is empty, an area under Outside or Auto with a stock
  outline asks the zone plan. Before, it was refused as "pocket is
  narrower than the tool", on `main` too. Where the plan fails, the refusal
  (`NARROWER_THAN_TOOL`) names the floor Z, the widest piece, the width
  needed and why.
- A piece the plan does not reach (a through hole, a closed piece) is left
  uncut, never silently: a note and an advisory `Warning::AreaLeftUncut`
  (`crates/sim`) say the operation is incomplete there. It does not hold
  the post, since nothing gouges.
- Why: the margin can be cut safely from the air.
- Dropped: holding the post; a new operation status (a warning is the
  existing channel).

**10. A part or neighbour past the stock is folded in as keep.**
- Chosen (review finding): `generate` reads the shadow of every part the
  operation keeps (its own, the setup's on a stock source, its neighbours)
  from the floor up (`open_edge::standing`). `machining2d::part_air`
  joins the piece outside the stock to the outline the air plans read
  (Outside's `side.stock`, Auto's `air_stock`) and takes it out of the
  area. The air side, the zone map, the descent checks and the #1950 plan
  all hold every centre r + leave off it. No part past the stock: the
  outline and area are unchanged, byte for byte. A failed slice fails the
  operation by name.
- Why: on the bare outline the plans ran through the block (0.000 mm).
- Dropped: the kernel's `keep_out` input (it grows by r before the
  r + leave erosion, so it keeps 2r + leave off).

**11. Found, not fixed (on `main` too).**
- Under Auto, the zone plan rounds a part corner with G1 chords 5.007 off
  it (R 5), not a G2 at R. It is gouge-clean. `whole_model_pocket` pins the
  default Auto path as gouge-clean, and pins its chord-conviction law on
  Inside (the ring plan's G2).
- The shelf face with "bottom of selection" and no stock area extra was
  refused as "loop crosses itself". Fixed by item 12.

**12. Sliver lobes pinched into a loop are cut off.**
- Chosen: `Region::without_pinched_slivers(min)` (`geo2d/slivers.rs`). It
  splits a CCW loop that crosses itself by the even-odd rule, drops its CCW
  lobes under `min`, and repeats (16 rounds at most) until the loop is
  simple. It keeps the result only if each loop ends as one simple CCW loop
  and the region stands nowhere past the original; else it returns the
  region as it is, so the refusal stands. It runs after `without_slivers`
  in `minus_standing` (the shelf, no extra) and at the top of the zone
  map's `pieces()`. The zone map's `rest` also drops its CCW loops under
  1e-4 mm2 (`without_outer_slivers`), far below the 2r2 neck and 1 mm2
  zone gates that come next.
- Why: a boolean of two regions that follow one curved, tessellated wall
  leaves nm needles. Re-read alone through `Region::new`, such a loop
  splits and is refused. The #2766 law dropped whole loops only.
- Dropped: loosening the check in `Region::new` (it would accept a real
  crossing); `without_slivers` at `rest` (it also drops tiny holes, which
  grows the region).

**Not verified:** fixtures and clamps; a part that reaches out of the stock
(#4241) beyond the pins; the stock simulation of the post; "Do not touch"
with Outside (notes only); the heavy and light lanes on the merged head.
Pins compare with a plan made in the same run, never a literal digest.

**Cost to change:**
- Taking Auto back to the old plan is the two calls in `generate.rs` (pass
  no stock outline) and the Auto pins.
- Moving to the kernel planner (#4895) deletes the two adapter sets and
  keeps the kernel modules and their tests.
