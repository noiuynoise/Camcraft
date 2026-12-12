## #6102 - 2D Adaptive open-edge entry from the air (Trochoidal #6102, Spiral #5568)

**Decided:** Under "Pass starts at" Outside, a 2D Adaptive area that runs
past the stock outline, or ends on it, is entered from the air outside the
stock and walked into from the open side. Trochoidal does this for #6102,
slice A of #1587. Spiral does it for #5568 with a zone plan: one descent
in the air a level, every other pass reached by a floor link. Under
Auto (the user's decision, below) the 2D Adaptive operation plans an
open area from the air as Outside does, where that plan holds, and
keeps its old plan everywhere else. A closed pocket keeps its entry under
every setting. Fixtures and clamps are not read: the stock outline is the
only judge of "open".

**This changes the default output.** A 2D Adaptive at its default "Pass
starts at" (Auto), on an area that runs past the stock outline or ends
on it, now posts a different path: the plan from the air in place of the
bore or helix in the core. Closed pockets, areas round the part, rest
passes and "Do not touch" keep their output byte for byte.

**Where the logic lives (old planner now, built to move to the kernel):**
#1587 says to build this in the path kernel and not to extend the old
planner. The user decided otherwise for this work (2026-12-10: "I want
the code to live in the current 2d adaptive code now, and be portable to
the path kernel in the future"). So:
- The zone plan is `machining2d/adaptive/zones` (#5568), for both
  methods. It is written to move into `crates/pathkernel` as it is: it
  imports only `geo2d` and std, has its own error type, and asks its
  caller for the load (trait `LoadOracle`) and for the floor links and
  the crossing law (trait `FloorRouter`).
- Its adapter is `adaptive/air_zones.rs`: the planner's raster and
  contact law (`rim_for`, `load_at_rim`), the microlift return law
  (`LinkLaw`, routed by `route` where the straight return is not legal)
  and `air_uncross`. The hooks are `pocket_air_seat.rs` (`seated` for
  Spiral, `trochoidal` for Trochoidal) and `adaptive_auto_air.rs` (Auto).
- The air side (descent area, descent check, narrow mouth) stays in the
  kernel's `region_air`, read through `machining2d/kernel_air.rs`.
- It replaces the branch's first attempt, which is removed: the
  air-seeded growth (`grow_from_air`, `plan_open_air`, the kernel's
  `region_air_grow`) and the first Trochoidal air entry
  (`adaptive_troch_air`, the kernel's `entry/air_open` and
  `load/trochoid_open`, and their lane changes), whose loops swept the
  air.

Moving to the kernel planner (#4895) is moving `zones/` and implementing
its two traits on the kernel's stock and link law; the pins on the
old-planner output are the migration targets. No existing kernel stage
signature changed.

**Why:** The user approved the zone plan's toolpath (the prototype's
drawings) and asked for it in the current 2D Adaptive code. Keeping the
core free of old-planner types keeps the kernel move cheap. Auto takes it
only where it passes every gate of Outside, and says so in a note, so the
default output changes only where the plan from the air is proved (the
safety floor of `crates/motion`).

**Auto** (the user, 2026-12-11: "I want auto to default
to outside if possible then inside"; "inside" is the old Auto plan, not
Pass starts at Inside):
- Where: the 2D Adaptive operation's plain planners only, Spiral and
  Trochoidal (`adaptive_auto_air.rs`: `adaptive_op_spiral`,
  `adaptive_op_trochoidal`, called from `generate.rs` alone). `generate`
  reads the stock outline for it under Auto with no rest pass, no "Do not
  touch" items and not on the band round the part (an Outside
  containment); its `side` stays Auto with no stock, so every other plan
  is the old one. The 2D Pocket (its Adaptive strategy too), the rest
  passes, the keep-out planners and the 3-D ladders do not reach it.
- Trigger: the kernel's air side of the area (`air_side_of` asked with
  an Outside side, at the least reach of any zone plan's gate). No air
  side: the old Auto call, byte for byte, with no note.
- The plan is Outside's, move for move: Spiral takes the #1950 plan when
  every piece starts from the air (`hsm_judged` with `air_only`), else,
  where a piece has no air start, the zone plan (`air_seeded`); it is
  posted with the Outside side. Trochoidal takes `trochoidal`, after
  the method's own checks. The signal is the result of those functions,
  not the strategy of the plan (the trochoid fallback is Adaptive too).
- Every plan from the air under Auto carries the note `AUTO_FROM_AIR`
  (enters from the air; clamps and fixtures are not modelled), and its
  first note names the descent with "Pass starts at Auto", never
  "Outside".
- Any failure (a gate, a kernel refusal, an error while it is planned or
  posted) falls back to the old Auto call, never to Outside's rings or
  to "Outside" notes, with one note `AUTO_AIR_NOT_USED` that says why.
  The note is only on an area with an air side (or where the kernel
  refuses to read one). It does not match the ring-fallback counter
  (`rings_fallbacks`), so it raises no rings warning.
- Pre-drilled holes: where the plan from the air wins, the holes are
  not read, and a note says so (the old Auto seated the Spiral on a
  proved hole). The Trochoidal Entry and Return settings are not read
  there either; `trochoidal` says so already.
- Precedence with #1950: in the 2D operation the old Auto passed no
  stock, so #1950 never ran under Auto there. Auto now takes Outside's
  order: the #1950 plan of every piece first, then the zone plan. The 3-D
  ladder's Auto (`machining3d/hsm.rs`, `adaptive_passes` with the stock)
  keeps its #1950 plan and does not call this.
- Cost: an open area whose plan from the air fails is planned twice (the
  attempt, then the old Auto plan).
- Dropped: keying the hook on a stock outline under Auto (the 2D Pocket
  passes one under Auto for #3744, so its Adaptive strategy would change
  too); a new `StartSide` field (53 constructors); loosening
  `air_side_of`'s gate for Auto (its pin says Auto reads no air side).

**The verify region of a plan from the air** (found by the example
catalog's `2d/adaptive-pocket`, a U pocket open on the stock edge):
- 2D Adaptive is verified in Area mode, where law (b) reads every edge of
  the operation's region as a wall, the open edge too. A zone plan
  crosses that edge into the air past the stock, so each of its moves
  within r of it was held as "cuts past the finish surface" (1796 moves on
  the catalog case, under Auto and under Outside alike). The moves stood
  3.502 mm off the part with 3.5 asked (r + leave); with no leave the
  same moves were held. The stock to leave was not the cause.
- Decided: a zone plan from the air says so (`machining2d::WithAir`, a
  flag), and `generate` hands law (b) the operation's region joined with
  the air the plan may use (`machining2d::zone_verify_region`). That air
  is built from the inputs only, never from the planner's own areas: the
  rectangle round the region's part on the stock, grown by the zone
  plan's window (`ZONE_WINDOW_PER_R` radii) plus r, the stock to leave
  and a margin, less the stock outline. Outside the stock the joined
  region opens the edge; inside it the region is unchanged, so every wall
  in the stock stays a wall. The #1950 plan keeps to its centre area and
  widens nothing.
- Dropped: the air swept by the plan's own open centre area (the first
  try, which read the planner's output), and the region grown by the
  entry gate's reach (`gate_reach`): an Auto plan put its helix 11 mm
  past the stock edge, beyond that reach, and was held.
- Pinned: the air has no area in the stock; the catalog pocket's
  plan verifies clean with it under Auto and Outside (and the Trochoidal
  plan, heavy lane), and is held against the bare region; a move pushed
  into the side wall, the back wall or the wall end at the stock edge is
  still a gouge with the air read (`app/tests/adaptive_air_verify.rs`).
  With 0.5 mm to leave, every fixture's moves stay r + leave off the
  part, less the offsets' 5 um chord tolerance that the old Auto plan
  reads too; the 30° slot keeps the old Auto plan by name there.
- Dropped: changing law (b) in `crates/sim` (an Area-mode edge on the
  stock outline is not a wall), which would loosen it for every pocket
  kind; holding the zone plan r off the open edge, which is no entry from
  the air at all.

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
  - A zone is cleared in at most 400 passes. A zone that a narrow front
    clears a sliver a pass is refused early, by name. The trigger is the
    projected passes (passes so far, plus the material standing divided
    by the mean that a pass took over the last 8) staying over 1.5 times
    the cap for 8 passes in a row. Under Auto the old Auto plan then
    stands with its note; under Outside the named fallback stands.
    Found on a DXF ring round an island whose outer edge lies on the
    stock edge (`contour_dxf_sketch`). It ran for minutes (most of that
    in floor links) and was projected to leave roughly 40 to 60% of the
    ring at the cap, far over the 2% the rest gate allows. Measured with a 4 mm tool at the default
    load: a 15 x 100 mm channel entered from its end peaks at 1.18 times
    the cap and is cleared, so it still plans. A 15 x 200 mm channel
    stays over 2.28 times and leaves 58%. The ring reads 1.9 to 3.6
    times once the front is in its arms. The existing fixtures peak at
    0.30. Dropped: refusing at 1 times the cap (it refused the 100 mm
    channel, which clears); a wall-clock budget (machine-dependent
    output); faster floor links (a router change, and the ring needs
    more than the cap anyway).
  - Dropped: the prototype's grid and its Dijkstra links (the planner's
    raster and `route` are used); its trochoidal loops in a Spiral neck
    (Spiral clears a neck with the same load-held passes, or refuses); the
    air-seeded growth (the bay needed a retract hop in the stock);
    retract hops onto cleared floor.
  - A plunge entry descends in the air as a helix does: the plan leads
    in from the open side, with no bore to grow out of. A ramp or an arc
    entry keeps the ring fallback by name.
- Trochoidal under Outside is the same zone plan with loops
  (`zones/troch.rs`, stage 3):
  - The zone limit is the Max engagement as a load,
    (1 - cos θ) / 2, with no planning tolerance: it is a cap the user
    set. A stated Max engagement is read on the whole path, on the real
    stock, as the bored lanes do; over it the bores stand, by name.
  - Before its passes, each zone takes one lane of loops along the
    medial line of each channel of its centres that has an end next to
    cleared space. A neck zone's channel is the centres past the opening
    that reach it. The line is straightened (Douglas-Peucker within
    0.05 of its half-width), and the band is the least clearance along
    it, less 0.01 mm. A stated Loop width caps it.
  - A loop is a front arc only: radius b / cos 10°, meeting both band
    walls at 10° (CCW: climb). The tool goes back from each arc through
    the crescent it cut: half an advance back along the wall it ended
    on, across on an arc of the same radius, forward along the other
    wall past the last start, into the next arc. Arcs of one radius
    whose centres advance meet only past the ±80° they span, so no
    chord crosses another, and the lane is one walk with no link.
    Dropped: a floor link a loop. The landing beside the band's wall
    reads the zone's side material at the rim, and the links failed
    after a few loops.
  - The advance is the optimal step; it shrinks (x 0.7, down to 0.01 r)
    until the lane, walked on a copy of the stock, holds the limit. If
    no advance holds, the lane takes no loops, by name.
  - The lane starts at its first loop of three in a row that cross no
    posted walk (the earlier zone's passes reach into a neck's mouth).
    Its first loop is landed on the line just behind it, by a ramp along
    the line. A crossing or a failed link ends the lane, by name, and
    the zone's passes clear the rest. Dropped: starting past the last
    crossing loop (the gap behind it reads 61 % of D at the walls of the
    narrow mouth).
  - Loop points are on the output's 1e-6 mm lattice, where a link
    lands, so a loop shares the vertex where the last one started
    instead of passing it a rounding to one side.
  - It goes down by a plunge in the air: the Entry, Return and Return
    feed settings are not read, and a note says so. A Return of Retract
    keeps the bores, by name.
- Trochoidal is allowed under Outside: the refusal in
  `trochoidal_pass_start_refusal` is lifted for Outside only, and Inside
  stays refused. #6102 says an open region "is entered from the air"
  automatically, and the user asked for it under Auto (above). Dropped: a
  new flag (no new parameter is needed).

**An open area narrower than the tool** (found by the user's test: the
part's bottom face picked at Z0, so the area was the stock margin round
the part, 3.175 / 6.35 mm, and three hole throats, under a 10 mm tool):
- Before, the Spiral plan of an area whose centre area (the area less r +
  leave) was empty was refused as "pocket is narrower than the tool",
  under every "Pass starts at", on `main` as well. The open margin can be
  cut from the air: the cutter stands past the stock edge.
- Decided: where the centre area is empty, an Adaptive area under Outside
  or Auto with a stock outline asks the zone plan (`air_seeded`); its
  legal centres keep r + leave off every edge inside the stock. Where that
  fails, the refusal names the floor Z, the widest piece and the width
  the tool needs (`NARROWER_THAN_TOOL`, its first words unchanged for the
  stock-band refusal of #3791), and why the plan from the air was not
  made. An area that plans today is untouched (the case was always an
  error before).
- A piece the zone plan does not reach (a through hole narrower than the
  tool, a closed piece) is left uncut. It is never silent: each piece is a
  note and an advisory `Warning::AreaLeftUncut` (crates/sim), naming its
  place, Z, width and the tool, saying no legal cutter position of the zone plan reaches it, so the operation is incomplete there.
  It does not hold the post: nothing gouges. Dropped: holding the post
  (the margin cut is right and safe), and a new operation status (the
  app has none for "incomplete"; a warning is the existing channel).
- Pinned: the margin ring under Outside and Auto, at leave 0 and 0.5,
  measured on the part polygon; the user's case (ring and three throats)
  plans the ring and carries three warnings; a closed pocket narrower than
  the tool is refused with Z and width; walls stay walls in
  `zone_verify_region`, and the real sim verify convicts a 0.1 mm wall
  move (`adaptive_auto_air_tests.rs`, `app/tests/adaptive_air_verify.rs`).
- Measured independently (a script that reads only the posted NC and the
  mesh): the user-like case at Outside, Auto and 0.5 mm leave keeps the
  tool centre 5.002 mm (5.501 with leave) off the part and the throat
  walls at every level, against 5.0 (5.5) asked; no cut enters a throat.
- Found, not fixed (on `main` too): the shelf face with "bottom of
  selection" and no stock area extra is refused as "loop crosses itself"
  (the region carries two zero-area loops).

**A part that stands past the stock is not air** (review finding):
- Decided: `generate` reads the shadow of every part the operation keeps
  (its own part, the setup's parts on a stock source, its neighbours)
  from the floor up, by the open-edge law's reading
  (`open_edge::standing`), in the area's frame. `machining2d::part_air`
  joins the piece outside the stock to the outline the air plans read
  (Outside's `side.stock`, Auto's `air_stock`) and takes it out of the
  area. So the kernel air side, the zone map's keep and legal centres,
  the descent checks and the #1950 plan all hold every centre r + leave
  off it. The verdicts read it grown by the stock to leave.
- No part past the stock: the outline and the area are unchanged, byte
  for byte. A failed slice fails the operation by name.
- Pinned (`app/tests/adaptive_part_out_of_stock.rs`, a block past the
  catalog pocket's mouth): on the bare outline the plans ran through
  the block (0.000 mm). With the fold, Outside and Auto keep every
  centre 3.502 mm off it (3.5 asked) and verify clean. Auto descends
  above the block, at (37.08, 7.48). Law (b) convicts a move across
  the block.
- Pinned end to end, through `generate` on a world (whole model, 10 mm
  tool, 0.5 mm leave): a part 15 mm past a too-small stock, and a
  neighbour part 2 mm past it. Under Auto and Outside the centres stay
  5.502 and 5.507 mm off the body (5.5 asked) and verify clean. With
  the fold bypassed they ran into it (0.000 mm, 352 and 134 gouge
  warnings).
- Dropped: the kernel's `keep_out` input, which grows by r before the
  r + leave erosion and so keeps 2r + leave off.

**Not verified:**
- fixtures and clamps;
- a part that reaches out of the stock (#4241), beyond the pins above;
- the stock simulation of the post;
- stock to leave above 0 beyond the pins above (the fixtures and the
  catalog pocket at 0.5 mm);
- "Do not touch" together with Outside (notes only);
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

**Pinned, Trochoidal** (`adaptive_troch_zones_tests.rs`, tool Ø 10, Max
engagement 90°): the slot that ends on the stock edge (one lane of 24
loops and no link, then passes), the 30° edge and the narrow mouth (a
lane of 5 loops into the neck, which a crossing ends, then passes). Each
goes down in the air only, has no helix and no move in the part, crosses
no feed, and reads at most 95° on the measuring stock (its cells and rim
differ from the planner's). On the 30° edge the lane takes no loops (at
every advance its loops read over the limit where the slot meets the
edge), and the passes cut it all. A closed pocket keeps its bores and its
path, and a Return of Retract keeps the bores by name.

Goldens: no pin compares with a literal digest. Auto, and a closed
pocket under Outside, are compared with the plain path planned in the
same run (`pocket`, `adaptive_trochoidal_with`, and for the Spiral hook
`passes_from` against `instead`). A digest recorded in one build profile
did not hold in the other.

**Pinned, Auto** (`adaptive_auto_air_tests.rs`, the fixtures above at
R = 5, two levels, the default load): A to D and G under the operation's
Auto are Outside's plan move for move, with Auto's notes; F is the old
Auto plan to the byte; E, whose plan from the air fails, is the old Auto
plan move for move after the one note. Off Auto, round a part and with
no stock outline the entry is `pocket_started_on`, byte for byte.
Trochoidal (`adaptive_troch_zones_tests.rs`): the open bay under the
operation's Auto is Outside's plan (the heavy and light lanes), and the
closed pocket is the old path to the byte. `pocket_started_on` under
Auto with a stock (the Pocket's door) still plans the open bay as the
plain pocket.

**Cost to change:**
- Taking Auto back to the old plan is the two calls in `generate.rs`
  (pass no stock outline) and the Auto pins.
- Moving to the kernel planner (#4895) deletes the two adapter sets and
  keeps the kernel modules and their tests. The Spiral zone plan moves
  into `crates/pathkernel` as it is; its two traits are then implemented
  by the kernel's stock and link law.
- Trochoidal loops in a Spiral neck (the narrow mouth's default-load
  fallback above) is about one worker session. The loops of `zones/troch.rs`
  are general: a whole channel, not only a neck.
