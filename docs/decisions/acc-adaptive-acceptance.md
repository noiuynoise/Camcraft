## #acc - The acceptance net of the 2D Adaptive rework (plan A10)

**Decided:** `crates/app/tests/adaptive_acceptance.rs` with the support
directory `tests/acceptance/` judges the whole rework on the fixtures ACC-1
to ACC-6. A fixture is plain data; `lower` makes it a real operation; the real
Generate command and post gate run; one checker judges the path. One pin for
each fixture and theme, ignored with `ACC: <phase>` until that phase.

- **The checker shares no code with the planner.** Its stock is a 0.1 mm
  column grid cut by the exact swept disc; the part is the fixture's own
  polygon. It reads the moves, their roles and the posted program.
- **Load margin.** A stretch is over the limit at `load x 1.05 + 1% D`: the
  planner's own `PLAN_TOL` and one grid cell of rim. It fails when it lasts
  2.5 mm (D/4), or at any length past twice the target (`OVERLOAD_CAP`, D5).
- **Area left.** Stock counts as left when a legal centre reaches it, it is
  more than 0.05 mm from every floor pass, and all of it is over the D3 floor
  (1 mm2 or 0.1%, the larger). With a minimum radius asked, the legal centres
  are the ones a path of that radius can visit.
- **Links, leads and rapids** may skim a film of 0.05 mm. The verifier's V1
  gives 0.02 mm of depth but 0.01 mm sideways: what it convicts beyond this
  fails the pin of the post, not this one.
- **A helix** is read in steps of 0.005 mm of fall, so that the reading
  leaves no stair of its own.
- **A pin never passes on the Offset rings fallback,** whatever its theme.
- **A lead is two parts, read by shape** (the user's decisions DD to DF). What
  a move is called proves nothing: a level feed that cuts is a cut.
  - The Z part (descent, landing, lift) meets no stock. The one exception is
    the first way into a level of a closed pocket (A6), which owes no arc.
  - The flat arc is tangent to the pass (5 deg). The engagement starts under
    1% of D and stays under the load limit at every point of the arc.
  - The upright arc, where asked, is read on its short lines within 0.012 mm
    (chord tolerance and posted lattice), in the plane of the flat arc's
    start. Over it the tool comes straight down.
  - A walk is parted at links, Z parts and corners over 30 deg in the air, so
    a link that is called a cut waives no arc.
- **A straight lead must be named, and stay rare.** The count by shape must be
  the warning's count, each place within 0.1 mm of its lead, and at most 10%
  of the leads of one kind are straight. The survey behind DE fitted 98% of
  1449 flat lead-ins; 10% is five times its misfits.
- **No wall may stop a normal lead** (DG). Where a flat radius of at most 0.9
  and an upright one of at most 0.5 of the least turn are asked, a straight
  lead fails if the checker's own arc there meets a wall. Straight leads for
  load, stock or a later pass are printed with the product's reason.
- **The least turn binds passes.** One arc at a walk's end, of the asked lead
  radius, tangent, at most a quarter turn and clear at its outer end, is a
  lead and is held to its own radius. Every other turn is a pass.
- **Arcs not asked for are not judged.** The table still prints the count.
- **Each method has its own target:** Spiral the load, Trochoidal its Max
  engagement (90 deg, half of D). The margins are the same.
- **No roles, no verdict.** A check that needs roles says "not judged" on an
  untagged path, and a pin does not pass on it.
- **The least turn** is read by the circle through points 0.25 mm before and
  after, so a sharp corner reads as a radius under 0.25 mm.

**Why:** the rework is judged by the posted path, not by the planner's notes.
Each limit above has a hand-built path in `acceptance::check_tests` that
trips it, and the good lap trips none.

**Dropped:** `motion::quality::measure` as the load reading (the planner is
tuned on that reading); the pocket's `slice::project` outline as the part; a
fixture that adds a missing feature by hand (those roads are `probes`, and
the table `baseline` pins them apart from the pins).

**Cost to change later:** low. The limits are named constants in
`check.rs` and `cut.rs`.
