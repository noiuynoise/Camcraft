## #acc - The acceptance net of the 2D Adaptive rework (plan A10)

**Decided:** `crates/app/tests/adaptive_acceptance.rs` with the support
directory `tests/acceptance/` judges the whole rework on the fixtures ACC-1
to ACC-5. A fixture is plain data; `lower` makes it a real operation; the real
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
- **A lead is judged as strictly as a link.** Plan 3.5 lets a lead-in arc bite
  up to the load at its landing point; A10 and law V1 allow a lead no stock.
  The stricter reading holds until the plan settles it.
- **A helix** is read in steps of 0.005 mm of fall, so that the reading
  leaves no stair of its own.
- **A pin never passes on the Offset rings fallback,** whatever its theme.
- **Leads.** An arc is owed at every walk's start but after a descent that
  met stock (A6), and at every walk's end, a floor link included (DB).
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
