## #crossings - A floor link of the 2D Adaptive ends where its pass was planned

**Decided:** the zone plan's crossings at the post (verifier law (a)) are
fixed where the links are made, not in the law. Two causes, both on the
acceptance fixture ACC-2 and both under a nanometre wide:

- **The landing.** `microlift::profile` put the last point of a link on the
  1e-6 mm lattice; the pass it lands on was planned off the lattice. A pass
  that starts on the wall an earlier pass rode then left from beside that
  wall, and its first chord crossed the earlier one, which the plan had read
  as a touch. The link now ends on the planned point itself, so the chords
  the plan's crossing law reads are the chords posted. The zone router ends
  each lead on the pass's first point as posted for the same reason.
- **The link over itself.** A link may climb along the tail of a pass, go back
  over it and go down a lead on the same wall. Its climb and its descent cross
  in the heights they share. `LinkLaw::find` read a link against the earlier
  links only; it now refuses one that crosses itself and tries the next form.

**Why:** both laws use one predicate, so a path can cross only where the
posted move is not the planned one, or where nobody asked.

**Dropped:**

- **All walks on the lattice** before the plan's crossing law. Measured: the
  points inside a wall's chord move off it by a rounding, passes along one
  wall cross each other, the law drops those chords, and ACC-3b/2 (6.4%
  left) fell back to Offset rings.
- **A wider touch in law (a).** It would hide a true crossing.

**Scope:** the link code is shared, so the closed-pocket Adaptive plan and the
3D Adaptive levels land on the planned point too (a change under 1 nm).

**To change later:** `microlift::land` and `lift_link::crosses_itself`; the
pins are `adaptive/posted_link_tests.rs` and
`a_plan_round_an_outline_posts_no_crossing`.
