## #steered-entries - The out-of-cut limit allows the vertical leads' own geometry

**Decided.** The steered adapter's out-of-cut limit is
`NONCUT_PER_CUT * cut + sum(2 r)` over every posted vertical lead ARC (in or
out; a Straight lead adds nothing). The sum is read off the posted path
(`lead_allowance` in `adaptive_steered.rs`): the in-air descent feeds that
move sideways rise by `r` for each arc, and the allowance is twice that rise
(the arc's XY run plus its rise). It is applied only where the plan carries
vertical leads (`EntryRoom.vleads`); with leads off, or every radius 0, the
allowance is 0 and the limit is exactly the former one. `travel()`,
`NONCUT_PER_CUT` (1.5) and the shared `over_budget` (`pocket_hsm.rs`, used by
the other methods) are unchanged.

**Why.** An air entry by a quarter arc starts `r` to the side of the pass
start and `r` above the cut Z, so each high return flies about `2 r` more
(the across leg ends at the arc's start, and the hop is at least `z + r`).
Two pinned steered cases (the hand plan: 134 mm -> 144 mm against a limit of
135 mm; E5: 185 mm -> 196 mm against 185 mm) then went over the 1.5x limit by
the leads alone. The leads are ordered by the task; the budget must price
what they add, not refuse them.

**Considered and dropped.**
- (a) Leave vertical rapid-downs out of `travel()`: a silent change of what
  the budget counts, for every steered plan.
- (b) Raise `NONCUT_PER_CUT`: loosens the gate for every plan, also those
  without arcs.
- (c) Lower the hop to `z + r`: a high return goes high because stock may
  stand in the way of a lower one.

**Cost to change later.** Small: one helper and one call in `post()`.

**Not mine, noted.** Plan P5 is over the budget with the arcs off on this
base (503 mm against 475 mm); the allowance neither causes nor cures it.
