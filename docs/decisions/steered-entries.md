## #steered-entries - The out-of-cut budget judges the plan without its vertical leads

**Decided.** The steered adapter's move budget (`over_budget`, limit
`NONCUT_PER_CUT * cut`, 1.5) judges the plan's own links exactly as before the
vertical leads existed: `post()` in `adaptive_steered.rs` maps the plan a
second time without leads (`mapped_leads(..., None)`), posts it through
`pocket_over_planned` and measures `travel()` / `over_budget` on that path.
The plan that ships is the one mapped with the leads, posted separately. The
leads (ordered by the user, each proven clear on the replayed grid) do not
count against the budget. Where a plan carries no leads the one posting is
measured as ever. `travel()`, `NONCUT_PER_CUT` and the shared `over_budget`
(`pocket_hsm.rs`, used by the other methods) are unchanged, and the budget is
byte-for-byte what it was at the helix base.

Why mapped without leads, not the shipped plan posted with leads off: posting
the lead-mapped plan with the leads switched off at the emitter measured 2749
mm on the closed pocket, over the limit, where the plan mapped without radii
measures 2364 (green). The lead mapping demotes and decides links on the
replayed grid, so it is not the plan the budget has judged so far.

**Why (measured).** With the leads on, three pinned cases went over the limit
by the leads alone, and an allowance (2 r for each arc, the seat's drop, the
joins' drop) did not close the closed pocket. Counted out-of-cut mm, closed
pocket, rho None, one level set (three levels, 1599 mm in cut):

| posting | rapid horiz | rapid vert | floor feed | total | uncounted |
|---|---|---|---|---|---|
| no leads (the base, green) | 532 | 1283 (99 moves) | 531 + 38 | 2364 | 18 plunge feeds of 21.7 mm = 390 |
| leads on (over) | 548 | 1656 (117 moves) | 493 + 32 | 2716 | arc feeds 22 + 15 |
| lead-mapped plan, posted without leads | 550 | 1667 | 506 + 43 | 2749 | none |

The 18 plunges are the ladder's own HIGH link falling back to a feed plunge
from the hop plane where its profile would cross an earlier move
(`microlift::link_at_retract`'s crossing fallback, at all three levels). A
feed plunge is not counted; the led descent to the arc top is a rapid, which
`travel()` counts as air. Counting the baseline's plunges, the leads move less
out of cut than the base (2716 against 2364 + 390 = 2754). Hand plan and E5
went over by the same change of role (the seat's rapid past the feed-start
stop, an uncounted `Descent` before) plus the arcs' own run (about 2 r each).

The crossing fallback depends on the earlier joins' own moves on the builder,
which lead mode does not post, so no probe of the ladder's link on the lead
builder can find it (the join allowance read 0 at all 72 joins).

**Considered and dropped.**
- (a) An allowance for the leads' geometry (2 r for each arc, the seat drop, the
  join drop): chases a counting quirk of the ladder's plunge, and the join
  term cannot be read off the lead path.
- (b) A blanket allowance of every led high return's descent (about 1600 mm
  here): loosens the budget for all led returns.
- (c) A shadow builder of the base path in the shared ladder: exact, but code
  in the shared `levels.rs` for a counting detail.
- (d) Post the led descent as a fed plunge: slow, and a worse toolpath.
- (e) Leave vertical rapid-downs out of `travel()`, or raise `NONCUT_PER_CUT`:
  both change the gate of every plan.

**Cost.** The emit (ladder, fan, arc fit) runs twice when the plan carries
leads; the measured extra post time is in the PR notes. Pinned by
`the_budget_judges_the_plan_without_its_leads` (the closed pocket posts with
its leads although the shipped path alone reads over 1.5x).

**Cost to change later.** Small: one extra mapping and one measure in `post()`.
