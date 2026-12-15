## #steered-entries - The out-of-cut limit allows the vertical leads' own geometry

**Decided.** The steered adapter's out-of-cut limit is
`NONCUT_PER_CUT * cut + allowance`, where the allowance is the sum of three
terms, all read off what was posted:

1. **2 r for each posted lead arc** (in or out; a Straight lead adds
   nothing): the arc's XY run plus its rise. Read off the path
   (`lead_allowance` in `adaptive_steered.rs`): the sideways in-air descent
   feeds rise by `r` for each arc.
2. **The seat's drop**: at the walk-0 seat of each level that is posted by an
   arc, `max(0, stop - (z + r))`, where `stop` is the height the ladder's own
   seat rapids to before it feeds (`FeedStart::rapid_stop(plunge_height,
   mat_top, hop_z)`, the ladder's descent height, never a fixed number), or
   the travel plane when it has none. Told by `vlead::seat` into
   `VLeads::entry_drop` as it posts.
3. **The join's drop**: at each high-return join, led by an arc or Straight,
   where the ladder's own link would end in a feed `Plunge` from the hop plane
   (its gap and crossing fallbacks), `max(0, hop - landing)`: `landing` is the
   arc's top `z + r`, or `z + lift` for a Straight lead. `vlead::high_link`
   finds the case by probing the ladder's own link on a copy of the builder,
   and tells `VLeads::entry_drop` as it posts. Where the ladder's link rides a
   profile (a counted rapid, then counted floor feeds) nothing moved from feed
   to rapid, and the term is 0.

It applies only where the plan carries vertical leads (`EntryRoom.vleads`);
with leads off, or every radius 0 (a Straight lead posts the ladder's own
seat), both terms are 0 and the limit is exactly the former one. `travel()`,
`NONCUT_PER_CUT` (1.5) and the shared `over_budget` (`pocket_hsm.rs`, used by
the other methods) are unchanged.

**Why (measured).** With the arcs on, two pinned cases went over the 1.5x
limit by the leads alone. Out-of-cut mm by move kind, arcs off -> on:

| case (limit) | air flat | vertical rapids | links | total |
|---|---|---|---|---|
| hand plan (135.3) | 41.1 -> 43.0 (+1.9) | 87.7 -> 97.0 (+9.3) | 5.3 -> 4.35 (-0.95) | 134.1 -> 144.35 |
| E5 (185.1) | 67.9 -> 68.3 (+0.4) | 76.0 -> 87.0 (+11.0) | 40.9 -> 40.9 | 184.8 -> 196.2 |

The flat part is the arcs' own run (about 2 r in all). The larger part is a
change of what is counted, not extra motion: the ladder's seat used to rapid
down to the feed-start stop (12 mm over the cut here) and feed the rest, an
uncounted `Descent`; the ordered arc rapids straight down to its top, and a
rapid counts as air. The same vertical motion changed role. Likewise a high
return whose ladder link ended in a feed plunge from the hop plane now ends in
a counted rapid down to the landing. No move is added or doubled.

Open: the closed pocket (`closed_pocket_enters_with_a_helix`, rho None) is
green at the helix base (`968e43587`, no leads) and over the limit with the
leads on (2686 mm out of cut against 2398). Its 72 high returns (24 for each of
three levels) all ride the ladder's profile (a counted rapid and floor feeds,
no plunge), so the third term is 0 there and the cause is elsewhere.

**Considered and dropped.**
- (a) Leave vertical rapid-downs out of `travel()`: a blanket change of what
  the budget counts, for every steered plan.
- (b) Raise `NONCUT_PER_CUT`: loosens the gate for every plan, also those
  without arcs.
- (c) Lower the hop to `z + r`: a high return goes high because stock may
  stand in the way of a lower one.
- (d) Keep the old rapid stop and feed the rest down in air before the arc:
  breaks the ordered rapid straight down to the arc's start height.

**Cost to change later.** Small: two helpers, one probe in `high_link` and one call in `post()`.
