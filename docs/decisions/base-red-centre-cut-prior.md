## #base-red-v2 - Law V2 reads what the program ahead took away

**Decided:** a `CenterCutPlunge` finding is re-read against the stock the setup's earlier operations left, as laws
(d) and (d3) are (`prior_reread::acquit_centre_cut`, `verify::acquit_centre_cut_by_prior`). It stands unless the
program ahead took the stock under the whole disc down to the plunge's end, within V2's own 0.01 mm graze.

- It reads the SURE grid (#6260): a sub-cell ridge stays convicted. Tight thread mills (r 3 in a hole of r 3.32) pass on it too.
- Where the sliced stock misses thin stock (law (d4), same warning), nothing is acquitted.
- With no readable program ahead the finding stands.

**Why:** V2 judged the plunge against the raw block and the path's own cuts, so each thread mill in a hole that a
drill or a bore had opened was blocked: 8 to 10 mm of stock that is not there.

**Dropped:** standing V2 down for Thread operations: it would hide a plunge beside the hole.

**Cost to change later:** low. One function in each crate and one call.

## #base-red-seat - A tool without centre teeth comes down beside the film, not into it

**Decided:** between two passes of one level (`ladder_links::pass_link`), a tool that is not centre-cutting whose
disc is not proved clear over the next pass's start goes down on the nearest earlier cut of that depth where the
whole disc is proved clear, and feeds onto the start at the cutting depth (`plunge_seat`). Centre-cutting tools
are untouched.

**Why:** the wall pass of a pocket starts 0.014 mm outside the corner of the rows before it. The plunge law reads
only the core of the disc (half the radius), so the tool went down with its rim in a film 0.014 mm wide and 4 mm
deep. V2 reads the whole disc and blocked it. The film is real, so the path changes, not the law.

**Dropped:** reading only the core in V2, or a wider side tolerance there: both loosen the law.

**Cost to change later:** low. One module, one call.
