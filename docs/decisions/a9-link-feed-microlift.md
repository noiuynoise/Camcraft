## #a9-link-feed-microlift - A link feed and a microlift height for 2D Adaptive (F33, F34)

**Decided:** 2D Adaptive has two new optional settings. **Link feed** (both methods): every fed link between walks (its rise, its route and its plain landing ramp) that the planner posted at the cut feed runs at the link feed. Cuts, lead arcs and descents never take it. **Microlift height** (Spiral): the least lift of a link over the cleared floor, 0.05 mm or more; links that cross step up to five times it, so a fifth of the clearance above the top is the most that is accepted. Unset is the earlier output, byte for byte, and the stamp and the file hold a setting only when it is set.

**Why:** the links cut nothing, so the cut feed only costs time there. The feed is set by the role of a move on the finished path, so no planner has to know it and a move without a link role can never take it. The lift was a constant that also fixed the ramp's run and the rungs of crossing links; all three now follow one number.

**Kept as it is:** a trochoidal loop with a Return feed of its own keeps that feed. Between two levels closer than the highest rung, the lifts are scaled to stay under the level above, as before: there a link can fly lower than asked. The Trochoidal method does not read the Spiral's height (its Return has one) and a note says so. A link that must land by a vertical plunge keeps that plunge as a descent.

**Dropped:** a link feed on the links group of every operation kind (the other kinds' links may cut); a feed threaded through each planner and emitter (many places, each able to miss one); an upper bound on the link feed (the machine's own limit is read where feeds are checked).

**Cost to change later:** low. One field group, one pass over the finished path.
