## #adaptive-2d-corner-pass - light passes into a sharp inside corner

**Decided** (user decision DH: "this should be another pass that is below the
load limit"). After its zones, the 2D Adaptive zone plan takes the crescent that
stands in a sharp inside corner by extra passes. Each turns through the corner
on a smaller radius than the last, as much smaller as the load limit allows, read
on the same stock and by the same law as every other pass. They use the plan's
own links, crossing law and posting. They apply wherever the crescent stands, not
only in thin stock; a plan without one is the same, point for point.

They end at the tool's own reach, at the minimum cutting radius, where no lighter
pass holds the load, where no floor link reaches, or at 40 passes a corner. A note
says which, with the place, area and thickness of what stays. More than 1 mm2 (or
0.1 % of the stock) is a `CornerLeft` warning.

What a minimum cutting radius leaves is asked for: a note, no warning any more
(this changes `a8-min-cutting-radius`).

**Why.** A pass straight into the corner touches both walls at once, a quarter
turn, however thin the stock is. A small step of the radius touches a short arc.

**Dropped.** A higher limit in corners. Reading these passes on finer cells: the
gate reads a rim 1.5 cells outside the cutter, which below a turn radius of about
0.5 mm (10 mm tool) is over the limit where the exact stock is far under it. That
is why a rest stays. It would change a check, so it is the user's choice.

**Cost to change later.** Low: one step at the end of the plan (`zones/corner.rs`).
