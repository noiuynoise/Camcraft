## #base-red-roles - Two 2D emitters called a planned cut a Lead

**Decided:** two pushes tagged `MoveRole::Lead` are `Cut` now. Posted moves do not change.

- `trochoid_level::emit_level`: the straight feed along the wall from one loop to the next. It takes the
  cusp the two front arcs leave at the wall (`trochoid_loops`' own design), at the cutting feed. The plan
  measures its load with the arcs: `plan_lane_layout` runs `quality::measure` over the whole level, and that
  gauge reads each planar feed off the bore circle, this one included, against Max engagement.
- `descent::push`, the half-circle from the helix bore onto the first ring of a flat Circular (#5872).
  It leaves the bore into the ring's own stock. Its straight twin (`descent_dive::link_at_depth`) was a `Cut`
  already; the same link had two words.

**Why:** law V1 blocks a `Lead` that meets stock, so each Trochoidal operation (2D and 3D) and each conventional
Circular with a helix was blocked: 4 mm deep on the wall feed, 2 to 3 mm on the arc. The stock is real and the
move is meant to cut it: the word was wrong, not the law.

**Dropped:** a tolerance or a mode in V1 (the law is right about a true link). Relabelling any `FloorLink`: none is
meant to cut.

**Open, for a reviewer:** the arc of the Circular is a heavy cut. Measured on #3109's job (R10, D6, stepdown 2 mm) it
reaches 180 degrees of engagement, a full slot, where the ring it runs onto reads 164.5. Circular plans no engagement
and holds no limit on either move, so `Cut` states what the move does, not that its load is light. The same was true
before V1. A lighter way out of the bore is a change of the path, not of this word.

**Cost to change later:** one word at each push.
