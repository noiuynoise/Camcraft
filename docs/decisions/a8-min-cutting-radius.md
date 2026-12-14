## #a8-min-cutting-radius - 2D Adaptive holds a minimum cutting radius

**Decided.** One optional setting, `min_cutting_radius` (mm, on the tool's
centre line), over every strategy of 2D Adaptive. Not set, nothing changes.
Set, no cut turns tighter:

- The zone plan builds it in: its legal centres, the grown standing material
  and each pass's fillet are opened by the radius, and a pass is entered by a
  straight and one tangent arc of it. It takes no trochoidal loops, and says
  so: a loop meets its way back at a corner.
- The growth plan runs on the opened centres and is measured. An air start is
  the zone plan's alone: the older air rings are cut into at a corner.
- The Offset rings are rings of their own, each opened by the radius and each
  its own pass.
- Last, the posted path of every road is measured, arcs included. A turn under
  the radius refuses the operation by name and place.

The corner stock left is one advisory `CornerLeft` warning a corner: place,
area and share of the stock. A neck of cutter centres narrower than twice the radius
is closed off and listed the same way. A radius over the tool's own, a corner
arc under the minimum, and corner relief with a minimum are refused before
planning.

A lead has a radius of its own and is not measured against the minimum (user
decision DG). A lead a little under the minimum always fits against the walls:
`machining2d::opening` keeps, for each boundary point of the opened centres,
the disc of the minimum radius that touches it, within 0.4 um of chords, and a
test holds that over the synthetic fixtures.

**Why.** A measured refusal alone would refuse nearly every part: the corners
come from the construction, so the construction must lose them. An opening by
a disc is the published answer for a convex corner (arXiv:1603.02080) and what
Pateloup, Duc and Ray 2004 do to a pocket corner.

**Dropped.** Rounding a finished path: the cut then leaves the planned load.
Trochoidal loops with a rounded way back: a change of the loop itself, for the
owner of that planner. Holding the post on a corner left: the user asked for it.

**Cost to change later.** Low: the setting is one optional key. The finer
offsets run only where it is set.
