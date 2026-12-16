## #p3-v3 - Law V3: a descent declared "in air" that meets standing stock blocks the post

Decided: law (d1b), `verify::air_descent`, after V1 in `engine.rs`. Every
non-rapid move whose role is `MoveRole::Descent { in_air: true }` is marched
with the V1 march (`feed_link::worst_in_stock`, shared, not copied). A
footprint sample in stock convicts the move once, at its worst depth, with the
new blocking `Warning::AirDescentHitsStock { at, mm }`; a NaN depth and a move
too long to march convict. Revolve, Rotary and Radial stand down, as in V1.

Who may declare. Only a planner that has proved free air sets the tag:
- the start-side air entry (`air_entry::push`): its plunge stands a tool radius
  and the approach distance off the stock box;
- the zone plan's seat (`pocket_air_seat::seated`, the only place that sets
  `EntryRoom.in_air`): the disc of the tool about every point of the seat's
  helix circle is off the stock (`in_air(stock, seed, r + helix_r)`).

`move_role::helix_role` gives the tag to the helix whose centre is the seed, and
`move_role::plunge_role` to a plunge inside the proved circle. The tag says what
the descent is for, not where its moves go: a seat helix that strays is judged
whole. A helix moved elsewhere, a ramp and a zig-zag are stand-ins that nobody
proved in air: they stay `in_air: false` (laws V2, (d3), (b)). No move changes.

Why: V1 does not read a Descent, and the zone plan's whole entry rests on one
claim of free air. The same claim is made for a selected stock contour later.

Dropped:
- Tagging a seat descent by the extent of its moves: the very descent that
  strays off the proved disc would lose the tag and escape.
- Tagging the ramp and zig-zag stand-ins of a seat by their start: they run
  along the first cut into the stock by design, so the law would hold a legal
  stand-in.
- The plan from the air of #1950 (`plan_from_air`) keeps `in_air: false`: see
  the measured note in `p3-visible-diagnostics.md`.

Cost to change later: low. One module, one variant, one carried seat.
