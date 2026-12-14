## #0 - Arc lead-in and lead-out of 2D Adaptive

**Decided.** The user's decisions DD to DG of 2026-12-13.

- Each pass of a 2D Adaptive plan can start and end on two arcs. The Z part
  comes down clear of all stock and runs out level on a vertical arc of its
  own radius. A horizontal arc at the cutting Z then runs tangent onto the
  pass. The lead-out is the mirror. The lead-in and the lead-out have their
  own switch, radius, sweep and vertical radius, all off by default.
- The horizontal arc may cut. It holds the load of the plan (Spiral) or the
  Max engagement (Trochoidal). The vertical arc never cuts.
- **A lead arc may cross the path of an EARLIER cut at the same Z.** This
  loosens law (a) of the verifier for one pair only: a later move with the
  role Lead, over an earlier move with the role Cut or Lead, both planar at
  one Z. The role alone is not trusted: the move must be one XY arc of at
  most 90 degrees, of a radius of at most 2 D, at one end of a cut. Cut over
  cut, a link over a cut, and a lead that a later pass crosses still block.
- **A lead that does not fit becomes straight**, that one lead and that one
  part of it only. The notes name each place, and the operation carries one
  advisory warning, `LeadStraight`, with the two counts. No arc is made
  smaller and no operation is refused for it.
- A straight lead adds no move: the pass starts or ends where the plan had
  it, with the planner's own checked landing or lift. Its vertical arc stands
  only where its run-in is clear of the walls and of all stock.
- Each radius is 10 % of the tool diameter by default. Under a minimum
  cutting radius R the defaults are 0.9 R and 0.5 R: the legal area is then
  a union of discs of radius R, so the horizontal arc and the straight run
  behind it (0.536 R at 90 degrees) stay in the disc that touches the wall
  where the pass ends. The page says so where an asked size is outside this.
  A vertical radius of 0 is no vertical arc.
- A pass that runs into a wall at a slant has its end cut back to the first
  place (steps of 0.1 mm, at most 2 mm) where the arc clears the wall. Only
  where the rest of the plan cuts all that the piece would have, read on
  exact areas; and no pass is cut back where another then reads over the load.
- Where no lifted return reaches a lead, the return goes over the retract
  plane and keeps both arcs. The rapid lands only where the whole disc and
  the arc's run stand on floor already cut, read on exact areas.
- A closed pocket enters in its material on the helix or ramp, so its first
  pass has no arc lead-in, and that is no miss.

**Why.** Passes of a zone plan start on the wall 0.75 to 1.5 mm apart, so a
3 mm lead-in sweeps over the passes before it. With law (a) as it was, 66 of
1449 lead-ins fit; with the exemption, 1414 do. Where two paths cross, the
whole tool disc stands on floor that the earlier move cut with the same
disc. The gouge, stock and load laws still read every lead.

**Not served, and named.** The Offset rings fallback, the bored lanes of
Trochoidal and the levels planned round a Do not touch item take no arc
leads. Each says so in a note, and its leads are in the count of the
warning.

**Changed for files that ask it.** `arc_xy` was readable on 2D Adaptive
before (over MCP): it shrank the arc or left it out, on the first pass of a
level only. It now means the lead-in of each pass. This holds also for a 2D
Pocket on the Adaptive strategy, which runs the same plan. Its unset radius
is now 10 % of the tool diameter, not the whole diameter. A file that does
not set `arc_xy` is the same to the byte.

**No project version step.** The new fields are written only when they are
not the default. A CamCraft before this one drops them and cuts straight
leads, which is a safe path.

**Dropped.** A search for another side or another start of a lead; a smaller
arc where the asked one does not fit; a refusal of the
operation; a refusal of a lead radius under the minimum cutting radius; a
true G18/G19 arc for the vertical part (it is posted as short lines within
tolerance; the arc stays a value up to one function, `lead_rise`).

**Cost to change.** Low. The leads are a step after the plan
(`adaptive/leads.rs`, `pocket_leads.rs`); the exemption is one filter
(`crossing_lead.rs`).
