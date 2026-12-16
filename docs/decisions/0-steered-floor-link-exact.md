## #0 - Steered 2D Adaptive: floor links proved on the exact stock

**What was decided.** Before the Steered adapter posts a floor link or a
loop's way-back at the floor, it proves the run on exact geometry: no stock
of the plan's reach may stand in the run's footprint (the capsule of
`r - SIDE_FILM` about it, the same footprint the verifier's feed-link check
takes) once the items before it are cut at the tool's radius, with their
helix or plunge discs. A run that meets stock goes high, as an over link
does (`Via::FloorHigh`, `Via::BackHigh`). This is
`adaptive_steered::floor_run_meets_stock`.

**Why.** The planner judges a floor link on its bit grid (`Stock::clear`),
and that read cannot see stock thinner than a cell. On a 3D Adaptive fine
level of a customer part, a link ran 0.02 mm (one cell) into the band of
stock still standing to the slab top, and the verifier refused the post
("the feed link runs through standing stock (1.288 mm deep)"). A piece the
plan could not enter is the same case: it stays standing, and a later
floor link across it is now caught.

**How it reads.** The footprint is split into boxes until each one is
wholly outside the footprint, wholly cut, wholly outside the reach, or
under 5 um across (`EXACT_RUN_TOL`). A box centre in uncut stock that lies
more than 5 um inside the footprint counts as stock. The chords before the
run are bucketed by the tool radius. On the customer part this costs about
3 ms a link (1.9 s over 538 links), and generation time did not change. A
first version that subtracted `Region::sweep` polygons cost 15 to 70 ms a
link and was dropped. A failed boolean or a spent box budget
(`EXACT_RUN_BOXES`, a count of work) reads as stock, so the link goes high:
it fails closed.

**Considered and dropped.**
- Reading the link on the grid's safe layer, or at a radius grown by a
  cell. Both refuse links that run along the edge of the cut before them,
  which is the common case.
- Lifting every fine-level link over the slab top. Its landing ramps cross
  other levels' feeds.

**Cost to change later.** Low. Phase 4 of the exact arc stock model moves
the planner's link reads onto the exact model, and this proof then
confirms the planner's own answer.
