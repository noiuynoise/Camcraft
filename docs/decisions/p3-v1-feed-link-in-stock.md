## #p3-v1 - Law V1: a feed link through standing stock blocks the post

Decided: a move whose emitter tagged it `FloorLink`, `AwayLink` or `Lead`
and whose kind is not `Rapid` is judged like law (d) judges a rapid: each
footprint sample of the swept tool disc, in stock, reads
`surface_before(q, i) - (z + lift_at(rho))`; past a 0.02 mm film the move
is convicted once, at its worst sample, with the new blocking
`Warning::FeedLinkInStock { at, mm }`. Revolve, Rotary and Radial modes
stand down, as in law (d). An arc is marched along its own chords (`Move::segments3`, sagitta 0.005 mm), since a link arc can bulge into stock its chord misses. `mm` is always finite (the record is persisted JSON): a NaN depth or a move too long to march reports the stock top over the move's lowest Z.

Why: the 2D Adaptive planner states its links; a link that cuts standing
stock is a silent wrong cut, and the Prime Directive wants it refused.

Dropped:
- Inferring roles from geometry: an untagged or `Cut` move is never judged.
- `at: Point3` (as the brief wrote it): `Point3` has no serde derive and
  `Warning` is a persisted format; every sibling names a move index, so
  `at: usize` fits the UI and MCP matches too.
- Reading `REST_STOCK_FILM` from the motion crate: sim cannot see it, so
  `FEED_LINK_FILM` repeats its 0.02 with a comment.

Cost to change later: low. One module, one variant (add-only), one call
site; the UI maps it to the Collision class and the app to the gouge kind.

## #p3-v1-film - One definition of a clear link, for the planner and for V1

Decided: a feed link is clear when its whole disc, less `LINK_SIDE_FILM`, runs
over stock already cut or over air. The film is a sum of reading errors, not a
load: the 10 um gouge tolerance V1 reads a posted arc's chords within, the
2.5 um arc fit, and the 5 um sagitta a link's own arc is marched at: 17.5 um.
V1 draws its footprint in by it; the zone planner proves every leg of a link
(climb, crossing, landing ramp) clear by the same figure on the swept stock,
exactly (`lift_swept::Swept::link_clear`), besides its grid test.

Why: V1 held the post of good plans on films up to 0.14 mm. They are real. The
planner's link law read its grid alone: cells of D / 120 (0.083 mm) judged at
their centres, with a 0.05 mm graze on top, so a film up to about a tenth of a
millimetre stood unseen; and the climb off a pass was not judged at all.

Dropped:
- A wider film in V1: it would hide real stock under a link at feed. Walls of
  0.1 and 0.2 mm, and a 0.1 mm graze of the rim, still block (pinned).
- The closed plan's links (`lift`, `air_links`) keep the grid test: none of them
  is convicted on the fixtures, and the 3-D planner shares them.

Cost to change later: low. One constant, one proof.

## #p3-v1-lead - A lead at the cutting height may cut, up to the load asked

Decided (the user's DD1, DD2, DD6): a `Lead` move that stays level may cut as a
side cut. V1 holds it when it starts in standing stock, or when its disc reaches
further sideways into the stock that stood before the whole lead than
`VerifyContext::lead_load` (ae/D, the load asked with the planner's 5 %): a
slot, a wall ahead and a thin wall deep in the disc all read past it
(`Warning::LeadOverLoad`). A lead that changes Z, or an operation that states no
load, keeps the old law: no stock at all. The landing (`FloorLink`, or
`Descent { in_air: true }` under V3) may meet no stock; its sloped lines are
marched at their own height, so a floor skin still to cut is seen.

Why: the role alone must not become a hole. The reach is read over the whole
row of lead moves, so short lines cannot each claim a small bite.

Dropped: the contact angle as the measure. An arc that eases tangent into a
straight wall passes a larger contact angle than the cut it ends in, so every
such arc would be refused; the radial depth is what grows from zero to the load.

Cost to change later: low. One module, one context field, one variant.

## #p3-roles - What laws V1 to V3 take on trust, and what stands under it

The laws judge a move by the role its emitter stated. Trusted, so not proved
from the geometry: that a `Cut` is meant to cut, that a `Lead` is a lead, and
that a descent not stated in the air is meant to go down in material.

Decided, so that a lost or a wrong role cannot hide a fault:
- A 2D Adaptive owes the role of every feed move (`VerifyContext::roles_owed`).
  One without it holds the post (`Warning::MoveRoleMissing`, law
  `verify::role_owed`), worded as a fault of the program. An operation that
  does not owe roles is judged as before: pockets and contours share the
  emitters and tag only part of their moves.
- Links routed over the clamps keep the roles (`fixture_route::splice`). They
  were dropped there before the verdicts, so with a clamp in the way V1 to V3
  judged nothing at all.
- A link that says it is a `Cut` is measured like one, whatever its role: its
  load is read on every level that does not walk as the first one does
  (`EngagementExceeded`, advisory). A level lost altogether is `CutTooDeep`,
  advisory: the stock taken at once against the deepest planned level.

Dropped: guessing a role from the geometry. A guess would accept the very
move that the emitter failed to name.

Cost to change later: low. One law, one flag, one measurement.
