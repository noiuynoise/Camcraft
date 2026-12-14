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
The planner stays strictly inside the verifier: it credits each cut with 12.5 um
less than it sweeps (`lift_swept::FIT`), so it takes at most 5 um of film where
V1 allows 17.5. The thickest film measured on the posted fixtures is 8 um.
A link its straight chord cannot make is routed on cells proved cut whole, so
the route goes round a film that the cell centres miss.

Why: V1 held the post of good plans on films up to 0.14 mm. They are real. The
planner's link law read its grid alone: cells of D / 120 (0.083 mm) judged at
their centres, with a 0.05 mm graze on top, so a film up to about a tenth of a
millimetre stood unseen; and the climb off a pass was not judged at all.

Dropped:
- A wider film in V1: it would hide real stock under a link at feed. Walls of
  0.1 and 0.2 mm, and a 0.1 mm graze of the rim, still block (pinned).
- Only refusing the bad links: without the routing nearly every plan from the air
  lost its links and was not made.

Open: the links of the closed plan (`lift`, `air_links`) still take the grid test
alone. On the L of the acceptance parts (ACC-4) the proved links leave 22.7 %, so
its plan from the air is refused by name and the closed plan cuts it.

Measured (worst film and V1 findings, before and after): 18 plans from the air,
868 findings to 0, 0.141 mm to 0.008 mm; same load, same stock left.

Cost to change later: low. One constant, one proof.
