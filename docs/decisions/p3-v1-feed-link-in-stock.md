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
