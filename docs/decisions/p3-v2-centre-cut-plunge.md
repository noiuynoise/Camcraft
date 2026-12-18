## #p3-v2 - Law V2: a plunge into standing stock by a non-centre-cutting tool blocks the post

Decided: law (d5), `verify::centre_cut`. For every non-rapid, non-arc axial
descent (XY travel <= `z_tol`, `to.z < from.z - z_tol`) the footprint of the
tool disc is sampled as law (d4) does; a sample in stock whose depth
`from.z.min(surface_before) - (to.z + lift_at(rho))` is above the d4 graze
value (`thin_stock::GRAZE`, now shared, not copied) convicts, once per move,
with the existing blocking `Warning::CenterCutPlunge { at }`. A NaN depth
convicts. A move law (d4) already named is not named twice. The law is armed
only by the new `VerifyContext::center_cutting == Some(false)`; `None` (tool
not stated) and `Some(true)` keep it silent, so stored verdicts do not move.
Revolve, Rotary and Radial stand down, as in laws (d3) and V1. The app sets
`Some(tool.center_cutting)` at the two milling contexts of `generate.rs`
(the plane-frame context and the world-frame one; the tap-core re-read
inherits it by `..ctx.clone()`).

Why: d4 convicts such a plunge only in the thin-stock zone its footprint
misses. A tool that cannot cut at its centre cannot plunge into standing
stock anywhere; the Prime Directive wants that refused, not passed.

Dropped:
- A new `PlungeNoCentreCut` variant: `CenterCutPlunge` already names this
  crime and already blocks the post; a variant would fork the UI/MCP map.
- Reading only the tool's centre core: the tool states no core radius, so
  the whole disc is read, like d4.

Cost to change later: low. One module, one context field, two app lines.
