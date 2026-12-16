# Steered 2D Adaptive is its own operation

Supersedes the "2D Adaptive, method Steered" shape of `steered-app-arm.md`
and `adaptive-steered-adapter.md`. The planner, the entries (air seat on a
vertical arc, helix into material) and the XY lead arcs are unchanged; only
where the user meets them moved.

## Decisions

- **New kind `OpType::SteeredAdaptive2D`** ("Steered 2D Adaptive", caption
  "Steered", digest tag 51, ordinal 51). It is appended to `KindInfo::ALL`
  (stored ids never move); the ribbon lists it in the Milling 2D section by
  its row. Its own glyph `op-steered-adaptive2d`.
- **New params `OpParams::SteeredAdaptive2D`**: the 2D Adaptive fields its
  planner reads (heights, stepdown, feeds, climb, entry and helix radius,
  links, optimal load, `tune`, tilt, pass start, picks, loop sides and stock
  contour). It has no `method`, `troch`, `blend_turns`/`blend_radius`,
  `rest` or `corner_relief`, so none of them can be set and ignored.
- **File word `steered_adaptive2d`**, with the lead radii keys
  (`vertical_lead_in`, `vertical_lead_out`, `xy_lead_radius`). An older
  reader does not know the kind and refuses the file. No version step.
- **Compatibility patches removed** (none of this ever reached `main`):
  `AdaptiveMethod::Steered` and `AdaptiveMethod::ALL_2D`; the file's
  `method: steered` word; the lead radii keys on the 2D Adaptive file; the
  `SteeredAsks` / `steered_refusal` refusals of rest, corner relief, arc
  turns and Trochoidal settings; `vlead_refusal` (Spiral and Trochoidal
  refusing a lead radius); the digest byte `0xA7`; 3D Pocket's named
  refusal of Steered; MCP's `steered_edit_refusal`; the Steered entry in the
  2D Adaptive Method combo and its lead rows. 2D Adaptive's Spiral and
  Trochoidal paths and digests are as they were.
- **Kept, as geometry refusals at generate** (`steered_geometry_refusal`):
  "Do not touch" items (also refused earlier: the kind is not in
  `do_not_touch_applies`), an open-edge band, clearing around the part.
  Text: `Steered 2D Adaptive does not read <what>: use 2D Adaptive for this
  area`.
- **Pre-drilled entry** is not read by the steered plan; the kind is left
  out of the pre-drilled kinds, so `sane` refuses the switch by name.
- **Microlift row now shows** on the Steered page: the steered adapter reads
  `tune.lift()`, which the method shape hid (only Spiral showed it).
  `microlift_refusal` judges it as for Spiral.
- **Tests**: `steered_method.rs` became `steered_op.rs` (kind, file word,
  digest pins, no Steered method). The acceptance fixture keeps a test-side
  `AdaptiveMethod { Spiral, Trochoidal, Steered }`; `lower` makes a
  `SteeredAdaptive2D` for Steered. The four refusal tests of options the
  kind no longer has were dropped; the around-the-part refusal stays.

## Dropped

- Keeping a load-time migration of `method: steered` files into the new
  kind: no released build wrote the word, and the request was to remove the
  compatibility patches.
- Sharing `OpParams::Adaptive2D` under a second `OpType`: the kind would
  still carry fields it ignores.
