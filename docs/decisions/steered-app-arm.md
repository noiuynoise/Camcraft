# Steered app arm (adaptive-2d seam-map step 6)

Wires 2D Adaptive with method Steered through `generate.rs` to
`adaptive_op_steered`. Spiral and Trochoidal stay byte-identical (pinned by
`crates/app/tests/adaptive_byte_identity.rs`, written before any generate.rs edit).

## Decisions

- **Warnings are advisory.** `SteeredStopped { at, rest_pct }` and
  `SteeredLaneClosed { at, share_pct }` do not block the post. A stop is a
  visible, named partial result, not an unsafe path. Dropped: blocking.
- **Stops ride as path notes, like `CornerLeft`.** `generate` keeps its return
  type; `steered_stops(path)` reads the notes back as Warnings. Dropped: changing
  the generate signature (many callers).
- **Refusals by name at generate** (`steered_refusal`, text `the Steered method
  does not read {what}: {option}`): rest machining, "Do not touch" (avoid),
  corner relief, blend turns, open_band, around_band, and Trochoidal-only
  controls (`AdaptiveTrochParams != default`). Dropped: silent ignore.
- **Footprint stock** is computed when `pass_start != Auto || method == Steered`.
- **Closed pocket**: refused by name, no crash, no fallback to Spiral. The test
  fixture meets the planner's "entry refused" text first; the adapter's
  "closed pocket: not supported yet" text is not reached by it.
- **Adapter visibility**: `SteerStop`, `SteeredOut`, `adaptive_op_steered` are
  `pub` and re-exported from `machining2d`; the module-wide `#[allow(dead_code)]`
  is removed; `mapped` is now `#[cfg(test)]` (only tests use it).
- **Check class / fold**: both warnings Advisory in `check_class.rs`; keys 241 and
  242 in `warning_fold.rs`.
- **Pin trimmed to 12 cases** for cost (full run about 440 s in release).
- **Tests**: the Trochoidal-only test uses `max_engagement: 80.0` because the
  default is 90. S is built from a FromModel stock mesh because acceptance
  `contour` is unsupported. `open_band` and avoid refusals are unit-tested only.

## Numbers (release, 0 blocking warnings, post NC OK; only advisory `SetupStockAssumed`)

| Shape | Z levels | Moves | Cut mm | Link mm |
|---|---|---|---|---|
| ACC-2 | 0..15 step 5 | 32441 | 10888.2 | 1941.6 |
| ACC-2 | 3..12 step 3 | 32443 | 10888.2 | 1815.6 |
| S | 0..15 step 5 | 18224 | 7905.0 | 1821.5 |
| S | 3..12 step 3 | 18226 | 7905.0 | 1659.5 |

## Known, not mine

- `clippy -D warnings` on camcraft-motion fails on a pre-existing unused import
  `refuse` in `adaptive/zones/post.rs:12`. Not touched (outside the allowed files).
- `size_tests` and `adaptive_acceptance` failures listed in the brief are unchanged.

## MCP skill text (needs the process route)

Text for `.claude/skills/camcraft-mcp/SKILL.md` (a process file; not edited here):

- 2D Adaptive `method` takes `"spiral"`, `"trochoidal"` or `"steered"`. 3D Pocket
  does not take `"steered"`; `edit_operation` refuses it.
- `add_operation` and `edit_operation` refuse a Steered 2D Adaptive that asks for
  rest machining, corner relief, arc turns (`blend_turns`) or Trochoidal settings,
  with `the Steered method does not read <what>: <fix>`. The refusal leaves the op unchanged.
- Generate also refuses Steered with "Do not touch" items, or with the open-edge or
  around-the-part bands; these depend on the geometry, so they are not known at edit time.

## Picked contour at post

- The whole-program stock simulation at the post reads the SETUP stock, not the picked
  contour (`posting_sim.rs` -> `stock_sim::simulate_for_post` -> `carry::walk` ->
  `stock_grid(setup)`). The setup stock holds at least all the stock the contour declares,
  so the simulation can only see MORE stock than the plan assumed. It can over-block (a
  false RapidInStock). It cannot pass a rapid that is unsafe in the declared stock.
- The test `steered_picked_contour_is_the_plan_stock_and_posts` (release, synthetic) makes a
  Steered ACC-2 with a contour inset 5 mm from the setup stock. It proves: the plan's cuts
  reach less far than the plan on the setup stock and stay within the contour plus one tool
  radius; the first descent is in air and the part stays clear; verify gives no blocking
  warning and says `StockDeclared`; and the post passes.
- Chosen: leave `posting_sim` and `stock_sim` unchanged. Dropped: making the post read the
  contour (outside this task). Not proven: a case where the setup stock would falsely block.
