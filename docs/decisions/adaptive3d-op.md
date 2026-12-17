# 3D Adaptive is its own operation (phase 3 of the 3D adaptive design)

The operation kind for the 3D adaptive roughing design ("3D adaptive
roughing design", phases 1 to 4). This record covers phase 3: the kind, its
parameters, its file word, its page and its glyph. The motion core
(`machining3d::adaptive3d`, phases 1 and 2) lands separately; until it does,
generation refuses by name through a stand-in with the core's signature.

## Decisions

- **New kind `OpType::Adaptive3D`** ("3D Adaptive", caption "3D Adaptive",
  digest tag 53, ordinal 53; Rotary Guided took 51 and the Steered split 52
  on andrew-main), appended at the end of the enum and of
  `KindInfo::ALL` so stored ids never move (the mid-enum lesson of the
  Steered split, fixed in b1c7acc). `Mode::Area`, `Section::Mill3D`,
  `tk::FLAT_MILLS`. Its own glyph `op-adaptive3d`.
- **New params `OpParams::Adaptive3D`**: the Steered 2D Adaptive fields its
  planner reads, plus `fine_stepdown` and `axial_stock_to_leave`.
  `stock_to_leave` is the radial (wall) allowance, passed to the planner as
  its wall allowance; `axial_stock_to_leave` (floor) is passed to the core,
  which reads the keep-out that far below each plane. No `tilt` and no
  `picks` (rev 1 has no 3+2 index and no start/exit picks). `stepover` is
  kept inert, as on Steered, for the retype law. `loops` is carried for the
  stock contour; its sides stay empty until area filters exist.
- **Seed**: the carried coarse stepdown, fine stepdown a quarter of it, both
  allowances 0, entry Helix radius 1, links `PLANAR`.
- **File word `adaptive3d`** (an explicit rename, as for `pocket3d`), new
  keys `fine_stepdown` and `axial_stock_to_leave`. The mirror lives in its
  own file, `project/adaptive3d_dto.rs`. An older reader refuses the file.
  No version step.
- **Edit-time refusals**: a negative or non-finite fine stepdown or axial
  allowance. A fine stepdown at or above the coarse stepdown is accepted and
  means no fine levels. The level count is judged at generate, where the
  heights are resolved.
- **Generate**: `operation/adaptive3d_op.rs` holds the arm's body. The arm
  resolves the stock outline (or the declared contour, through the job's
  stock contour prism), collects the bodies (own part when kept, kept parts,
  neighbours), builds `PocketParams` as the Steered arm does, runs the tune
  refusals, calls the core, then the minimum-radius check and the link feed.
  "Do not touch" items and a 3+2 frame are refused by name.
- **Verify**: the kind verifies with the model in hand (the `VerifyContext`
  model match, as 3D Pocket), against the stock outline. The allowance the
  gouge laws trust is the smaller of the two (`stock_to_leave_of`).
- **Warning `Adaptive3DCarriedDown`** (advisory): the core reports each
  case where a lower cut would have collided with stock an upper level left;
  the arm writes it as a path note and verify reads it back, as the Steered
  stops are. The Steered stop warnings are not raised for this kind.
- **Laws that list kinds**: flute law (`judged`), thin stock (`thin_missed`),
  heights, posting, setup sheet, cutting rows (`plunge_stepdown` is the
  coarse step), material region and source (the silhouette, as 3D Pocket),
  part-kept kinds, stock contour (declared, view, gate, digest, pick, page).
- **Page** `adaptive3d_pane.rs`: the Steered page less the orientation
  editor, with Coarse stepdown and Fine stepdown on Heights and Radial and
  Axial stock to leave on Passes. The Geometry tab shows the stock contour
  section for this kind whatever its source.
- **Guide**: a "3D Adaptive" section in `operations-3d.md` and its picture
  in `operation-paths.svg`.

## Dropped

- A single stock-to-leave value: Andrew chose separate radial and axial
  values.
- Carrying `tilt` and `picks` empty "for later": a field that is always
  ignored is what the Steered split removed.
- Writing the DTO inline in `params.rs`/`params_impl.rs`: a separate file
  keeps the shared files' diff to a few lines.
