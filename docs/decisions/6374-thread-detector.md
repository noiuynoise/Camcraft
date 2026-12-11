## #6374 - Modeled thread detector (slice S2)

**What was decided.** `camcraft_kernel::thread_detect` finds modeled
internal threads in one closed solid while its B-rep and its machining mesh
are both alive. It returns measurements only: the axis, the major and minor
diameters (from the B-rep crest and root surfaces), the extent, the two
ends, the helix (lead, pitch, starts, hand, included flank angle, root and
crest widths, turns, largest residual) and the class B causes that the
geometry shows. It matches no thread table (slice S1), has no caller (slice
S3 wires it into the STEP import) and changes no facet.

- Input is the detector's own view, `ThreadInput` (face kinds, positions,
  triangles, the record face of each triangle). `face_kind` maps a record
  surface: `Plane` and `PlaneThrough` are both planes; a degenerate frame
  reads as `Other`. `detect_step` builds the view from a `StepSolid` and its
  `MachiningMesh`.
- Candidates: crest and root faces (cylinders, and cones under 5 degrees)
  grouped by axis line; concave faces that share mesh sides with B-spline
  faces; radius clusters; the two clusters with the most sides on the
  flanks are crest and root, and any other cluster stays an end face.
  Flanks are the B-spline neighbours whose vertices lie in the crest-root
  band.
- Each boundary chain (mesh sides between a flank and the crest or the
  root) is walked along the mesh, never sorted by height, and fitted alone
  to `s = s0 + k theta`. The four chains of one start are never mixed: the
  two root edges are a root flat apart (P/8 on an ISO thread).
- Starts come from the count of distinct root-edge phases over one lead;
  the four edge phases over one pitch give the widths and, with the depth,
  the included angle.
- An open mesh, the face budget and the cancel token give `NotChecked`,
  never an empty list. Malformed input (indices, lengths, non-finite
  values, a zero radius) is a `KernelError::InvalidInput`.

**Tolerance windows (plan Q14).** Named constants in
`crates/kernel/src/thread_detect.rs`; a later change of one is its own PR
with its pins.

| Constant | Value | Use |
|---|---|---|
| `AXIS_ANGLE_DEG` | 0.01 deg | two faces share an axis direction |
| `AXIS_OFFSET_MM` | 0.005 mm | two faces share an axis line |
| `TAPER_HALF_ANGLE_DEG` | 5 deg | a cone this narrow can be a tapered crest or root |
| `CLUSTER_GAP_MM` | 0.05 mm | radii closer than this are one cluster |
| `CLUSTER_SPREAD_MM` | 0.01 mm | the faces of one cluster agree, or `Tapered` |
| `RADIUS_TOL_MM` | 0.02 mm | flank and chain vertices on the crest-root band, or `Tapered` |
| `FIT_RESIDUAL_MM` | 0.01 mm | largest residual of one chain, or `PitchNotConstant` |
| `LEAD_AGREE_MM` | 0.005 mm | leads of all chains agree, or `PitchNotConstant` |
| `PHASE_TOL_MM` | 0.01 mm | two chain phases are one helix edge |
| `MIN_CHAIN_SPAN_RAD` | pi/2 | a chain turns this far to give a lead |
| `MIN_TURNS` | 2 | full turns, or `Partial` |
| `FLANK_DEG`, `FLANK_TOL_DEG` | 60, 2 deg | included angle, or `FlankAngle` |
| `END_SQUARE_DEG` | 0.5 deg | an end plane is square to the axis |
| `END_BELOW_CREST_MM` | 0.05 mm | a coaxial bore or cone this far under the crest closes the hole |
| `DEFAULT_MAX_FIT_FACES` | 4096 | faces that enter the helix fit |
| `CONCAVE_SLACK` (candidates) | 5 % | area of a crest or root face that may face away from the axis |

**Why.** The plan (revision 5) fixes the algorithm of sections 6.1 to 6.3
and the failure modes of 6.7. The windows are the plan's proposal; the
synthetic M6, M8 and M10 fixtures read exactly inside them, and a vertex
noise of 0.004 mm keeps the reading.

**What was dropped or left for later.**
- The real STEP-text fixture set (plan S2, "a second fixture set"): no
  kernel test helper writes threaded STEP solids, and a generator for
  trimmed B-spline helicoids is a project of its own. The first real STEP
  thread is the public plate model, which slice S3 adds with the import
  wiring. `face_kind` and `detect_step` are the seam it will exercise.
- The zone-only pass for open meshes, sheets and over-budget models
  (feature owner decision Q15): slice S4. Here they give `NotChecked`.
- Known misses with no find, pinned or named: a sharp-V thread (no crest or
  root flats, so no cylinder faces); flank faces that are not B-splines; a
  group with fewer than two concave crest-root clusters (for example crest
  and root faces whose axes disagree).
- `ThreadCause` covers the class B causes that geometry shows (tapered,
  flank angle, multi-start, partial, pitch not constant, not full circle,
  end not buildable) plus `ProfileUnread`. The class split (B1 or B2) and
  the blind-thread cause are for slices S3, S13 and S15; `ends` and
  `through` carry what they need.
- An end ring that steps down to a narrower coaxial bore reads as
  `StepToBore`, not as open, so `through` stays false there.

**Cost to change.** The detector has no caller yet: a change of a window
or of the output shape touches this module and its tests only until S3
merges.
