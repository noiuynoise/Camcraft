# Design: entries for the Steered 2D Adaptive method (manager note, delete before report)

Base: m/adaptive-2/wire-steered f8b115643 (draft PR #7). Branch m/adaptive-2/steered-entries.

## User/lead orders (binding, decisions.md end, USER 2026-12-15)
- Entry kind (helix, ramp, plunge), ramp/helix angle and helix radius come from the op/tool
  parameters as set. No generator defaults. Missing or not fitting (helix outside the legal
  centres, under the minimum radius) -> refused BY NAME. Never substitute another value or kind.
- A plunge is posted when the op asks for one; V2 still blocks axial feed by a non-centre-cutting tool.
- Ramp/Arc into material stay refused by name in this workstream.
- Helix in material: exempt from the radial load limit, named in the notes; role Descent at the
  plunge feed; first pass starts tangent on the cleared disc.
- Air entries: rapid (G0) straight down to the arc start height, then a vertical arc that ends
  level at the cutting Z, tangent to the pass start; exit mirrored (arc up, then rapid). At the
  walk-0 air seat and every link that comes down or lifts in air. No helix and no ramp in air.
- Arc radius = op field, separate in/out ("vertical lead radius"). Default 10 % of D, or 0.5 R
  under a minimum cutting radius R. 0 = no arc (straight drop, named note). Written only when not
  default (old files byte-identical). Shown in the op UI. Cut feed, role Descent. Run-in proven
  clear of stock (DD1). Not fitting -> straight descent with a visible named warning (DF), never a
  smaller arc. Posted as short lines within the chord tolerance.
- Verify laws unchanged; a firing law means a planner/adapter fix. Deterministic, cancellable.
- Old Spiral/Trochoidal output byte-identical (crates/app/tests/adaptive_byte_identity.rs).
- No unwrap/expect/panic outside tests. Synthetic shapes only.

## Data (worker vlead-field)
- motion `AdaptiveTune` gains `vlead_in: Option<f64>`, `vlead_out: Option<f64>` (mm; None = default).
  `AdaptiveTune::NONE` sets both None. Method
  `pub fn vlead(&self, tool_d: f64) -> (f64, f64)`: each `unwrap_or(default)`,
  default = `min_radius.map_or(0.1 * tool_d, |r| 0.5 * r)`.
  `refusal()`: each set value must be finite and >= 0, message names "vertical lead-in radius" /
  "vertical lead-out radius".
- File DTO (app params.rs, Adaptive2D arm): `vertical_lead_in: Option<f64>`,
  `vertical_lead_out: Option<f64>`, `#[serde(default, skip_serializing_if = "Option::is_none")]`.
  Mapped both ways in params_impl.rs next to `min_cutting_radius`.
- Spiral/Trochoidal do not read it: a set value under those methods is refused by name at
  generate / edit, the way `steered_refusal` refuses Steered-only-unread settings
  ("the Spiral method does not read the vertical lead radius: clear it or pick the Steered method").
- UI: 2D Adaptive page, a row "Vertical lead radius" with In and Out, shown for method Steered;
  empty/auto shows the default; 0 allowed.
- New advisory warning `Warning::SteeredLeadStraight { at: usize, count: usize }`: a vertical
  lead that did not fit and was posted as a straight descent. It rides as a path note
  `steered stop: lead-straight <count>` read by `generate::steered_stops` (same as
  `SteeredStopped`), `at` = first non-rapid move. Advisory in check_class, next free fold key.
  The places go in a plain path note written by the emitter.
  Motion side: `SteerStop::LeadStraight { count: usize }` and the note mapping in generate.rs.

## Helix in material (worker steer-helix-2)
- Start from the earlier WIP m/adaptive-2/steer-helix-start 530baa9b2 (based on 9f1dee00c, an
  older commit): merge it, keep everything base f8b115643 added since (FOOT_CLEAR/feet logic in
  mapped_on, densified/head_holds r2 radius fix in steer/path.rs + plan.rs, radius_tests gate
  reading, clippy fixes). The WIP's diff against f8b115643 shows those as removals: they are NOT
  part of its change.
- The ladder files shared with the old planner (descent_dive, move_role, pocket_hsm EntryRoom,
  pocket_emit, pocket_troch, pocket_air_seat, adaptive_predrilled) may change only so that old
  output stays byte-identical; prefer no change there.
- Refusals pinned by name in tests: helix entry with no radius; helix under the minimum radius;
  no legal centre with room for the helix; ramp/arc entry into material; plunge with a tool that
  is not centre-cutting; plan helix radius != the radius the ladder flies; any ladder fallback note
  (shrunk helix, moved helix, stand-in).
- No 3 mm PIECE_HELIX or other default radius in the generator.

## Air vertical leads (workers vlead-seat, then vlead-links)
Scope (manager's reading, recorded in the decision file): a vertical arc at (1) the walk-0 air
seat of EVERY level (first level via `descend` levels.rs:~397, later levels via `level_link`
ladder_links.rs:112-172 -> `descend`), (2) every HIGH Return (lift to hop, rapid across, down):
exit arc up from the cut end then rapid up; rapid down to the arc top then arc onto the landing,
(3) the lift at the end of each level (`level_link` lift, final `away_lift` pocket_emit.rs:163):
exit arc then rapid. LOW microlift Returns (floor links lifted a rung over cleared floor) are
stay-down links (DD3/DB): no vertical arc, unchanged.

Gating (old output byte-identical): the ladder (levels, ladder_links, microlift, descent,
pocket_emit) is shared with Spiral/Trochoidal/3D. New behaviour only when a new steered-only
Motion field is Some: `Motion::with_vleads(VLeads)` (default None -> today's code path, untouched).
`Return` (adaptive::Return) is NOT changed; per-join arcs ride in VLeads, indexed like `m.micro`.
  pub(crate) struct VArc { at: Point2 /* floor point the arc lands on / leaves */, dir: Point2 /*
    unit XY direction of motion at `at` (entry: the pass start tangent; exit: the cut end tangent) */,
    r: f64 }
  pub(crate) enum VLead { Arc(VArc), Straight /* no arc: Rz 0 or did not fit */ }
  pub(crate) struct VLeads { seat: VLead, joins_in: Vec<Option<VLead>>, joins_out: Vec<Option<VLead>>,
    last_out: VLead }  // joins_* indexed as m.micro; None = low return, unchanged
The steered mapper (`mapped_on`, which holds the replayed grid) decides each VLead and proves it;
the ladder only posts what it is given. Never a smaller radius.

Geometry and posting:
- Entry arc onto `at` at cut z, radius r: starts at XY `at - r*dir`, height z + r, quarter arc in the
  vertical plane through `dir`, ends level at `at` moving along `dir`. Exit = mirror: leaves `at`
  level along `dir`, ends at XY `at + r*dir`, height z + r.
- Before an entry arc: rapid (AwayLink) at the travel plane to XY `at - r*dir`, rapid down to z + r.
  After an exit arc: rapid up to the travel plane.
- The arc is always posted as Feed LINES (chord fan), sagitta <= 0.0025 mm (ARC_FIT_TOL*0.25),
  even in an axis plane (T1 TODO keeps true arcs for later). Feed = cut feed (m.feed).
  Role MoveRole::Descent { in_air: true } for entry and exit arcs, so V3 marches them through stock.
  Reuse entry_arc's fan code where it fits (`arc_lead` with a `clears` that is always true gives the
  fan for a fixed radius when r >= drop; never let it halve the radius).
- Straight (Rz = 0, or the arc does not fit): entry = rapid down to z + lift over `at`, then a
  vertical Feed at the plunge feed to z, role Descent{in_air:true}; exit = today's vertical lift.
Proof (DD1), in the mapper on the replayed grid (the stock standing when that move runs):
- entry: rapid column disc clear at `at - r*dir` (g.clear(s, s, r_tool)), run-in capsule
  g.clear(at - r*dir, at, r_tool - GOUGE_TOL - LINK_FIT) (as ramp_in proves its ramp today);
- exit: g.clear(at, at + r*dir, r_tool - GOUGE_TOL - LINK_FIT) and the disc at `at + r*dir`;
- seat: the same on the initial grid, dir = walk 0's first heading;
- straight fallback: g.clear(at, at, r_tool - GOUGE_TOL - LINK_FIT), else refused by name (as today).
  The arc must also stay inside the legal centres (`open`) along the run-in/out.
- A misfit arc -> Straight + count it: SteerStop::LeadStraight { count } (one per plan, total in+out)
  and one plain path note "adaptive (steered): N vertical leads do not fit: straight at (x, y), ..."
  Rz = 0 set -> Straight with one note "adaptive (steered): vertical lead radius 0: straight descents",
  not a warning.
- The high-Return ramp_in / RAMP_BACKS ramp is not used when VLeads are on (no ramp in air).
- Crossing law: the mapper's `ramps` (descending runs, Rule::Tail) must include each entry arc's
  XY run-in (at - r*dir -> at) and each exit run-out, so later links are checked against them.
- Radii: (r_in, r_out) = pz.links.tune.vlead(pz.tool_diameter).
