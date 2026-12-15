# Design: XY arc leads for the Steered 2D Adaptive method (manager note, delete before report)

Base m/adaptive-contd/xy-leads (from steered-entries eb456e414). Read `.notes/design-entries.md` for the
vertical leads this extends. User decisions: docs/handoff/adaptive-2d/decisions.md DD, DD1-DD6, DE, DF, DG.

## Already on the branch (manager)
- motion `AdaptiveTune.xy_lead: Option<f64>` (mm, one value for in AND out, v1),
  `fn xy_lead(&self, tool_d) -> f64` = set value, else 0.9 * min_radius, else 0.1 D. 0 = no XY arcs.
  `refusal()`: finite and >= 0, message starts "XY lead radius".
- `vlead.rs`: `VArc` gained `xy: Option<XyArc>`; `XyArc { c, r, from, to, ccw }` with
  `XyArc::lead_in(b, d, r, left)` (quarter circle from the `left` side of `d`, from `b - r d + r n`
  heading `-n` to `b` heading `d`), `XyArc::lead_out(a, d, r, left)` (from `a` heading `d` to
  `a + r d + r n` heading `n`), `tangent(p)`, `fan()` (points, `from` left out, `to` exact, sagitta
  <= FAN_SAGITTA), `chords()`.
  Semantics: entry `VArc { at: xy.from, dir: xy.tangent(xy.from), r: rz, xy: Some(x) }`: vertical
  arc lands at `at`, then the XY arc onto the pass start. Exit `VArc { at: xy.to, dir: xy.tangent(xy.to),
  r: rz, xy: Some(x) }`: XY arc off the cut end, then the vertical arc up from `at`.
  `enter`/`leave` already post the XY fan at the cut Z, role `MoveRole::Lead`, cut feed (m.feed).
  Nothing else in the ladder changes: after `enter` the tool stands at the pass start as before.

## Decided (binding for workers)
1. Geometry: quarter circle (90 deg), radius `tune.xy_lead(D)`, never smaller (DF). Side: try
   left of the pass direction first, then right; the first that fits wins (deterministic).
2. Role Lead, cut feed, Feed lines within FAN_SAGITTA (already in `post_xy`).
3. V1 (sim verify/feed_link.rs) judges role Lead as a link: a Lead that cuts standing stock BLOCKS.
   So in v1 the XY arc must be clear of standing stock on the replayed grid: every chord
   `g.clear(p, q, tool_r - GOUGE_TOL - LINK_FIT)` (as the vertical run-in). It meets no stock,
   so its engagement is 0 (<= target, "grows from zero" trivially). An XY arc that really cuts
   needs a V1 change: OPEN, not in v1.
4. Crossing law (a) (sim verify/crossing.rs) has NO DE exception: any proper XY crossing of two
   Feed chords at the same planar Z blocks. So the XY arc must not cross (vlead_map/adaptive_steered
   `hit` / `overlaps`) any planar feed at the cut Z: every item's cut polyline (earlier AND later
   items: `items` is known before the loop), and every XY arc already accepted. Its own pass's
   first segment (entry) / last segment (exit) shares the end point: skip only that touching pair.
   Low floor links ride at rung lift >= MIN_FLOOR_LIFT (Z differs), vertical fans are non-planar:
   neither can cross a planar arc under the law. DE (may cross an EARLIER pass) needs a verify
   change: OPEN, recorded.
5. Gouge: every XY chord `chord_clears_on_lattice(open, p, q)` (legal centres).
6. The vertical arc is proven at the XY arc's far end `A` with `dir` = XY tangent there
   (entry: top disc at `A - rz dir`, run-in capsule to A, open; exit mirrored) - the same
   `Decider::entry/exit` proof, called at A.
7. Order per lead: (i) XY arc + vertical arc at A, left side; (ii) same, right side; (iii) XY misfit:
   no XY arc, the vertical lead decided at the pass point exactly as today (it may itself become
   Straight, counted as today). An XY misfit is counted and its pass point listed. XY arcs only pair
   with a vertical ARC (a Straight vertical lead gets no XY arc in v1: open).
   `xy_lead == 0`: no XY arcs at all, one plain note "adaptive (steered): XY lead radius 0: no XY arcs",
   not a warning.
8. Count: `VLeads.misfit` stays the vertical count; add `VLeads.xy_misfit: usize`. `SteerStop::LeadStraight
   { count }` carries vertical + XY misfits (one warning, `Warning::SteeredLeadStraight`); its text in
   sim warning_text.rs becomes lead-generic ("{count} lead arc(s) ... did not fit and were posted without
   their arc (a straight descent, or no XY arc) ..."). Places: a second plain note
   "adaptive (steered): N XY leads do not fit: none at (x, y), ..." (up to 6 places, as the vertical note).
9. Crossing bookkeeping: `ramps` gets the vertical run-in/run-out at A (not at the pass point); the
   Return's `down` = [vertical run-in start, pass start] as today. The XY chords go into their own list
   for rule 4.
10. Scope: every place a vertical arc is decided now - the walk-0 air seat, each led high join (in and
   out), each level's last exit. Stay-down (low) links: none in v1 (open).
11. Spiral/Trochoidal never read `xy_lead`: a set value under them is refused by name like the vertical
   lead radius ("the Spiral method does not read the XY lead radius: clear it or pick the Steered method").
12. File: `xy_lead_radius: Option<f64>` in the Adaptive2D DTO, `#[serde(default, skip_serializing_if =
   "Option::is_none")]`, mapped next to vertical_lead_*. Digest tag 0xAC. UI row "XY lead radius",
   Auto hint "0.1 D (or 0.9 of the minimum radius)", shown for method Steered like the vertical rows.
   MCP: exactly as the vertical lead fields are exposed.
13. Prime Directive: no unwrap/expect/panic outside tests; deterministic; synthetic shapes only;
   never read testdata/models.
