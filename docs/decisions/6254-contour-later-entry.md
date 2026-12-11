## #6254 - 2D Contour: a later piece or a later ring that dives into uncut stock names its stand-in

**Decided (PR #6263, kept).** Where the contour's ring-to-ring link ends in
an axial plunge into stock that the level has not cut
(`plunge_law::into_solid`, over the stock footprint, the tool centre-cutting),
and the asked entry of that engagement is not Plunge, the plunge is a named
stand-in dive: one `entry:` note per site ("... axial dive into uncut stock
instead at (x, y) ...", a new tail of `entry_warn::STAND_IN_TAILS` that
`is_stand_in_dive` reads) and the marker `STAND_IN_DIVE_NOTE`, so
`entry_warnings` posts one `StandInDive` warning that counts them (#5730).
This covers both paths of the issue: a later clipped piece of an avoid
contour, and a ring after a keep-down link that failed its proof. On both
paths the asked entry is `p.entry` on the first level and the level arm
`p.links.arm(p.entry)` below it, as `ring_entry` reads it: a level
transition applies only from one level down to the next, so a Plunge
transition does not make a first-level piece's plunge the asked entry. The avoid
contour's failed wall arc now writes the same `entry:` note as the plain
contour (`contour.rs`).

**Decided (re-apply after the revert #6485, main red #6484).** PR #6263 made
the user's part (`testdata/models/Milling-test.step`) verify with
`StandInDive { at: 2, dives: 4 }` in two app tests. Each of the four dives
is a real axial plunge into stock that the level had not cut (the lead-in of
the inner ring, one per level, Z 15 down to Z 0). They are of two kinds, and
each is fixed by its own rule; no safety check is loosened:

1. `level_links` `pass_keep_down` (Arc entry, keep-down pass link): the
   wall-side arc is skipped on a keep-down ring link; the proof failed (the
   link would cross passes or leave the proved area), the tool lifted and plunged where the user asked for
   an Arc. That is the issue's own defect, and the toolpath changes: a
   keep-down link that fails its proof now enters the wall side by the asked
   arc from the hop plane, as the retract links do (`contour::emit_band`,
   `contour_avoid_emit::emit_band_avoid`). On the user's part the arc fits,
   so no dive is left. Where the arc does not fit, the fallback dive is named
   (rule 2). `contour_ring_link::ring_dive` holds the hop and dive that
   `ring_link` posted, so this path does not prove (and count) the failed
   keep-down link twice.
2. `lead_approach` with a 3 mm lead-in extension (Arc entry, the planar
   links): the arc was tried and refused, and the note `entry: no arc fits
   beside the wall at the lead-in (x, y) - ...; grazing dive there instead`
   already names the dive at that very point as the arc's stand-in. That is
   the same named graze that `contour_step::engage_level` posts on the first
   ring of every level, which the verify has always accepted. #6263 named it
   a second time as an unnamed stand-in; that was a false positive of the new
   check. `ring_link` and `ring_dive` now take `asked: Option<Entry3D>`; `None`
   means a note already names this dive, and the caller passes `None` only
   where it tried the arc at that lead-in and wrote that note. Every other
   ring-to-ring dive into uncut stock keeps its stand-in note and warning.

**Why.** The issue's "Done means" allows the asked entry, a named stand-in,
or a refusal. Rule 1 gives the asked entry where it fits, which is better
than a named dive; rule 2 keeps one name per dive. A centre-cutting tool may
legally plunge, so a dive that remains is kept and named (Prime Directive: no
silent plunge into solid); a tool that is not centre-cutting is refused there
by the plunge law's guard.

**Dropped.** Changing the app tests' "verifies silent" expectation to accept
the `StandInDive`: on the keep-down path the asked arc fits, so the dive was
avoidable; on the extension path the dive was already named. Engaging the
asked helix or ramp at each later clipped piece (`engage_level`): it needs the
entry room of each piece (the centre and the certified region of the avoid
contour are per ring, not per piece); a larger change with new geometry,
left for a follow-up. A refusal: the plunge is legal for a centre-cutting
tool.

**Cost to change later.** Low: the arc after a failed keep-down proof is one
branch in each emitter; the stand-in is one call in `ring_dive`.
