## 3D Adaptive - the motion core (phase 1: levels, regions and stock)

**Decided.** 3D Adaptive's motion core lives in new files under
`crates/motion/src/machining3d/adaptive3d/`, with one shared line
(`pub mod adaptive3d;`) and one export line in `machining3d/mod.rs`. It
follows the 3D adaptive roughing design (Claude Doc "3D adaptive roughing
design") and Andrew's decisions recorded there: fine passes bottom-up,
the overhang-safe keep-out at every level, separate radial and axial stock
to leave, flat end mills for revision 1, stock from the stock outline or a
picked contour, fine stock from the posted (as-machined) moves, and a level
that stops short still posts with a warning only when a lower cut would
have collided.

- Phase 1: `levels.rs` (`schedule`), `region.rs` (`keep_out`, `area_at`,
  `stock_with_part`), `stock.rs` (`cleared`, `reachable`,
  `band_worth_cutting`, `carried`).

**Choices taken while building, with the reason.**

- *The fine band test opens the band by twice `REST_STOCK_FILM`.* The
  swept area is read short by the film, so without the opening a vertical
  wall would leave a 0.02 mm strip that counts as a band (about 2 mm² on a
  30 mm block) and post an empty fine pass.
- *Carry-down applies to coarse passes only*, as designed. A fine pass's
  remainder lies outside the reach of every lower level (keep-outs nest),
  so it cannot be cut under.

**Constants still to tune (phase 4):** `MIN_FINE_GAP` 0.1 of the fine step,
`BAND_FLOOR_MM2` 1 mm², `CARRY_WIDTH_PER_D` 0.1 of the diameter.
