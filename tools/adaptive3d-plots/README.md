# adaptive3d-plots

Dev tools (not part of the build): the picture sheets of 3D Adaptive
(`crates/motion/src/machining3d/adaptive3d`) on four hand-built parts: a 45
degree wedge, a pyramid, a mushroom with an overhanging cap, and a block.
Needs `python3` with `matplotlib` and `numpy`.

Phase 1 (geometry only, a ring stand-in for the planner, seconds):

```sh
mkdir -p /tmp/a3d
ADAPTIVE3D_PLOT_JSON=/tmp/a3d/phase1.json cargo test -p camcraft-motion --lib adaptive3d::plots -- --ignored
python3 tools/adaptive3d-plots/render_phase1.py /tmp/a3d/phase1.json /tmp/a3d/phase1
```

Sheets per part: `<part>_1_ladder.png` (levels in cut order on the part's
section), `<part>_2_regions.png` (stock outline, keep-out, machinable area
per level) and `<part>_3_fine_stock.png` (the stock each fine level receives).

Phase 2 (the real Steered 2D Adaptive planner, minutes, release):

```sh
ADAPTIVE3D_PLOT_JSON=/tmp/a3d/phase2.json cargo test -p camcraft-motion --release --lib adaptive3d::heavy::dump_phase2 -- --ignored
python3 tools/adaptive3d-plots/render_phase2.py /tmp/a3d/phase2.json /tmp/a3d/phase2
```

`ADAPTIVE3D_ONLY=wedge,mushroom` limits the parts. Sheets per part:
`_4_toolpaths` (each pass over its stock and keep-out), `_5_side` (every
cutting move on XZ, coloured by pass order), `_6_stock_sim` (dexel stock
left above the part after the coarse levels and after the whole operation)
and, for `wedge_stop_short`, `_7_stop_short` (a coarse level forced to leave
an island, and the levels below it held off that column).

Phase 4 (the acceptance fixtures through the app, about 15 minutes, release):

```sh
ADAPTIVE3D_ACC_JSON=/tmp/a3d/acc.json cargo test -p camcraft-app --release --test adaptive3d_acceptance dump_pictures -- --ignored
python3 tools/adaptive3d-plots/render_phase4.py /tmp/a3d/acc.json /tmp/a3d/phase4
```

Sheets: `acc_1_heat.png` (the stock left above the cutter's ideal reach on
every fixture, as the acceptance checker judges it) and
`acc_2_fine_stepdown.png` (the dome at fine stepdowns off, 1.25, 2.5 and 5:
the heat map, the cut time, the stock left and the generation time).
