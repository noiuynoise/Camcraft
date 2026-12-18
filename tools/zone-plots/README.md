# zone-plots

Dev tools (not part of the build): plan-view sheets of the 2D Adaptive zone
plan (`crates/motion/src/machining2d/adaptive/zones`, #6102) on the 55
synthetic fixtures A-U, V-AO (bands of stock narrower than the tool) and their load-0.5 (`5`) and Trochoidal (`t`)
variants. `NOTES.md` is the reading of the sheet at 6905393b2: what each
panel shows and the suspects. The ignored `known 2D bug, see NOTES` tests in
`air_zones_pins.rs` pin the good outcome of each fixture that plans badly.

Needs `python3` with `matplotlib` and `shapely` (for `scan.py`).

## One command: dump, merge, render

From the repository root (each fixture runs in its own process, 8 at a
time; J, K, O take minutes to refuse and R, Rt about 20 minutes, debug build):

```sh
tools/zone-plots/run.sh /tmp/zone-plots
```

It writes `sheet1.png` .. `sheet10.png`, the zoom crops, `sheet.json`,
`scan.txt`, `times.txt` and `parts/<id>.{json,log}` there. Set
`CARGO_TARGET_DIR` for a private target, `ONLY="E5t Q5t"` for some
fixtures, `JOBS=8` for the parallel processes, `PROFILE=release` for a
release test binary (much faster for J, K, O, R, Rt), `TIMEOUT=<s>` to kill
a fixture after that many seconds (drawn "did not finish"), `PY=...` for the
python.

By hand: `SHEET_ONLY=E5t SHEET_JSON=/tmp/x/E5t.json cargo test -p
camcraft-motion --lib dump_sheet_plans -- --ignored`, then `merge.py
PARTS_DIR sheet.json`, `render_sheet.py sheet.json OUTDIR [boxes.json]`
(`boxes.json`: the zoom crops) and `scan.py sheet.json` (the suspect scan).
