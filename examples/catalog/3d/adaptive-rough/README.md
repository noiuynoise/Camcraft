# Adaptive Rough (3D Adaptive and 3D Finish Parallel)

A 36 x 36 x 6 mm clean-room aluminum plate with a steep spherical dome on
top (24 mm base diameter, 10 mm high, top at `Z16`). The stock is a
36 x 36 x 20 mm box, so 4 mm of material is above the dome apex. The dome's
flanks run from near vertical at the foot to flat at the top: the slope a
Z-level rough leaves stairs on.

## What it shows

1. **3D Adaptive (`3D Adaptive rough`, `EM-0600-4FL`):** Roughs the stock
   down to `Z6` (the plate top) in coarse levels 7 mm apart, each one cut at
   full depth with the steered adaptive passes and the optimal load. After
   each coarse level it climbs back up the slab in fine levels 1.75 mm apart,
   each one cutting only the band beside the dome that the passes below it
   did not reach. It leaves 0.3 mm on walls and 0.2 mm on floors for the
   finish. The cut stays 14 mm deep, inside the tool's 15 mm flute.
2. **3D Finish, Parallel (`3D Finish Parallel`, `BN-0600`):** A raster along
   +X with a 1.0 mm stepover takes the short stairs the fine levels left.

## What to look at

- The coarse levels are full-depth adaptive passes; the fine levels are
  short rings that climb the dome. Without the fine levels, the stair on
  the flank would be one coarse stepdown (7 mm) tall.
- A coarse level that must enter material helixes in; a fine level comes
  down in the air the pass below it cleared.
- `cam.verify()` must report no finding before the post. The script stops
  if it does.

## Files

- `model/gen_adaptive_rough_obj.py` - parametric watertight height-field
  generator for the test solid.
- `model/adaptive-rough.obj` - generated triangle mesh imported by
  `build.camscript`.
- `build.camscript` - headless script that builds `adaptive-rough.camproj`
  and posts `adaptive-rough.nc` through CamCraft's undoable commands.
- `adaptive-rough.camproj` - committed project with generated toolpaths.
- `adaptive-rough.nc` - committed Fanuc NC program, verified byte for byte
  in `crates/app/tests/example_catalog.rs`.

## Rebuild and verify

From the repository root:

```sh
cargo xtask catalog --case 3d/adaptive-rough
cargo test -p camcraft-app --release --test example_catalog catalog_3d_adaptive_rough -- --ignored
```
