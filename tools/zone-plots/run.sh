#!/usr/bin/env bash
# Plot sheet of the 2D Adaptive zone plan (#6102): dump every fixture's plan
# (the ignored test `dump_sheet_plans`), merge, render, scan. Dev tool, ours.
#
# usage: tools/zone-plots/run.sh OUTDIR
# env:   CARGO_TARGET_DIR  a private target dir (never share one between worktrees)
#        ONLY="E5t Q5t"    some fixtures only (space or comma separated)
#        JOBS=8            fixtures run in parallel, one process each
#        PROFILE=release   build the test binary in release (R/Rt take ~23 min in debug)
#        TIMEOUT=0         seconds per fixture, 0 = none; a killed one is drawn "did not finish"
#        PY=python3        python with matplotlib and shapely
set -euo pipefail

out=${1:?usage: run.sh OUTDIR}
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../.." && pwd)
py=${PY:-python3}
jobs=${JOBS:-8}
timeout_s=${TIMEOUT:-0}
all="A B C D E F G H I J K L M N O P Q R S T U V W X Y Z AA AB AC AD AE AF AG AH AI AJ AK AL AM AN AO E5 H5 P5 V5 AE5 Et Pt Qt Mt Rt Jt E5t P5t Q5t"
ids=${ONLY:-$all}
ids=${ids//,/ }

mkdir -p "$out/parts"
out=$(cd "$out" && pwd)
cd "$root"

profile_args=()
[ "${PROFILE:-debug}" = release ] && profile_args=(--release)

# Build the test binary once and find it.
bin=$(cargo test -p camcraft-motion --lib "${profile_args[@]}" --no-run --message-format=json 2>/dev/null \
  | "$py" -c 'import json,sys
for l in sys.stdin:
    try: m = json.loads(l)
    except ValueError: continue
    if m.get("reason") == "compiler-artifact" and m.get("executable") and m["target"]["name"] == "camcraft_motion":
        print(m["executable"])' | tail -n1)
if [ -z "$bin" ] || [ ! -x "$bin" ]; then
  echo "run.sh: could not build or find the camcraft-motion lib test binary" >&2
  cargo test -p camcraft-motion --lib "${profile_args[@]}" --no-run >&2
  exit 1
fi
echo "binary: $bin"

dump_one() {
  local id=$1 t0 rc
  t0=$(date +%s)
  rm -f "$out/parts/$id.json"
  set +e
  if [ "$timeout_s" -gt 0 ]; then
    SHEET_ONLY=$id SHEET_JSON="$out/parts/$id.json" timeout "$timeout_s" \
      "$bin" --exact machining2d::adaptive::air_zones_dump::dump_sheet_plans --ignored >"$out/parts/$id.log" 2>&1
  else
    SHEET_ONLY=$id SHEET_JSON="$out/parts/$id.json" \
      "$bin" --exact machining2d::adaptive::air_zones_dump::dump_sheet_plans --ignored >"$out/parts/$id.log" 2>&1
  fi
  rc=$?
  set -e
  echo "$id: exit $rc, $(( $(date +%s) - t0 )) s"
}
export -f dump_one
export out bin timeout_s

# One process per fixture, $jobs at a time; a failed one is reported, not fatal.
printf '%s\n' $ids | xargs -P "$jobs" -I{} bash -c 'dump_one "$@"' _ {} | tee "$out/times.txt"

"$py" "$here/merge.py" "$out/parts" "$out/sheet.json"
"$py" "$here/render_sheet.py" "$out/sheet.json" "$out" "$here/boxes.json"
"$py" "$here/scan.py" "$out/sheet.json" >"$out/scan.txt" || echo "run.sh: scan.py failed (see $out/scan.txt)" >&2
ls "$out"/sheet*.png
