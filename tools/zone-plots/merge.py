#!/usr/bin/env python3
"""Merge the per-fixture dumps of a parts dir into one sheet JSON.

usage: merge.py PARTS_DIR OUT.json
PARTS_DIR holds <id>.json (one `dump_sheet_plans` run each); a fixture with
no file is drawn as "did not finish" (a plan that was killed). `ONLY` (as
run.sh takes it) keeps those fixtures only.
"""
import json, os, subprocess, sys

ORDER = "A B C D E F G H I J K L M N O P Q R S T U V W X Y Z AA AB AC AD AE AF AG AH AI AJ AK AL AM AN AO E5 H5 P5 V5 AE5 Et Pt Qt Mt Rt Jt E5t P5t Q5t".split()

only = os.environ.get("ONLY", "").replace(",", " ").split()
parts, out = sys.argv[1], sys.argv[2]
cases = []
for i in [i for i in ORDER if not only or i in only]:
    f = os.path.join(parts, f"{i}.json")
    if os.path.exists(f):
        cases += json.load(open(f))["cases"]
    else:
        cases.append({"id": i, "label": "", "name": "", "load": 0, "stock": [], "pending": True,
                      "why": "the zone plan did not finish:\nno refusal, no result"})
head = subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip()
json.dump({"cases": cases, "tool_r": 5.0, "head": head}, open(out, "w"))
print(len(cases))
