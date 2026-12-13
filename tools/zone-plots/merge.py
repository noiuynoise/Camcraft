#!/usr/bin/env python3
"""Merge the per-fixture dumps of a parts dir into one sheet JSON.

usage: merge.py PARTS_DIR OUT.json
PARTS_DIR holds <id>.json (one `dump_sheet_plans` run each); a fixture with
no file is drawn as "did not finish" (a plan that was killed).
"""
import json, os, subprocess, sys

ORDER = "A B C D E F G H I J K L M N O P Q R S T U E5 H5 P5 Et Pt Qt Mt Rt Jt E5t P5t Q5t".split()

parts, out = sys.argv[1], sys.argv[2]
cases = []
for i in ORDER:
    f = os.path.join(parts, f"{i}.json")
    if os.path.exists(f):
        cases += json.load(open(f))["cases"]
    else:
        cases.append({"id": i, "label": "", "name": "", "load": 0, "stock": [], "pending": True,
                      "why": "the zone plan did not finish:\nno refusal, no result"})
head = subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip()
json.dump({"cases": cases, "tool_r": 5.0, "head": head}, open(out, "w"))
print(len(cases))
