#!/usr/bin/env python3
"""Combine zone-plot sheet PNGs (and optional NOTES.md / before-dir) into one self-contained HTML."""
import argparse, base64, glob, html, os, re, datetime

def b64(p):
    with open(p, "rb") as f:
        return base64.b64encode(f.read()).decode()

def sheets(d):
    return sorted(glob.glob(os.path.join(d, "sheet[0-9]*.png")), key=lambda p: int(re.findall(r"\d+", os.path.basename(p))[0])) + \
           sorted(glob.glob(os.path.join(d, "sheet_zoom*.png")))

ap = argparse.ArgumentParser()
ap.add_argument("after", help="dir with sheet*.png (current)")
ap.add_argument("--before", help="dir with sheet*.png to show side by side")
ap.add_argument("--notes", help="markdown notes file to include")
ap.add_argument("--title", default="2D Adaptive zone plan sheet")
ap.add_argument("-o", "--out", required=True)
a = ap.parse_args()

after = sheets(a.after)
before = {os.path.basename(p): p for p in sheets(a.before)} if a.before else {}
parts = [f"<!doctype html><meta charset=utf-8><title>{html.escape(a.title)}</title>",
         "<style>body{font-family:sans-serif;margin:16px;background:#fafafa}img{max-width:100%;border:1px solid #ccc;background:#fff}"
         ".pair{display:grid;grid-template-columns:1fr 1fr;gap:8px}h2{margin-top:32px}pre{white-space:pre-wrap;background:#fff;border:1px solid #ddd;padding:8px}"
         "nav a{margin-right:12px}</style>",
         f"<h1>{html.escape(a.title)}</h1><p>generated {datetime.datetime.now():%Y-%m-%d %H:%M}</p><nav>"]
parts += [f"<a href='#{os.path.basename(p)}'>{os.path.basename(p)[:-4]}</a>" for p in after]
if a.notes: parts.append("<a href='#notes'>notes</a>")
parts.append("</nav>")
for p in after:
    n = os.path.basename(p)
    parts.append(f"<h2 id='{n}'>{n[:-4]}</h2>")
    if n in before:
        parts.append(f"<div class=pair><div><b>before</b><br><img src='data:image/png;base64,{b64(before[n])}'></div>"
                     f"<div><b>after</b><br><img src='data:image/png;base64,{b64(p)}'></div></div>")
    else:
        parts.append(f"<img src='data:image/png;base64,{b64(p)}'>")
if a.notes and os.path.exists(a.notes):
    parts.append(f"<h2 id=notes>Notes</h2><pre>{html.escape(open(a.notes).read())}</pre>")
open(a.out, "w").write("\n".join(parts))
print(a.out, os.path.getsize(a.out) // 1024, "KiB")
