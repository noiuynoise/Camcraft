#!/usr/bin/env python3
"""Plan-view small multiples of the prototype's regions, edges and paths."""
import html, json, math, sys

LIGHT = {"surface": "#ffffff", "page": "#f9f9f9", "ink": "#191919", "ink2": "#666666", "keep": "#d9d9d9",
         "cut": "#257de0", "air": "#f47230", "open": "#00b894", "mat": "#f2a600", "troch": "#ee7fac",
         "wall": "#6a4ce2", "plunge": "#191919"}
PANEL, PAD = 460, 8


def ring_path(rings, X, Y):
    return " ".join("M" + " L".join(f"{X(p[0]):.2f},{Y(p[1]):.2f}" for p in r) + " Z" for r in rings)


def geo_path(polys, X, Y):
    return " ".join(ring_path(p, X, Y) for p in polys)


def seg_path(segs, X, Y):
    return " ".join(f"M{X(a[0]):.2f},{Y(a[1]):.2f} L{X(b[0]):.2f},{Y(b[1]):.2f}" for a, b in segs)


def panel(c, idx, R):
    pts = [p for poly in c["remove"] for r in poly for p in r]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    m = 16
    x0, y0, x1, y1 = min(xs) - m, min(ys) - m, max(xs) + m, max(ys) + m
    span = max(x1 - x0, y1 - y0)
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    s = (PANEL - 2 * PAD) / span
    X = lambda x: PAD + (x - (cx - span / 2)) * s
    Y = lambda y: PAD + ((cy + span / 2) - y) * s
    o = [f'<svg viewBox="0 0 {PANEL} {PANEL}" width="{PANEL}" height="{PANEL}" role="img" aria-label="{html.escape(c["fixture"])}">',
         f'<clipPath id="k{idx}"><rect width="{PANEL}" height="{PANEL}"/></clipPath><g clip-path="url(#k{idx})">']
    o.append(f'<path d="{geo_path(c["stock"], X, Y)}" class="stockline" fill-rule="evenodd"/>')
    o.append(f'<path d="{geo_path(c["keep"], X, Y)}" class="keep" fill-rule="evenodd"><title>stock to keep</title></path>')
    for z in c["spiral"]:
        o.append(f'<path d="{geo_path(z, X, Y)}" class="zsp" fill-rule="evenodd"><title>stock to remove: spiral zone</title></path>')
    for z in c["troch"]:
        o.append(f'<path d="{geo_path(z, X, Y)}" class="ztr" fill-rule="evenodd"><title>stock to remove: trochoidal zone</title></path>')
    for e in c["edges"]:
        if e["wall"]:
            o.append(f'<path d="{seg_path(e["wall"], X, Y)}" class="wall"/>')
        if e["open"]:
            o.append(f'<path d="{seg_path(e["open"], X, Y)}" class="open"/>')
        if e["bridge"]:
            o.append(f'<path d="{seg_path(e["bridge"], X, Y)}" class="bridge"/>')
    groups = {"rapid": [], "cut": [], "air": []}
    arrows, entries = [], []
    run = 0.0
    for mv in c["moves"]:
        a, b = mv["a"], mv["b"]
        if mv["k"] == "rapid":
            groups["rapid"].append((a, b))
            continue
        if mv["k"] == "plunge":
            if abs(a[0] - b[0]) < 1e-9 and abs(a[1] - b[1]) < 1e-9:
                entries.append(("plunge", b))
            else:
                groups["cut" if mv.get("cut") else "air"].append((a, b))
                if not entries or entries[-1][0] != "helix" or math.dist(entries[-1][1][:2], b[:2]) > 12:
                    entries.append(("helix", b))
            continue
        groups["cut" if mv.get("cut") else "air"].append((a, b))
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        run += d
        if run > 9 and d > 0.2:
            run = 0
            arrows.append(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, math.degrees(math.atan2(-(b[1] - a[1]), b[0] - a[0]))))
    for cls in ("rapid", "air", "cut"):
        if groups[cls]:
            o.append(f'<path d="{seg_path(groups[cls], X, Y)}" class="{cls}"/>')
    for x, y, ang in arrows:
        o.append(f'<path d="M-4,-3 L3,0 L-4,3" class="arrow" transform="translate({X(x):.2f},{Y(y):.2f}) rotate({ang:.1f})"/>')
    for kind, p in entries[:6]:
        o.append(f'<circle cx="{X(p[0]):.2f}" cy="{Y(p[1]):.2f}" r="{R * s:.2f}" class="tool"/>')
        o.append(f'<circle cx="{X(p[0]):.2f}" cy="{Y(p[1]):.2f}" r="3.5" class="entry"><title>{kind} at X {p[0]:.2f} Y {p[1]:.2f}</title></circle>')
    bx, by = PAD + 6, PANEL - 14
    o.append(f'<line x1="{bx}" y1="{by}" x2="{bx + 2 * R * s:.2f}" y2="{by}" class="scale"/><text x="{bx + 2 * R * s + 6:.1f}" y="{by + 4}" class="tick">tool ⌀{2 * R:g} mm</text>')
    o.append("</g></svg>")
    return "".join(o)


def main(src, dst, title):
    d = json.load(open(src))
    R = d["tool_r"]
    css = ";".join(f"--{k}:{v}" for k, v in LIGHT.items())
    out = [f"""<!doctype html><html><head><meta charset="utf-8"><title>{html.escape(title)}</title><style>
:root{{{css}}} body{{background:var(--page);color:var(--ink);font:13px/1.4 system-ui,sans-serif;margin:24px}}
h1{{font-size:18px;margin:0 0 4px}} .sub{{color:var(--ink2);max-width:1200px;margin:0 0 10px}}
.legend{{display:flex;gap:16px;flex-wrap:wrap;color:var(--ink2);margin:6px 0 14px}} .legend svg{{vertical-align:middle;margin-right:5px}}
.grid{{display:grid;grid-template-columns:repeat(3,{PANEL + 12}px);gap:14px}}
.cell{{background:var(--surface);border-radius:6px;padding:6px}} .cap{{font-weight:600;margin:0 0 4px}}
.notes{{color:var(--ink2);font-size:11.5px;margin:4px 2px;max-width:{PANEL}px}}
.stockline{{fill:none;stroke:var(--ink2);stroke-width:1;stroke-dasharray:4 3}}
.keep{{fill:var(--keep)}} .zsp{{fill:var(--mat);fill-opacity:.35}} .ztr{{fill:var(--troch);fill-opacity:.35}}
.wall{{stroke:var(--wall);stroke-width:4;stroke-linecap:round;fill:none}}
.open{{stroke:var(--open);stroke-width:4;stroke-dasharray:9 5;fill:none}}
.bridge{{stroke:var(--ink);stroke-width:1.5;stroke-dasharray:2 3;fill:none}}
.cut{{stroke:var(--cut);stroke-width:1.5;fill:none}} .air{{stroke:var(--air);stroke-width:1.5;fill:none}}
.rapid{{stroke:var(--ink2);stroke-width:.8;stroke-dasharray:2 3;fill:none;opacity:.7}}
.arrow{{fill:none;stroke:var(--ink);stroke-width:1.4;stroke-linejoin:round}}
.tool{{fill:var(--ink);fill-opacity:.07;stroke:var(--ink);stroke-width:1.2}} .entry{{fill:var(--plunge);stroke:var(--surface);stroke-width:1.5}}
.scale{{stroke:var(--ink);stroke-width:2}} .tick{{fill:var(--ink2);font-size:11px}}
table{{border-collapse:collapse;margin:16px 0;font-variant-numeric:tabular-nums}} td,th{{padding:3px 10px;border-bottom:1px solid #e7e7e7;text-align:right}}
td:first-child,th:first-child{{text-align:left}}
</style></head><body><h1>{html.escape(title)}</h1><p class="sub">{html.escape(d.get("subtitle", ""))}</p>
<div class="legend">
<span><svg width="26" height="12"><rect x="1" y="1" width="24" height="10" class="keep"/></svg>stock to keep (tool never enters)</span>
<span><svg width="26" height="12"><rect x="1" y="1" width="24" height="10" class="zsp"/></svg>stock to remove: spiral zone</span>
<span><svg width="26" height="12"><rect x="1" y="1" width="24" height="10" class="ztr"/></svg>stock to remove: trochoidal zone</span>
<span><svg width="26" height="12"><line x1="1" y1="6" x2="25" y2="6" class="wall"/></svg>wall edge (keep across)</span>
<span><svg width="26" height="12"><line x1="1" y1="6" x2="25" y2="6" class="open"/></svg>open edge (air across)</span>
<span><svg width="26" height="12"><line x1="1" y1="6" x2="25" y2="6" class="bridge"/></svg>bridge edge (another zone across)</span>
<span><svg width="26" height="12"><line x1="1" y1="6" x2="25" y2="6" class="cut"/></svg>feed that cuts</span>
<span><svg width="26" height="12"><line x1="1" y1="6" x2="25" y2="6" class="air"/></svg>feed that cuts nothing (lead-in, link)</span>
<span><svg width="26" height="12"><path d="M8,3 L15,6 L8,9" class="arrow"/></svg>direction</span>
<span><svg width="26" height="12"><line x1="1" y1="6" x2="25" y2="6" class="rapid"/></svg>rapid</span>
<span><svg width="26" height="14"><circle cx="13" cy="7" r="6" class="tool"/><circle cx="13" cy="7" r="3" class="entry"/></svg>descent, tool to scale</span>
</div>
<table><tr><th>boundary</th><th>passes</th><th>worst ae/D (1 mm window)</th><th>where</th><th>material left</th><th>cutting feed mm</th><th>non-cutting feed mm</th><th>entries</th></tr>"""]
    for c in d["cases"]:
        st = c["stats"]
        out.append(f"<tr><td>{html.escape(c['fixture'])}</td><td>{c.get('passes', '')}</td><td>{st['worst']:.2f}</td><td>{st['at']}</td><td>{st['left_pct']:.2f}%</td><td>{st['cut_len']:.0f}</td><td>{st['air_len']:.0f}</td><td style='text-align:left'>{html.escape('; '.join(c['notes']))}</td></tr>")
    out.append('</table><div class="grid">')
    for i, c in enumerate(d["cases"]):
        out.append(f'<div class="cell"><p class="cap">{html.escape(c["fixture"])}</p>{panel(c, i, R)}<ul class="notes">' + "".join(f"<li>{html.escape(n)}</li>" for n in c["notes"]) + "</ul></div>")
    out.append("</div></body></html>")
    open(dst, "w").write("".join(out))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else "Open-edge Adaptive spiral: prototype")
