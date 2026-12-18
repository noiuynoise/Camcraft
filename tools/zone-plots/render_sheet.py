#!/usr/bin/env python3
"""Plan-view sheet of the zone plan's 2D layer."""
import json, math, sys, textwrap, glob, os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.path import Path
from matplotlib.patches import PathPatch, Circle
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

C = dict(stock="#8a8a8a", keep_fill="#cfcfcf", keep_edge="#1a1a1a", remove="#ead7ae", unreach="#f4a6c6",
         spiral="#1f5fd1", troch="#d0247a", neck="#e07b00", link="#13804a", linkcut="#e8000b", wall="#6a4ce2", open="#00a884",
         bridge="#222222", zone="#9a7a3c", left="#7cb518", spot="#000000")


BITE = 0.005
REST_MAX = 2.0


def path_of(rings):
    verts, codes = [], []
    for r in rings:
        if len(r) < 3:
            continue
        verts += [tuple(p) for p in r] + [tuple(r[0])]
        codes += [Path.MOVETO] + [Path.LINETO] * (len(r) - 1) + [Path.CLOSEPOLY]
    return Path(verts, codes) if verts else None


def fill(ax, geo, **kw):
    for piece in geo or []:
        p = path_of(piece)
        if p is not None:
            ax.add_patch(PathPatch(p, **kw))


def segs(ax, ss, **kw):
    for a, b in ss:
        ax.plot([a[0], b[0]], [a[1], b[1]], solid_capstyle="butt", **kw)


def bounds(c):
    pts = [p for g in (c["stock"],) for piece in g for r in piece for p in r]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return min(xs), min(ys), max(xs), max(ys)


def runs(pts, mask):
    """Split a polyline into maximal runs of equal mask."""
    out, cur, cm = [], [pts[0]], None
    for i, m in enumerate(mask):
        if cm is None:
            cm = m
        if m != cm:
            out.append((cm, cur))
            cur, cm = [pts[i]], m
        cur.append(pts[i + 1])
    if cm is not None:
        out.append((cm, cur))
    return out


def panel(ax, tx, c, R, box=None):
    if c.get("pending"):
        ax.axis("off"); tx.axis("off")
        ax.set_title(f'{c["id"]}. {c.get("label", "")}', fontsize=11, loc="left", fontweight="bold")
        ax.text(0.5, 0.5, c.get("why", "did not finish"), ha="center", va="center", fontsize=12, wrap=True, transform=ax.transAxes)
        return
    x0, y0, x1, y1 = bounds(c)
    m = 18
    span = max(x1 - x0, y1 - y0) + 2 * m
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    ax.set_xlim(cx - span / 2, cx + span / 2)
    ax.set_ylim(cy - span / 2, cy + span / 2)
    if box:
        ax.set_xlim(box[0], box[2]); ax.set_ylim(box[1], box[3])
    ax.set_aspect("equal")
    ax.set_facecolor("white")
    ax.tick_params(labelsize=7)
    ax.grid(True, color="#eeeeee", lw=0.5, zorder=0)
    fill(ax, c.get("remove"), facecolor=C["remove"], edgecolor="none", zorder=1)
    fill(ax, c.get("unreach"), facecolor=C["unreach"], edgecolor="#c0507a", lw=0.6, hatch="xx", zorder=2)
    for z in c.get("spiral", []):
        fill(ax, z, facecolor="none", edgecolor=C["zone"], lw=0.7, ls=(0, (4, 2)), zorder=3)
    for z in c.get("troch", []):
        fill(ax, z, facecolor=C["troch"], alpha=0.10, edgecolor=C["troch"], lw=0.7, ls=(0, (4, 2)), zorder=3)
    fill(ax, c.get("keep"), facecolor=C["keep_fill"], edgecolor=C["keep_edge"], lw=1.6, zorder=4)
    fill(ax, c.get("stock"), facecolor="none", edgecolor=C["stock"], lw=1.4, ls=(0, (6, 3)), zorder=5)
    for e in c.get("edges", []):
        segs(ax, e["wall"], color=C["wall"], lw=3.2, alpha=0.55, zorder=6)
        segs(ax, e["open"], color=C["open"], lw=3.2, alpha=0.7, ls=(0, (5, 3)), zorder=6)
        segs(ax, e["bridge"], color=C["bridge"], lw=1.6, ls=(0, (1.5, 2)), zorder=6)
    # Floor links, thin.
    for ln in c.get("links", []):
        lg = ln["legs"]
        xs = [lg[0][0]] + [l[3] for l in lg]
        ys = [lg[0][1]] + [l[4] for l in lg]
        ax.plot(xs, ys, color=C["link"], lw=0.55, ls=(0, (3, 1.5)), zorder=7)
        for l in lg:
            if len(l) > 6 and l[6] > BITE:
                ax.plot([l[0], l[3]], [l[1], l[4]], color=C["linkcut"], lw=2.0, zorder=8)
    # Passes.
    for w in c.get("walks", []):
        pts, col = w["pts"], C[w["kind"]]
        if len(pts) < 2:
            continue
        for cut, r in runs(pts, w["cut"]):
            ax.plot([p[0] for p in r], [p[1] for p in r], color=col, lw=0.9 if cut else 0.5,
                    alpha=1.0 if cut else 0.55, ls="-" if cut else (0, (1, 1.2)), zorder=9)
        ax.plot(pts[0][0], pts[0][1], marker="o", ms=1.6, color=col, zorder=10)
    # Uncut cells.
    left = c.get("left", [])
    if left:
        ax.scatter([p[0] for p in left], [p[1] for p in left], s=6 if box else 1.5, c=C["left"], alpha=0.9 if box else 0.35, zorder=11, lw=0)
    st = c.get("stats")
    if st and st.get("worst_at"):
        ax.plot(*st["worst_at"], marker="X", ms=9, mew=0.8, color="black", mec="white", zorder=12)
    if c.get("spot"):
        s, hr = c["spot"], c.get("helix_r", 2.0)
        ax.add_patch(Circle(s, R, facecolor="black", alpha=0.08, edgecolor="black", lw=1.0, zorder=12))
        ax.add_patch(Circle(s, hr, facecolor="none", edgecolor="black", lw=0.8, zorder=12))
        ax.plot(*s, marker="*", ms=11, color="black", mec="white", zorder=13)
    if box:
        ax.set_title(f'ZOOM {c["id"]} x {box[0]:g}..{box[2]:g}, y {box[1]:g}..{box[3]:g}: {box[4]}', fontsize=11, loc="left", fontweight="bold")
        tx.axis("off"); tx.text(0, 1, "\n".join(textwrap.wrap(box[5], 110)), va="top", fontsize=9, transform=tx.transAxes)
        return
    ax.set_title(f'{c["id"]}. {c["name"]}  ({c.get("method", "Spiral")}, load {c["load"]:.3f})', fontsize=11, loc="left", fontweight="bold")
    # Text.
    lines = []
    if c.get("refused"):
        lines.append("REFUSED: " + c["refused"])
        if c.get("map_err"):
            lines.append("zone map: " + c["map_err"])
        lines.append(f'plan time {c.get("secs", 0):.0f} s (debug build)')
    if st:
        lines.append(f'passes {st["passes"]} · links {st["links"]} · hops {st["hops"]} · rest {st["rest_pct"]:.2f}% · '
                     f'max load {st["worst"]:.3f} (limit {st["limit"]:.3f}) at ({st["worst_at"][0]:.1f}, {st["worst_at"][1]:.1f})')
        nl = len(c.get("links", []))
        ncut = sum(1 for l in c.get("links", []) if l["max_load"] > BITE)
        lmax = max([l["max_load"] for l in c.get("links", [])] + [0.0])
        gate = []
        if st["crossings"]: gate.append(f'crossings {len(st["crossings"])}')
        if st["hops"]: gate.append(f'hops {st["hops"]}')
        if st["worst"] > st["limit"]: gate.append(f'load {st["worst"]:.3f} > {st["limit"]:.3f}')
        if st["rest_pct"] > REST_MAX: gate.append(f'left {st["rest_pct"]:.1f}% > 2%')
        lines.insert(0, ("CALLER GATE REFUSES (pocket_air_seat): " + ", ".join(gate)) if gate else "caller gates (crossing / hops / load / rest): pass")
        ntr = sum(1 for w in c["walks"] if w["kind"] == "troch")
        nneck = sum(1 for w in c["walks"] if w["kind"] == "neck")
        lines.append(f'plan time {c.get("secs", 0):.0f} s (debug build)')
        lines.append(f'cut {st["cut_len"]:.0f} mm · pass air {st["air_len"]:.0f} mm · link {st["link_len"]:.0f} mm · '
                     f'lane walks {ntr} · neck passes {nneck} · links reading load {ncut}/{nl} (max ae/D {lmax:.3f}) · crossings {len(st["crossings"])} · '
                     f'off-legal {st["off_legal"]:.4f} · min keep dist {st["min_keep"]:.3f} · uncut cells {len(c.get("left", []))}')
    for n in c.get("notes", []):
        lines.append("• " + n)
    txt = "\n".join("\n".join(textwrap.wrap(l, 118, subsequent_indent="   ")) for l in lines)
    if txt.count("\n") > 22:
        txt = "\n".join(txt.split("\n")[:22]) + "\n   …"
    tx.axis("off")
    tx.text(0, 1, txt, va="top", ha="left", fontsize=7.6, family="DejaVu Sans Mono", transform=tx.transAxes)


def legend_handles():
    return [
        Patch(facecolor="white", edgecolor=C["stock"], ls="--", label="stock contour"),
        Patch(facecolor=C["keep_fill"], edgecolor=C["keep_edge"], label="stock to keep (part)"),
        Patch(facecolor=C["remove"], label="stock to remove"),
        Patch(facecolor="white", edgecolor="#bbbbbb", label="air"),
        Patch(facecolor=C["unreach"], edgecolor="#c0507a", hatch="xx", label="unreachable"),
        Patch(facecolor="none", edgecolor=C["zone"], ls="--", label="spiral zone outline"),
        Patch(facecolor=C["troch"], alpha=0.25, edgecolor=C["troch"], ls="--", label="trochoidal zone"),
        Line2D([], [], color=C["wall"], lw=3.2, alpha=0.55, label="wall edge"),
        Line2D([], [], color=C["open"], lw=3.2, ls="--", label="open edge"),
        Line2D([], [], color=C["bridge"], lw=1.6, ls=":", label="bridge edge"),
        Line2D([], [], color=C["spiral"], lw=1.2, label="spiral/clearing pass (cutting)"),
        Line2D([], [], color=C["neck"], lw=1.2, label="clearing pass in a trochoidal (neck) zone"),
        Line2D([], [], color=C["troch"], lw=1.2, label="trochoidal lane loop (cutting)"),
        Line2D([], [], color="#666", lw=0.6, ls=":", label="pass segment cutting nothing (same hue, dotted)"),
        Line2D([], [], color=C["link"], lw=0.6, ls="--", label="floor link (XY)"),
        Line2D([], [], color=C["linkcut"], lw=1.6, label="link leg reading load > bite (0.005 ae/D)"),
        Line2D([], [], marker="*", color="black", ls="", ms=11, label="air descent (helix + tool disc)"),
        Line2D([], [], marker="X", color="black", mec="white", ls="", ms=9, label="max load"),
        Line2D([], [], marker=".", color=C["left"], ls="", ms=5, label="cells left uncut"),
    ]


def main(src, outdir, per_page=6):
    d = json.load(open(src))
    R = d["tool_r"]
    cases = d["cases"]
    pages = [cases[i:i + per_page] for i in range(0, len(cases), per_page)]
    for pi, pg in enumerate(pages, 1):
        fig = plt.figure(figsize=(30, 23), dpi=100)
        gs = fig.add_gridspec(4, 3, height_ratios=[3.1, 1.25, 3.1, 1.25], hspace=0.12, wspace=0.08,
                              left=0.03, right=0.99, top=0.93, bottom=0.01)
        for k, c in enumerate(pg):
            row, col = divmod(k, 3)
            ax = fig.add_subplot(gs[2 * row, col])
            tx = fig.add_subplot(gs[2 * row + 1, col])
            panel(ax, tx, c, R)
        fig.suptitle(f"2D Adaptive zone plan, 2D layer (XY cutting paths), head {d.get('head', '')}, tool Ø10 mm — page {pi}/{len(pages)}",
                     fontsize=16, x=0.03, ha="left", y=0.995)
        fig.legend(handles=legend_handles(), loc="upper left", ncol=9, fontsize=9.5, frameon=False,
                   bbox_to_anchor=(0.03, 0.975))
        out = os.path.join(outdir, f"sheet{pi}.png")
        fig.savefig(out)
        plt.close(fig)
        print(out)


def crops(src, outdir, boxes, name):
    d = json.load(open(src))
    by = {c["id"]: c for c in d["cases"]}
    fig = plt.figure(figsize=(30, 23), dpi=100)
    gs = fig.add_gridspec(4, 3, height_ratios=[3.1, 0.5, 3.1, 0.5], hspace=0.12, wspace=0.08, left=0.03, right=0.99, top=0.93, bottom=0.01)
    for k, (cid, *box) in enumerate(boxes[:6]):
        row, col = divmod(k, 3)
        ax = fig.add_subplot(gs[2 * row, col]); tx = fig.add_subplot(gs[2 * row + 1, col])
        panel(ax, tx, by[cid], d["tool_r"], box)
    fig.suptitle(f"2D layer zoom crops, head {d.get('head', '')}, tool Ø10 mm", fontsize=16, x=0.03, ha="left", y=0.995)
    fig.legend(handles=legend_handles(), loc="upper left", ncol=9, fontsize=9.5, frameon=False, bbox_to_anchor=(0.03, 0.975))
    out = os.path.join(outdir, name); fig.savefig(out); plt.close(fig); print(out)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
    if len(sys.argv) > 3:
        have = {c["id"] for c in json.load(open(sys.argv[1]))["cases"]}
        boxes = [b for b in json.load(open(sys.argv[3])) if b[0] in have]
        for i in range(0, len(boxes), 6):
            crops(sys.argv[1], sys.argv[2], boxes[i:i + 6], f"sheet_zoom{i // 6 + 1}.png")
