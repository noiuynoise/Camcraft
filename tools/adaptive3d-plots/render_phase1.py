#!/usr/bin/env python3
"""Phase 1 sheets of 3D Adaptive: level ladder (side view), regions per level, fine stock per level.

usage: render_phase1.py phase1.json OUTDIR
"""
import json, os, sys
from common import *

data, out = json.load(open(sys.argv[1])), sys.argv[2]
os.makedirs(out, exist_ok=True)

for c in data["cases"]:
    name, passes = c["name"], c["passes"]
    x0, x1, y0, y1 = bounds(c["stock"], 0)
    ymid = 0.5 * (y0 + y1)

    # 1. Level ladder, side view.
    fig, ax = plt.subplots(figsize=(9, 5))
    ax.add_patch(plt.Rectangle((x0, c["bottom"]), x1 - x0, c["top"] - c["bottom"], fc="#f2f2f2", ec=STOCK))
    for (a, b) in section_xz(c["mesh"], ymid):
        ax.plot([a[0], b[0]], [a[1], b[1]], color="k", lw=2)
    for i, p in enumerate(passes, 1):
        style = dict(color="#1f77b4", lw=1.6) if not p["fine"] else dict(color="#ff7f0e", lw=1.0, ls="--")
        if p.get("skipped"):
            style.update(alpha=0.35)
        ax.plot([x0, x1], [p["z"], p["z"]], **style)
        tag = f"{i}" + (" (skip)" if p.get("skipped") else "")
        ax.text(x1 + 0.5, p["z"], tag, va="center", fontsize=8, color=style["color"])
    ax.axhline(c["top"], color="k", lw=0.6, ls=":")
    ax.text(x0, c["top"] + 0.3, "Top Z", fontsize=8)
    ax.axhline(c["bottom"], color="k", lw=0.6, ls=":")
    ax.set_title(f"{name}: levels in cut order (solid coarse {c['coarse']} mm, dashed fine {c['fine']} mm), section at Y={ymid:g}")
    ax.set_xlabel("X (mm)"); ax.set_ylabel("Z (mm)"); ax.set_aspect("equal"); ax.set_xlim(x0 - 2, x1 + 8)
    fig.tight_layout(); fig.savefig(os.path.join(out, f"{name}_1_ladder.png"), dpi=110); plt.close(fig)

    # 2. Region sheet, one panel per level, in cut order.
    fig, axs = grid(len(passes))
    for i, (ax, p) in enumerate(zip(axs, passes), 1):
        draw_region(ax, p["area"], fc=AREA, ec="#3182bd", lw=0.6)
        draw_region(ax, p["keep"], fc=KEEP, ec=KEEP, alpha=0.75, lw=0.6)
        draw_region(ax, p["section"], fc="none", ec="k", lw=0.9, hatch="////")
        outline(ax, c["stock"])
        ax.set_title(f"#{i} {'fine' if p['fine'] else 'COARSE'} z={p['z']:g}", fontsize=9)
        ax.set_aspect("equal"); ax.set_xlim(x0 - 2, x1 + 2); ax.set_ylim(y0 - 2, y1 + 2); ax.tick_params(labelsize=6)
    fig.suptitle(f"{name}: blue = machinable area, red = part keep-out (section + overhang shadow), hatched = plain section at the plane, grey = stock outline")
    fig.tight_layout(); fig.savefig(os.path.join(out, f"{name}_2_regions.png"), dpi=100); plt.close(fig)

    # 3. Fine stock sheet: what each fine level receives.
    fines = [(i, p) for i, p in enumerate(passes, 1) if p["fine"]]
    if fines:
        fig, axs = grid(len(fines))
        for ax, (i, p) in zip(axs, fines):
            draw_region(ax, p["below"], fc=SWEPT, ec="none", alpha=0.8)
            draw_region(ax, p["stock"], fc=GIVEN, ec="#e6550d", lw=0.6, alpha=0.9)
            draw_region(ax, p["keep"], fc=KEEP, ec=KEEP, alpha=0.75, lw=0.6)
            outline(ax, c["stock"])
            ax.set_title(f"#{i} fine z={p['z']:g}" + ("  SKIPPED (no band)" if p["skipped"] else ""), fontsize=9)
            ax.set_aspect("equal"); ax.set_xlim(x0 - 2, x1 + 2); ax.set_ylim(y0 - 2, y1 + 2); ax.tick_params(labelsize=6)
        fig.suptitle(f"{name}: orange = stock the fine level receives (outline minus what passes below swept), green = swept below, red = part")
        fig.tight_layout(); fig.savefig(os.path.join(out, f"{name}_3_fine_stock.png"), dpi=100); plt.close(fig)
print("wrote", out)
