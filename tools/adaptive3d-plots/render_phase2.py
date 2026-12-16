#!/usr/bin/env python3
"""Phase 2 sheets of 3D Adaptive with the real Steered planner: toolpath per pass, side view of the
whole path, stock simulation before and after the fine levels, and the stop-short case.

usage: render_phase2.py phase2.json OUTDIR
"""
import json, os, sys
import numpy as np
from matplotlib import cm
from matplotlib.colors import Normalize
from common import *

data, out = json.load(open(sys.argv[1])), sys.argv[2]
os.makedirs(out, exist_ok=True)


def segs(moves, kinds):
    for m in moves:
        if m["k"] in kinds:
            p = m["pts"]
            for i in range(0, len(p) - 1, 2):
                yield p[i], p[i + 1]


def plan_lines(ax, moves, color="k", lw=0.5, kinds="f"):
    for a, b in segs(moves, kinds):
        ax.plot([a[0], b[0]], [a[1], b[1]], color=color, lw=lw)


for c in data["cases"]:
    name = c["name"]
    x0, x1, y0, y1 = bounds(c["stock"], 0)
    if "error" in c:
        fig, ax = plt.subplots(figsize=(8, 2)); ax.axis("off")
        ax.text(0, 0.5, f"{name}: REFUSED\n{c['error']}", fontsize=9, wrap=True)
        fig.savefig(os.path.join(out, f"{name}_0_refused.png"), dpi=100); plt.close(fig)
        continue
    passes = c["passes"]

    # 1. Toolpath sheet, one panel per pass.
    fig, axs = grid(len(passes), cols=4, size=4.2)
    for i, (ax, p) in enumerate(zip(axs, passes), 1):
        draw_region(ax, p["area"], fc=AREA, ec="none", alpha=0.5)
        draw_region(ax, p["stock"], fc=GIVEN, ec="#e6550d", lw=0.5, alpha=0.45)
        draw_region(ax, p["keep"], fc=KEEP, ec=KEEP, alpha=0.7, lw=0.5)
        outline(ax, c["stock"])
        plan_lines(ax, p["moves"], "k", 0.45, "f")
        plan_lines(ax, p["moves"], "#2ca02c", 0.9, "p")
        stops = ", ".join(p["stops"]) if p["stops"] else "no stop"
        ax.set_title(f"#{i} {'fine' if p['fine'] else 'COARSE'} z={p['z']:g}  ({stops})", fontsize=8)
        ax.set_aspect("equal"); ax.set_xlim(x0 - 6, x1 + 6); ax.set_ylim(y0 - 6, y1 + 6); ax.tick_params(labelsize=6)
    fig.suptitle(f"{name}: steered toolpath per pass. black = cutting moves, green = plunges/helix, orange = stock given, blue = area, red = part. {c['seconds']:.0f} s")
    fig.tight_layout(); fig.savefig(os.path.join(out, f"{name}_4_toolpaths.png"), dpi=100); plt.close(fig)

    # 2. Side view of the whole path, cutting moves coloured by pass order.
    fig, ax = plt.subplots(figsize=(10, 5))
    ymid = 0.5 * (y0 + y1)
    for (a, b) in section_xz(c["mesh"], ymid):
        ax.plot([a[0], b[0]], [a[1], b[1]], color="k", lw=2.2, zorder=5)
    norm = Normalize(1, max(2, len(passes)))
    for i, p in enumerate(passes, 1):
        col = cm.viridis(norm(i))
        for a, b in segs(p["moves"], "f"):
            ax.plot([a[0], b[0]], [a[2], b[2]], color=col, lw=0.6)
        ax.text(x1 + 6.5, p["z"], f"#{i}{'' if p['fine'] else ' C'}", fontsize=7, color=col, va="center")
    ax.set_title(f"{name}: all cutting moves projected on XZ (every Y), coloured by pass order (C = coarse); part section at Y={ymid:g}")
    ax.set_xlabel("X (mm)"); ax.set_ylabel("Z (mm)"); ax.set_aspect("equal"); ax.set_xlim(x0 - 7, x1 + 12)
    fig.colorbar(cm.ScalarMappable(norm=norm, cmap="viridis"), ax=ax, label="pass #", shrink=0.7)
    fig.tight_layout(); fig.savefig(os.path.join(out, f"{name}_5_side.png"), dpi=110); plt.close(fig)

    # 3. Stock simulation: material left above the part, after coarse levels only and after all.
    fig, axs = plt.subplots(1, 3, figsize=(17, 5.2), gridspec_kw={"width_ratios": [1, 1, 1.25]})
    vmax = c["coarse"]
    for ax, key, title in [(axs[0], "rough", "after the coarse levels only"), (axs[1], "full", "after the whole operation")]:
        g = c[key]
        L = np.array(g["left"])
        ext = [g["x0"], g["x0"] + g["nx"] * g["cell"], g["y0"], g["y0"] + g["ny"] * g["cell"]]
        im = ax.imshow(np.clip(L, 0, None), origin="lower", extent=ext, cmap="magma_r", vmin=0, vmax=vmax)
        gouge = (L < -0.05).sum()
        reach = L[(L > 0.01)]
        ax.set_title(f"{title}\nmax left {L.max():.2f} mm, gouged cells {gouge}", fontsize=9)
        ax.set_aspect("equal")
    fig.colorbar(im, ax=axs[:2], label="stock left above the part (mm)", shrink=0.8)
    # Section of the simulated stock top along Y = mid.
    ax = axs[2]
    for key, col, lab in [("rough", "#d62728", "coarse only"), ("full", "#1f77b4", "with fines")]:
        g = c[key]
        iy = int((ymid - g["y0"]) / g["cell"])
        T = np.array(g["top"])[iy]
        xs = g["x0"] + (np.arange(g["nx"]) + 0.5) * g["cell"]
        ax.step(xs, T, where="mid", color=col, lw=1.2, label=f"stock top, {lab}")
    for (a, b) in section_xz(c["mesh"], ymid):
        ax.plot([a[0], b[0]], [a[1], b[1]], color="k", lw=2)
    ax.set_title(f"section at Y={ymid:g}: part (black) and simulated stock", fontsize=9)
    ax.legend(fontsize=8); ax.set_aspect("equal")
    fig.suptitle(f"{name}: dexel stock simulation ({c['rough']['cell']} mm cells)")
    fig.savefig(os.path.join(out, f"{name}_6_stock_sim.png"), dpi=100, bbox_inches="tight"); plt.close(fig)

    # 4. Stop-short case: the forced island and the levels below it.
    if c.get("island"):
        isl = c["island"]
        lower = [(i, p) for i, p in enumerate(passes, 1) if p["z"] < isl["z"] - 1e-9 and not p["fine"]]
        upper = [(i, p) for i, p in enumerate(passes, 1) if abs(p["z"] - isl["z"]) < 1e-9]
        panels = upper + lower
        fig, axs = grid(len(panels), cols=len(panels), size=5)
        for ax, (i, p) in zip(axs, panels):
            draw_region(ax, p["stock"], fc=GIVEN, ec="#e6550d", lw=0.5, alpha=0.4)
            draw_region(ax, p["keep"], fc=KEEP, ec=KEEP, alpha=0.7, lw=0.5)
            draw_region(ax, isl["loops"], fc="none", ec="#9467bd", lw=1.8, ls="--")
            outline(ax, c["stock"])
            plan_lines(ax, p["moves"], "k", 0.45, "f")
            ax.set_title(f"#{i} z={p['z']:g}" + (" (forced to leave the purple island)" if p in [q for _, q in upper] else " (lower level)"), fontsize=9)
            ax.set_aspect("equal"); ax.set_xlim(x0 - 6, x1 + 6); ax.set_ylim(y0 - 6, y1 + 6)
        warn = "; ".join(f"left at z={w['left_at_z']:g}, met at z={w['hit_z']:g} near ({w['x']:.1f}, {w['y']:.1f})" for w in c["carried"]) or "none"
        fig.suptitle(f"{name}: carry-down warnings: {warn}", fontsize=10)
        fig.tight_layout(); fig.savefig(os.path.join(out, f"{name}_7_stop_short.png"), dpi=100); plt.close(fig)
print("wrote", out)
