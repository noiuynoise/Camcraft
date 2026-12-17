#!/usr/bin/env python3
"""Phase 4 sheets of 3D Adaptive: the leftover-stock heat map of every acceptance fixture (as judged by
the acceptance checker, against the cutter's ideal reach) and the fine-stepdown comparison on the dome.

usage: render_phase4.py acc.json OUTDIR
"""
import json, os, sys
import numpy as np
from common import *

data, out = json.load(open(sys.argv[1])), sys.argv[2]
os.makedirs(out, exist_ok=True)


def heat(ax, c, vmax):
    g = c["grid"]
    L = np.clip(np.array(g["left"]), 0, None)
    ext = [g["x0"], g["x0"] + g["nx"] * g["cell"], g["y0"], g["y0"] + g["ny"] * g["cell"]]
    im = ax.imshow(L, origin="lower", extent=ext, cmap="magma_r", vmin=0, vmax=vmax, interpolation="nearest")
    ax.set_aspect("equal"); ax.tick_params(labelsize=6)
    return im


# 1. Heat map of every fixture.
cases = data["heat"]
fig, axs = plt.subplots(1, len(cases), figsize=(4.4 * len(cases), 4.6), squeeze=False)
for ax, c in zip(axs[0], cases):
    step = c["coarse"] if c["fine_off"] else c["fine"]
    im = heat(ax, c, max(step * 1.5, 1.0))
    ok = "all checks hold" if not c["faults"] else f"{len(c['faults'])} fault(s)"
    ax.set_title(f"{c['id']}: {c['theme']}\nmax {c['worst_left']:.2f} mm (bound {step + 0.5:.2f}), {ok}", fontsize=8)
    fig.colorbar(im, ax=ax, shrink=0.7)
fig.suptitle("Stock left above the cutter's ideal reach after 3D Adaptive (mm), judged by the acceptance checker")
fig.tight_layout(); fig.savefig(os.path.join(out, "acc_1_heat.png"), dpi=100); plt.close(fig)

# 2. Fine stepdown comparison on the dome.
t = data["tuning"]
fig = plt.figure(figsize=(4.2 * len(t), 8))
for i, c in enumerate(t):
    ax = fig.add_subplot(2, len(t), i + 1)
    heat(ax, c, 7.5)
    lab = "fines off" if c["fine_off"] else f"fine {c['fine']:g} mm"
    ax.set_title(f"{lab}\nmax left {c['worst_left']:.2f} mm, mean {c['mean_left']:.3f} mm", fontsize=9)
labels = ["off" if c["fine_off"] else f"{c['fine']:g}" for c in t]
ax = fig.add_subplot(2, 3, 4)
ax.bar(labels, [c["minutes"] for c in t], color="#3182bd"); ax.set_title("cut time at the programmed feeds (min)"); ax.set_xlabel("fine stepdown (mm)")
ax = fig.add_subplot(2, 3, 5)
ax.bar(labels, [c["worst_left"] for c in t], color="#e6550d", label="max"); ax.bar(labels, [c["mean_left"] for c in t], color="#fdae6b", label="mean")
ax.set_title("stock left above the reach (mm)"); ax.legend(); ax.set_xlabel("fine stepdown (mm)")
ax = fig.add_subplot(2, 3, 6)
ax.bar(labels, [c["seconds"] for c in t], color="#31a354"); ax.set_title("generation time (s)"); ax.set_xlabel("fine stepdown (mm)")
fig.suptitle(f"3D-2 dome, coarse {t[0]['coarse']:g} mm, 6 mm flat mill: fine stepdown comparison")
fig.subplots_adjust(left=0.05, right=0.98, top=0.9, bottom=0.07, hspace=0.35, wspace=0.3); fig.savefig(os.path.join(out, "acc_2_fine_stepdown.png"), dpi=100); plt.close(fig)
print("wrote", out)
