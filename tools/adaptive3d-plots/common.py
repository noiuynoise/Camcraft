"""Shared drawing helpers for the 3D Adaptive picture sheets (dev tool, not part of the build)."""
import math
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.path import Path
from matplotlib.patches import PathPatch

STOCK = "#888888"
KEEP = "#d62728"
AREA = "#9ecae1"
GIVEN = "#fdae6b"
SWEPT = "#a1d99b"


def region_patch(loops, **kw):
    verts, codes = [], []
    for l in loops:
        if len(l) < 3:
            continue
        verts += [tuple(p) for p in l] + [tuple(l[0])]
        codes += [Path.MOVETO] + [Path.LINETO] * (len(l) - 1) + [Path.CLOSEPOLY]
    if not verts:
        return None
    return PathPatch(Path(verts, codes), **kw)


def draw_region(ax, loops, **kw):
    p = region_patch(loops, **kw)
    if p is not None:
        ax.add_patch(p)


def outline(ax, loops, color=STOCK, lw=1.0, ls="-"):
    for l in loops:
        xs = [p[0] for p in l] + [l[0][0]]
        ys = [p[1] for p in l] + [l[0][1]]
        ax.plot(xs, ys, color=color, lw=lw, ls=ls)


def bounds(loops, pad=2.0):
    xs = [p[0] for l in loops for p in l]
    ys = [p[1] for l in loops for p in l]
    return min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad


def section_xz(mesh, y):
    """Segments of the mesh cut by the plane Y = y, as ((x0, z0), (x1, z1))."""
    segs = []
    for tri in mesh:
        pts = []
        for i in range(3):
            a, b = tri[i], tri[(i + 1) % 3]
            if (a[1] - y) * (b[1] - y) < 0:
                t = (y - a[1]) / (b[1] - a[1])
                pts.append((a[0] + t * (b[0] - a[0]), a[2] + t * (b[2] - a[2])))
            elif a[1] == y:
                pts.append((a[0], a[2]))
        pts = list(dict.fromkeys(pts))
        if len(pts) >= 2:
            segs.append((pts[0], pts[1]))
    return segs


def grid(n, cols=4, size=3.6):
    rows = max(1, math.ceil(n / cols))
    fig, axes = plt.subplots(rows, cols, figsize=(cols * size, rows * size), squeeze=False)
    flat = [a for r in axes for a in r]
    for a in flat[n:]:
        a.axis("off")
    return fig, flat[:n]
