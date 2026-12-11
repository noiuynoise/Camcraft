#!/usr/bin/env python3
"""Scratch prototype (not CamCraft code): the open-edge Adaptive spiral as
the user described it, in plan view, one cut level.

1. Map: stock to keep (stock - picked area), stock to remove (stock ∩ area),
   air (outside the stock).
2. Remove zones, every edge typed: wall (keep across), open (air across),
   bridge (another zone across).
3. Zones split by width: a zone where a cut of `min_cut` diameter fits is a
   spiral zone; the rest (necks narrower than that) is trochoidal.
4. Entry per zone: a lead-in from cleared space (air, or a zone already cut
   at this level) is preferred; otherwise a helix bore at the widest spot.
5. Clearing: the cleared area grows `step` per pass through the zone's
   material only (geodesic: it never jumps a wall); each pass is the tool
   centre one radius inside the new cleared boundary, and only the parts of
   it whose disc touches material are cut. Links stay down through cleared
   space or lift.

A grid of the material (`h` mm cells) replays every move and measures the
radial engagement (ae/D) and the material left. Geometry: Held 1991 (offset
pocketing), Serra 1982 (morphological opening), Stori & Wright 2000 (load on
the in-process stock). Plane geometry by shapely.
"""
import heapq
import json
import math
import sys

import numpy as np
import shapely
from shapely.geometry import LineString, MultiLineString, Point, Polygon, box
from shapely.geometry.polygon import orient
from shapely.ops import linemerge, unary_union

R = 5.0          # tool radius
GAP = 0.005      # descent disc clearance to stock / material
TOP, CUT, CLEAR = 10.0, 0.0, 15.0
FRONT_FILLET = 1.5   # front fillet radius, in tool radii
WIN = box(-120, -120, 140, 140)


def v(g):
    """Snap to a 1e-4 mm grid and repair: keeps the boolean ops robust."""
    g = shapely.set_precision(g, 1e-4)
    return g if g.is_valid else shapely.make_valid(g)


def parts(g):
    if g.is_empty:
        return []
    if hasattr(g, "geoms"):
        out = []
        for x in g.geoms:
            out += parts(x)
        return out
    return [g]


def polys(g, min_area=1e-3):
    return [p for p in parts(g) if p.geom_type == "Polygon" and p.area > min_area]


def lines(g, min_len=0.3):
    out = []
    for p in parts(g):
        if p.geom_type == "LineString" and p.length > min_len:
            out.append(p)
        elif p.geom_type == "LinearRing" and p.length > min_len:
            out.append(LineString(p.coords))
    return out


# ---------------------------------------------------------------- 1. the map
def regions(area, stock):
    area, stock = v(area), v(stock)
    keep = v(stock.difference(area))
    remove = stock.intersection(area)
    air = WIN.difference(stock)
    legal = v(WIN.difference(v(keep.buffer(R))))          # tool centres: the disc never enters keep
    return keep, remove, air, legal


# ---------------------------------------------------- 2-3. zones and edges
def zones(remove, legal, min_cut):
    k = max(min_cut / 2 - R, 0.0)
    wide_c = legal.buffer(-k).buffer(k) if k > 0 else legal
    reach = legal.buffer(R)
    spiral = remove.intersection(wide_c.buffer(R))
    rest = remove.difference(spiral)
    troch, slivers = [], []
    for p in polys(rest):
        # a neck: its own centre lane must exist (the tool fits through it)
        lane = legal.intersection(p.buffer(R * 0.98)).intersection(p.buffer(-0.01).buffer(R))
        if p.area > 2 * R * R and not lane.is_empty and lane.area > 0.5:
            troch.append(p)
        else:
            slivers.append(p)
    spiral_z = polys(v(remove.difference(unary_union(troch))) if troch else remove, 1.0)
    # slivers next to a zone ride with it (the zone's last laps reach them or not)
    unreach = remove.difference(reach)
    return spiral_z, troch, unreach


def edge_types(zone, others, stock, keep):
    out = {"wall": [], "open": [], "bridge": []}
    ring_sets = [zone.exterior] + list(zone.interiors)
    for ring in ring_sets:
        c = list(ring.coords)
        for a, b in zip(c, c[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            ln = math.hypot(dx, dy)
            if ln < 1e-9:
                continue
            mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
            nx, ny = -dy / ln * 0.05, dx / ln * 0.05
            p1, p2 = Point(mx + nx, my + ny), Point(mx - nx, my - ny)
            other = p2 if zone.contains(p1) else p1
            if not stock.contains(other):
                kind = "open"
            elif any(o.buffer(0.06).contains(other) for o in others):
                kind = "bridge"
            else:
                kind = "wall"
            out[kind].append([list(a), list(b)])
    return out


# ------------------------------------------------------------- moves out
class Path:
    def __init__(self):
        self.moves = []
        self.at = None   # (x, y, z)

    def _add(self, kind, b):
        if self.at is None:
            self.at = (b[0], b[1], CLEAR)
        a = self.at
        if math.dist(a, b) > 1e-9:
            self.moves.append({"k": kind, "a": list(a), "b": list(b), "arc": None, "tag": self.tag})
        self.at = tuple(b)

    tag = ""

    def rapid_to(self, x, y):
        if self.at is not None and self.at[2] < CLEAR:
            self._add("rapid", (self.at[0], self.at[1], CLEAR))
        self._add("rapid", (x, y, CLEAR))

    def plunge(self, x, y):
        self.rapid_to(x, y)
        self._add("plunge", (x, y, CUT))

    def helix(self, cx, cy, rho, turns=3, n=48):
        sx, sy = cx + rho, cy
        self.rapid_to(sx, sy)
        self._add("rapid", (sx, sy, TOP + 1))
        tot = int(turns * n)
        for i in range(1, tot + 1):
            t = 2 * math.pi * i / n
            z = TOP + 1 - (TOP + 1 - CUT) * i / tot
            self._add("plunge", (cx + rho * math.cos(t), cy + rho * math.sin(t), z))
        for i in range(1, n + 1):   # a flat lap at the floor
            t = 2 * math.pi * i / n
            self._add("feed", (cx + rho * math.cos(t), cy + rho * math.sin(t), CUT))

    def feed_line(self, coords):
        for x, y in coords:
            self._add("feed", (x, y, CUT))


# ----------------------------------------------------- 4-5. clear a zone
def descent_spot(cleared, legal, toward):
    """Nearest point to `toward` where the tool disc stands in cleared space."""
    room = cleared.buffer(-(R + GAP)).intersection(legal)
    if room.is_empty:
        return None
    p = shapely.ops.nearest_points(room, Point(toward))[0]
    return (p.x, p.y)


def route(cleared, legal, a, b, h=0.5):
    """A stay-down route from a to (near) b for the tool centre, its disc
    inside `cleared` all the way: Dijkstra on an h-mm grid of the free
    centres, then shortened where the straight cut-through stays free.
    Returns the polyline (ending at the free point nearest b) or None."""
    free = v(cleared.buffer(-(R - 0.05))).intersection(legal)
    if free.is_empty:
        return None
    pa, pb = Point(a), Point(b)
    if free.buffer(1e-6).contains(LineString([a, b])):
        return [a, b]
    x0, y0, x1, y1 = free.bounds
    xs = np.arange(x0, x1 + h, h)
    ys = np.arange(y0, y1 + h, h)
    X, Y = np.meshgrid(xs, ys)
    ok = shapely.contains_xy(free, X, Y)
    def cell(p):
        return int(round((p[1] - y0) / h)), int(round((p[0] - x0) / h))
    def nearest_free(p):
        q = shapely.ops.nearest_points(free, Point(p))[0]
        i, j = cell((q.x, q.y))
        best = None
        for di in range(-3, 4):
            for dj in range(-3, 4):
                ii, jj = i + di, j + dj
                if 0 <= ii < ok.shape[0] and 0 <= jj < ok.shape[1] and ok[ii, jj]:
                    d = math.dist((xs[jj], ys[ii]), p)
                    if best is None or d < best[0]:
                        best = (d, (ii, jj))
        return best[1] if best else None
    sa, sb = nearest_free(a), nearest_free(b)
    if sa is None or sb is None:
        return None
    dist = {sa: 0.0}
    prev = {}
    pq = [(0.0, sa)]
    steps = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1), (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
    while pq:
        d, u = heapq.heappop(pq)
        if u == sb:
            break
        if d > dist.get(u, 1e18):
            continue
        for di, dj, w in steps:
            nb = (u[0] + di, u[1] + dj)
            if 0 <= nb[0] < ok.shape[0] and 0 <= nb[1] < ok.shape[1] and ok[nb]:
                nd = d + w * h
                if nd < dist.get(nb, 1e18):
                    dist[nb] = nd
                    prev[nb] = u
                    heapq.heappush(pq, (nd, nb))
    if sb not in dist:
        return None
    cells = [sb]
    while cells[-1] != sa:
        cells.append(prev[cells[-1]])
    pts = [a] + [(xs[j], ys[i]) for i, j in reversed(cells)]
    # string-pull: skip ahead while the straight line stays free
    fb = free.buffer(1e-6)
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not fb.contains(LineString([pts[i], pts[j]])):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def link(path, cleared, legal, b):
    """From the current position to b at the cut depth: stay down through
    cleared space where a route exists, else lift and descend in cleared
    space next to b. The last stretch onto b is the pass's own start."""
    a = path.at
    if a is not None and a[2] <= CUT + 1e-9:
        r = route(cleared, legal, (a[0], a[1]), b)
        if r is not None:
            path.feed_line(r[1:] + [b])
            return "down"
    d = descent_spot(cleared, legal, b)
    if d is None:
        return None
    path.plunge(*d)
    r = route(cleared, legal, d, b)
    path.feed_line((r[1:] if r else []) + [b])
    return "lift"


def widest(c):
    if c.is_empty:
        return None
    best = max(polys(c), key=lambda p: p.area)
    mic = shapely.maximum_inscribed_circle(best, 0.05)
    x, y = mic.coords[0]
    rr = mic.length
    return (x, y, rr)


def cut_segments(free, M, reach):
    """The parts of the free region's boundary (free on the left: climb)
    whose tool disc reaches the standing material M."""
    if free.is_empty:
        return []
    cutz = M.buffer(reach)
    segs = []
    for p in polys(free, 1e-4):
        p = orient(p, 1.0)
        for ring in [p.exterior] + list(p.interiors):
            cut = LineString(ring.coords).intersection(cutz)
            if cut.geom_type == "MultiLineString":
                cut = linemerge(cut)
            segs += lines(cut, 0.5)
    return segs


def resample(coords, n):
    ls = LineString(coords)
    return [ls.interpolate(i / n, normalized=True).coords[0] for i in range(n + 1)]


def morph(prev_ring, ring, here):
    """One turn that spirals from the previous closed ring onto this one,
    then the whole ring: the rings join as one spiral, never a straight
    step out into the material."""
    n = 240
    c = list(ring)
    if c[0] != c[-1]:
        c.append(c[0])
    i0 = min(range(len(c) - 1), key=lambda i: math.dist(c[i], here))
    c = c[i0:-1] + c[:i0] + [c[i0]]
    new = resample(c, n)
    p = list(prev_ring)
    j0 = min(range(len(p) - 1), key=lambda i: math.dist(p[i], here)) if len(p) > 1 else 0
    p = p[j0:-1] + p[:j0] + [p[j0]] if len(p) > 2 else [here, here]
    old = resample(p, n)
    turn = [(old[i][0] * (1 - i / n) + new[i][0] * i / n, old[i][1] * (1 - i / n) + new[i][1] * i / n) for i in range(n + 1)]
    return turn + new[1:]


def candidate(M, legal, depth, fil):
    free = v(legal.difference(v(M.buffer(R - depth)))) if depth < R - 1e-9 else v(legal.difference(M))
    if fil > 0:
        free = v(v(free.buffer(-fil)).buffer(fil))
    return cut_segments(free, M, R - 0.02)


def clear_zone(zone, cleared, legal, keep, step, helix_r, path, notes, label, grid, limit):
    """Clear `zone` by passes offset from the material still standing (the
    tool centre (R - depth) off it). Every pass is swept on a copy of the
    grid first; over the load `limit` its depth shrinks and it is tried
    again: the step adapts to the material, the load is held."""
    allowed = v(WIN.difference(keep))
    M = v(zone.difference(cleared))
    open_len = zone.boundary.intersection(cleared.buffer(0.05)).length
    prev_ring = None
    if open_len > 2 * R * 0.6:
        lead = "lead-in from the open side"
    else:
        w = widest(zone.buffer(-R).intersection(legal))
        if w is None or w[2] < helix_r * 0.25:
            notes.append(f"{label}: no open side and no room for a helix - left uncut")
            return cleared
        rho = min(helix_r, max(w[2] - 0.05, 0.0))
        path.helix(w[0], w[1], rho)
        grid.sweep([(w[0] + rho, w[1])] + [(w[0] + rho * math.cos(2 * math.pi * i / 48), w[1] + rho * math.sin(2 * math.pi * i / 48)) for i in range(49)])
        M = v(M.difference(Point(w[0], w[1]).buffer(R + rho)))
        prev_ring = [(w[0] + rho * math.cos(2 * math.pi * i / 96), w[1] + rho * math.sin(2 * math.pi * i / 96)) for i in range(97)]
        lead = f"helix bore r {rho:.2f} at ({w[0]:.2f}, {w[1]:.2f}) - no open side"
    notes.append(f"{label}: {lead}")
    first = lead.startswith("lead-in")
    passes = lifts = 0
    over = 0.0
    fils = [1.5 * R, 1.0 * R, 0.5 * R, 0.0]
    fi = 0
    for k in range(400):
        if M.area < 0.05 or fi >= len(fils):
            break
        fil = fils[fi]
        depth = step
        chosen = None
        while depth >= 0.08 * R:
            segs = candidate(M, legal, depth, fil)
            if not segs:
                break
            # read the pass on a copy of the grid (in cut order, morphs included)
            g = grid.copy()
            worst, here, pr = 0.0, (path.at or (segs[0].coords[0][0], segs[0].coords[0][1], 0))[:2], prev_ring
            order, todo = [], list(segs)
            while todo:
                i = min(range(len(todo)), key=lambda j: math.dist(here, todo[j].coords[0]))
                sg = todo.pop(i)
                c = list(sg.coords)
                closed = math.dist(c[0], c[-1]) < 1e-6
                pts = morph(pr, c, here) if (closed and pr is not None) else c
                order.append((sg, pts, closed))
                worst = max(worst, g.sweep(pts)[0])
                here = pts[-1]
                pr = c if closed else None
            chosen = (order, worst, depth)
            if worst <= limit:
                break
            depth *= 0.7
        if chosen is None:
            fi += 1
            continue
        order, worst, depth = chosen
        over = max(over, worst)
        passes += 1
        before = M.area
        for sg, pts, closed in order:
            open_space = v(allowed.difference(M))
            if first:
                d = descent_spot(open_space, legal, pts[0])
                if d is None:
                    notes.append(f"{label}: no descent spot in cleared space")
                    return cleared
                path.plunge(*d)
                r = route(open_space, legal, d, pts[0])
                path.feed_line((r[1:] if r else []) + [pts[0]])
                first = False
            elif path.at is None or math.dist(path.at[:2], pts[0]) > 1e-6:
                how = link(path, open_space, legal, pts[0])
                if how is None:
                    notes.append(f"{label}: no way to reach a pass")
                    return cleared
                lifts += how == "lift"
            path.feed_line(pts[1:])
            grid.sweep(pts)
            M = v(M.difference(LineString(pts).buffer(R)))
            prev_ring = list(sg.coords) if closed else None
        if before - M.area < 0.01:
            fi += 1
    notes.append(f"{label}: {passes} passes, {lifts} lift(s) between passes")
    return v(unary_union([cleared, zone.difference(M)]))


def clear_troch(zone, cleared, legal, keep, pitch, path, notes, label, grid):
    """Trochoidal loops along the neck's lane, from its open end."""
    lane_c = legal.intersection(zone.buffer(R * 0.98))
    lane_c = lane_c.intersection(zone.buffer(-0.01).buffer(R))
    rect = lane_c.minimum_rotated_rectangle
    c = list(rect.exterior.coords)[:4]
    e = [(c[i], c[(i + 1) % 4]) for i in range(4)]
    e.sort(key=lambda ab: -math.dist(*ab))
    (a1, a2), (b1, b2) = e[0], e[1]
    p = ((a1[0] + b2[0]) / 2, (a1[1] + b2[1]) / 2) if math.dist(a1, b2) < math.dist(a1, b1) else ((a1[0] + b1[0]) / 2, (a1[1] + b1[1]) / 2)
    q = ((a2[0] + b1[0]) / 2, (a2[1] + b1[1]) / 2) if math.dist(a2, b1) < math.dist(a2, b2) else ((a2[0] + b2[0]) / 2, (a2[1] + b2[1]) / 2)
    width = min(math.dist(*e[2]), math.dist(*e[3]))
    rho = max(width / 2 - 0.02, 0.0)
    # start from the end next to cleared space
    if cleared.distance(Point(q)) < cleared.distance(Point(p)):
        p, q = q, p
    L = math.dist(p, q)
    ux, uy = (q[0] - p[0]) / L, (q[1] - p[1]) / L
    # the far end meets a bridge: stop the loops a tool radius short, so
    # they never bite the next zone (its load-held passes take that part)
    if not cleared.buffer(0.1).intersects(Point(q).buffer(R)):
        L = max(L - R - rho, pitch)
    d = descent_spot(cleared, legal, p)
    if d is None:
        notes.append(f"{label}: trochoidal neck with no open end - left uncut")
        return cleared
    notes.append(f"{label}: trochoidal neck, {L:.1f} mm lane, loop r {rho:.2f}, entered from the open end")
    path.plunge(*d)
    n = max(int(L / pitch), 1)
    pts = []
    for i in range(n * 24 + 1):
        t = i / 24.0
        cx, cy = p[0] + ux * pitch * t, p[1] + uy * pitch * t
        a = 2 * math.pi * t + math.pi
        pts.append((cx + rho * math.cos(a), cy + rho * math.sin(a)))
    path.feed_line([pts[0]])
    path.feed_line(pts[1:])
    grid.sweep([d] + pts)
    swept = LineString(pts).buffer(R)
    return unary_union([cleared, swept.intersection(WIN.difference(keep))])


# ------------------------------------------------------------- the grid
class Grid:
    """The standing material on an h-mm grid; sweeping the tool disc along
    a polyline removes cells and reads the radial engagement (removed area
    per mm of travel, over a rolling `window`)."""

    def __init__(self, region, h=0.2):
        self.h = h
        self.x0, self.y0, x1, y1 = region.bounds
        self.xs = np.arange(self.x0 + h / 2, x1, h)
        self.ys = np.arange(self.y0 + h / 2, y1, h)
        self.X, self.Y = np.meshgrid(self.xs, self.ys)
        self.mat = shapely.contains_xy(region, self.X, self.Y)
        self.total = int(self.mat.sum())
        self.rr = int(math.ceil(R / h)) + 1

    def copy(self):
        g = object.__new__(Grid)
        g.__dict__.update(self.__dict__)
        g.mat = self.mat.copy()
        return g

    def disc(self, cx, cy):
        h = self.h
        j0, i0 = int((cx - self.x0) / h), int((cy - self.y0) / h)
        nx, ny = len(self.xs), len(self.ys)
        js = slice(min(max(j0 - self.rr, 0), nx), min(max(j0 + self.rr + 1, 0), nx))
        is_ = slice(min(max(i0 - self.rr, 0), ny), min(max(i0 + self.rr + 1, 0), ny))
        sub = self.mat[is_, js]
        if sub.size == 0:
            return 0
        hit = sub & (((self.X[is_, js] - cx) ** 2 + (self.Y[is_, js] - cy) ** 2) <= R * R)
        k = int(hit.sum())
        if k:
            sub[hit] = False
        return k

    def sweep(self, pts, window=1.0, ds=0.1):
        """Sweep along pts; returns (worst ae/D, where, removed cells)."""
        worst, at, roll, removed = 0.0, None, [], 0
        for a, b in zip(pts, pts[1:]):
            L = math.dist(a, b)
            n = max(int(math.ceil(L / ds)), 1)
            for i in range(1, n + 1):
                t = i / n
                cx, cy = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
                k = self.disc(cx, cy)
                removed += k
                if L > 1e-9:
                    roll.append((L / n, k * self.h * self.h))
                    if len(roll) > 400:
                        roll = roll[-400:]
                    tl = ta = 0.0
                    for ln, ar in reversed(roll):
                        tl += ln
                        ta += ar
                        if tl >= window:
                            break
                    if tl >= window and ta / tl / (2 * R) > worst:
                        worst, at = ta / tl / (2 * R), (round(float(cx), 2), round(float(cy), 2))
        return worst, at, removed


# ------------------------------------------------------------- measure
def measure(moves, remove, h=0.2, window=1.0):
    """Replay the moves on a grid of the material: the radial engagement
    (removed area per mm of travel, over a rolling `window` of feed) and
    the material left."""
    x0, y0, x1, y1 = remove.bounds
    xs = np.arange(x0 + h / 2, x1, h)
    ys = np.arange(y0 + h / 2, y1, h)
    X, Y = np.meshgrid(xs, ys)
    mat = shapely.contains_xy(remove, X, Y)
    total = mat.sum()
    rr = int(math.ceil(R / h)) + 1
    stats = {"worst": 0.0, "at": None, "cut_len": 0.0, "air_len": 0.0}
    ds = 0.1
    roll = []   # (length, area) of recent feed samples
    for m in moves:
        a, b = m["a"], m["b"]
        if m["k"] == "rapid":
            roll = []
            continue
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(int(math.ceil(L / ds)), 1)
        cutting = False
        for i in range(1, n + 1):
            t = i / n
            cx, cy = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
            j0, i0 = int((cx - x0) / h), int((cy - y0) / h)
            js = slice(min(max(j0 - rr, 0), len(xs)), min(max(j0 + rr + 1, 0), len(xs)))
            is_ = slice(min(max(i0 - rr, 0), len(ys)), min(max(i0 + rr + 1, 0), len(ys)))
            sub = mat[is_, js]
            k = 0
            if sub.size:
                d2 = (X[is_, js] - cx) ** 2 + (Y[is_, js] - cy) ** 2
                hit = sub & (d2 <= R * R)
                k = int(hit.sum())
                if k:
                    sub[hit] = False
                    cutting = True
            if m["k"] == "feed" and L > 1e-9:
                roll.append((L / n, k * h * h))
                tot_l = 0.0
                tot_a = 0.0
                for ln, ar in reversed(roll):
                    tot_l += ln
                    tot_a += ar
                    if tot_l >= window:
                        break
                if len(roll) > 200:
                    roll = roll[-200:]
                if tot_l >= window:
                    ae = tot_a / tot_l / (2 * R)
                    if ae > stats["worst"]:
                        stats["worst"], stats["at"] = ae, (round(cx, 2), round(cy, 2))
            else:
                roll = []
        m["cut"] = cutting
        if m["k"] == "feed":
            stats["cut_len" if cutting else "air_len"] += L
    stats["left_pct"] = 100.0 * mat.sum() / max(total, 1)
    return stats


def plan(area, stock, step, min_cut, helix_r, pitch):
    keep, remove, air, legal = regions(area, stock)
    sp, tr, unreach = zones(remove, legal, min_cut)
    allz = [("spiral", z) for z in sp] + [("trochoidal", z) for z in tr]
    edges = []
    for kind, z in allz:
        others = [o for _, o in allz if o is not z]
        et = edge_types(z, others, stock, keep)
        edges.append({"zone": kind, **et})
    cleared = air
    path, notes = Path(), []
    grid = Grid(remove)
    limit = 1.15 * step / (2 * R)
    todo = list(allz)
    while todo:
        # the zone with the longest side on cleared space first; a neck before a spiral on a tie
        def score(item):
            kind, z = item
            return (z.boundary.intersection(cleared.buffer(0.05)).length, kind == "trochoidal")
        todo.sort(key=score, reverse=True)
        kind, z = todo.pop(0)
        label = f"{kind} zone {len(allz) - len(todo)}"
        if kind == "trochoidal":
            cleared = clear_troch(z, cleared, legal, keep, pitch, path, notes, label, grid)
        else:
            cleared = clear_zone(z, cleared, legal, keep, step, helix_r, path, notes, label, grid, limit)
    if path.at is not None:
        path._add("rapid", (path.at[0], path.at[1], CLEAR))
    st = measure(path.moves, remove)
    return {
        "keep": geo(keep), "remove": geo(remove), "spiral": [geo(z) for z in sp], "troch": [geo(z) for z in tr],
        "unreach": geo(unreach), "edges": edges, "moves": path.moves, "notes": notes, "stats": st,
    }


def geo(g):
    out = []
    for p in polys(g, 1e-4):
        out.append([list(map(list, p.exterior.coords))] + [list(map(list, r.coords)) for r in p.interiors])
    return out


def rect(x0, y0, x1, y1):
    return box(x0, y0, x1, y1)


def main(out):
    stock = rect(-35, -35, 35, 35)
    k = math.tan(math.radians(30))
    oblique = Polygon([(-35, -35), (35 - 35 * k, -35), (35 + 35 * k, 35), (-35, 35)])
    narrow = rect(0, -12, 24, 12).union(rect(23, -6, 45, 6))
    boss = rect(-15, -10, 15, 10)
    fixtures = [
        ("A. slot ending on the stock edge (40 wide)", rect(0, -20, 35, 20), stock),
        ("B. open bay past the stock edge", rect(0, -20, 48, 20), stock),
        ("C. corner notch open on two edges", rect(10, 10, 35, 35), stock),
        ("D. 16 wide slot, stock edge at 30 deg", rect(0, -8, 42, 8), oblique),
        ("E. narrow mouth (12 wide) to a 24 bay", narrow, stock),
        ("F. closed pocket (control)", rect(-15, -15, 15, 15), stock),
        ("G. clear around a boss (open on all sides)", rect(-48, -48, 48, 48).difference(boss), stock),
    ]
    cases = []
    for name, area, st in fixtures:
        res = plan(area, st, step=float(sys.argv[2]) if len(sys.argv) > 2 else 5.0, min_cut=15.0, helix_r=2.0, pitch=2.0)
        s = res["stats"]
        print(f"{name}: {len(res['moves'])} moves, worst ae/D {s['worst']:.2f} at {s['at']}, left {s['left_pct']:.2f}%, "
              f"cut {s['cut_len']:.0f} mm, non-cutting feed {s['air_len']:.0f} mm | {res['notes']}")
        cases.append({"fixture": name, "stock": geo(st), "area": geo(area), **res})
    json.dump({"cases": cases, "tool_r": R, "top_z": TOP}, open(out, "w"))


if __name__ == "__main__":
    main(sys.argv[1])
