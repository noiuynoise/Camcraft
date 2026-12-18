#!/usr/bin/env python3
"""Scan the sheet dump for 2D-path suspects."""
import json, math, sys
from shapely.geometry import Polygon, LineString, MultiPolygon
from shapely.ops import unary_union

BITE = 0.005
R = 5.0


def region(geo):
    polys = []
    for piece in geo or []:
        rings = [r for r in piece if len(r) >= 3]
        if not rings:
            continue
        # Outer = largest |area|, the rest holes.
        rings.sort(key=lambda r: -abs(Polygon(r).area))
        polys.append(Polygon(rings[0], rings[1:]).buffer(0))
    return unary_union(polys) if polys else Polygon()


def main(src):
    d = json.load(open(src))
    for c in d["cases"]:
        cid = c["id"]
        if c.get("pending"):
            print(f"{cid}: did not finish"); continue
        if c.get("refused"):
            print(f"{cid}: REFUSED {c['refused']}")
            continue
        st = c["stats"]
        keep = region(c["keep"])
        stock = region(c["stock"])
        out = []
        # Links whose legs read load.
        bad = []
        for ln in c["links"]:
            for l in ln["legs"]:
                if l[6] > BITE:
                    bad.append((ln["to"], l[6], math.dist(l[0:2], l[3:5]), l[0], l[1], l[3], l[4], l[2], l[5]))
        # Self-check the replay against the planner's own travel.
        if "travel_cut" in st:
            dc, da = st["cut_len"] - st["travel_cut"], st["air_len"] - st["travel_air"]
            if abs(dc) > 0.5 or abs(da) > 0.5:
                out.append(f"REPLAY MISMATCH cut {st['cut_len']:.1f} vs travel {st['travel_cut']:.1f}, air {st['air_len']:.1f} vs {st['travel_air']:.1f}")
        # Shapely cross-check of each flagged leg: material (remove - unreach - prior walks grown by R) under the leg's disc sweep.
        if bad:
            mat0 = region(c["remove"]).difference(region(c["unreach"]))
            swept = [LineString(w["pts"]).buffer(R, quad_segs=16) if len(w["pts"]) > 1 else Polygon() for w in c["walks"]]
            confirmed = []
            for b in bad:
                k = b[0]
                prior = unary_union(swept[:k])
                mat = mat0.difference(prior)
                leg = LineString([(b[3], b[4]), (b[5], b[6])]).buffer(R, quad_segs=16)
                a = leg.intersection(mat).area
                if a > 0.05:
                    confirmed.append((k, b[1], a, b[2], b[3], b[4], b[5], b[6], b[7], b[8]))
            if confirmed:
                w = max(confirmed, key=lambda x: x[2])
                out.append(f"links cutting, CONFIRMED by shapely: {len(set(x[0] for x in confirmed))} links {sorted(set(x[0] for x in confirmed))[:12]}, "
                           f"total {sum(x[2] for x in confirmed):.2f} mm2 under the leg discs; worst {w[2]:.2f} mm2 ae/D {w[1]:.3f} leg ({w[4]:.1f},{w[5]:.1f})->({w[6]:.1f},{w[7]:.1f}) z {w[8]:.2f}->{w[9]:.2f}")
            else:
                out.append("links reading load on the raster, but NOT confirmed by shapely (< 0.05 mm2 each)")
        if bad:
            tos = sorted(set(b[0] for b in bad))
            w = max(bad, key=lambda b: b[1])
            tot = sum(b[2] for b in bad)
            out.append(f"links cutting: {len(tos)} links (to passes {tos[:12]}{'…' if len(tos) > 12 else ''}), {tot:.1f} mm of legs over the bite, "
                       f"worst ae/D {w[1]:.3f} on a {w[2]:.2f} mm leg ({w[3]:.1f},{w[4]:.1f})->({w[5]:.1f},{w[6]:.1f}) z {w[7]:.2f}->{w[8]:.2f}")
        # Passes that cut nothing, long air runs inside passes.
        dead, longair = [], []
        for k, wk in enumerate(c["walks"]):
            pts, cut = wk["pts"], wk["cut"]
            if cut and not any(cut):
                dead.append(k)
            run, best, at = 0.0, 0.0, None
            for i, cu in enumerate(cut):
                seg = math.dist(pts[i], pts[i + 1])
                if not cu:
                    run += seg
                    if run > best:
                        best, at = run, pts[i + 1]
                else:
                    run = 0.0
            if best > 4 * R:
                # Air run inside the stock?
                longair.append((k, best, at, stock.contains(LineString(pts).interpolate(0)) if False else None))
        if dead:
            out.append(f"passes cutting nothing: {len(dead)} ({dead[:10]})")
        if longair:
            la = sorted(longair, key=lambda x: -x[1])[:3]
            out.append("long non-cutting runs in passes (> 2D): " + "; ".join(f"pass {k} {b:.0f} mm ending ({a[0]:.1f},{a[1]:.1f})" for k, b, a, _ in la))
        # Air runs inside the stock (pass segment not cutting while its whole length is inside the stock).
        inner_air = 0.0
        for wk in c["walks"]:
            pts, cut = wk["pts"], wk["cut"]
            for i, cu in enumerate(cut):
                if not cu:
                    seg = LineString([pts[i], pts[i + 1]])
                    if seg.length > 0 and stock.buffer(-R).contains(seg):
                        inner_air += seg.length
        if inner_air > 1:
            out.append(f"non-cutting pass length deep in the stock (centre > R inside the stock outline): {inner_air:.0f} mm")
        if st["min_keep"] < R - 1e-3:
            out.append(f"pass closer than R to the keep: {st['min_keep']:.3f} at {st['min_keep_at']}")
        if st["crossings"]:
            out.append(f"crossings {st['crossings'][:6]}")
        if st["off_legal"] > 1e-6:
            out.append(f"off legal {st['off_legal']:.4f} mm")
        # Path crossing keep geometrically (centre path within R of keep).
        kb = keep.buffer(R - 1e-3, quad_segs=32)
        x = 0.0
        for wk in c["walks"]:
            if len(wk["pts"]) > 1:
                x += LineString(wk["pts"]).intersection(kb).length
        for ln in c["links"]:
            for l in ln["legs"]:
                if math.dist(l[0:2], l[3:5]) > 0:
                    x += LineString([l[0:2], l[3:5]]).intersection(kb).length
        if x > 1e-3:
            out.append(f"path within R of the keep (shapely): {x:.3f} mm")
        left = c.get("left", [])
        cell = st.get("cell", 0.0833)
        out.append(f"rest {st['rest_pct']:.2f}% ({len(left)} cells, {len(left) * cell * cell:.0f} mm2), passes {st['passes']}, links {st['links']}, lanes {sum(1 for w in c['walks'] if w['kind'] == 'troch')}")
        print(f"{cid}: " + "\n    ".join(out))


if __name__ == "__main__":
    main(sys.argv[1])
