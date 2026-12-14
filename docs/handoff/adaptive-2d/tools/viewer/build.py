#!/usr/bin/env python3
"""Build one offline HTML toolpath viewer from dump_sheet_plans exports.

usage: build.py --title T [--radius R] -o out.html label=dir [label=dir ...]
Each dir holds the case JSON written by dump_sheet_plans (with dump.patch applied).
"""
import argparse, glob, html, json, os, re, sys

REST = 2.0  # stock left (percent) above which a plan counts as stopping early
NM = {'ACC-2': 'Seven-sided part in a square block', 'ACC-3b/2': 'Seven-sided part, 2 mm band',
      'ACC-3b/3': 'Seven-sided part, 3 mm band', 'ACC-4': 'L-shaped part, open all round',
      'ACC-5': 'Curved part against the stock edge'}
rd = lambda v: round(v, 4)
pg = lambda g: [[[[rd(x), rd(y)] for x, y in l] for l in p] for p in g]
cap = lambda s: s[:1].upper() + s[1:]


def clean(n):
    n = re.sub(r' \(loopdiag pin\)', '', n).replace(' [Trochoidal]', ', trochoidal')
    return cap(n.replace('(< tool)', '(narrower than the tool)').replace('(> tool)', '(wider than the tool)'))


def plan(c, radius):
    d = dict(r=radius, stock=pg(c['stock']), keep=pg(c['keep']), unreach=pg(c.get('unreach', [])),
             moves=[], passes=0, notes=c.get('notes', []))
    if 'refused' in c:
        d['refused'] = c['refused']; d['stats'] = None
    else:
        L = {l['to']: l for l in c['links']}
        for k, w in enumerate(c['walks']):
            if k in L:
                g = L[k]['legs']
                d['moves'].append(dict(t=2, k=k, p=[[rd(q) for q in g[0][:3]]] + [[rd(q) for q in l[3:6]] for l in g],
                                       l=[round(l[6], 3) for l in g]))
            loads = w.get('loads') or [0.0] * (len(w['pts']) - 1)
            d['moves'].append(dict(t=0, k=k, p=[[rd(x), rd(y)] for x, y in w['pts']],
                                   f=[0 if q else 1 for q in w['cut']], l=[round(q, 3) for q in loads]))
        d['passes'] = len(c['walks']); s = c['stats']
        d['stats'] = {k: s[k] for k in ('worst', 'limit', 'rest_pct', 'cut_len', 'air_len', 'link_len')}
        if d['stats']['rest_pct'] > REST:
            d['early'] = (f"This plan stops early and leaves {d['stats']['rest_pct']:.0f}% of the stock. "
                          "The app does not use such a plan: it falls back to the older method and says so.")
    xs = [q for k in ('stock', 'keep') for p in d[k] for l in p for q in l] + [q for m in d['moves'] for q in m['p']]
    d['box'] = [min(q[0] for q in xs), min(q[1] for q in xs), max(q[0] for q in xs), max(q[1] for q in xs)] if xs else [0, 0, 1, 1]
    return d


def thumb(d):
    P = lambda g: ''.join('M' + 'L'.join(f'{x:.1f} {-y:.1f}' for x, y in l) + 'Z' for p in g for l in p)
    b = [q for p in d['stock'] for l in p for q in l]
    x0, x1 = min(q[0] for q in b), max(q[0] for q in b); y0, y1 = min(q[1] for q in b), max(q[1] for q in b)
    return dict(st=P(d['stock']), kp=P(d['keep']), vb=f'{x0-1:.1f} {-y1-1:.1f} {x1-x0+2:.1f} {y1-y0+2:.1f}')


def summary(d):
    if d.get('refused'): return 'Refused, no path'
    s = f"{d['passes']} pass{'es' if d['passes'] != 1 else ''}"
    rp = d['stats']['rest_pct']
    return s + (f', {rp:.1f}% left' if rp >= .05 else '')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--title', required=True)
    ap.add_argument('--radius', type=float, default=None, help='tool radius in mm; default: read from the data, else 5')
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('variants', nargs='+', metavar='label=dir')
    a = ap.parse_args()
    labels, order, data, shapes = {}, [], {}, {}
    for i, v in enumerate(a.variants):
        if '=' not in v: sys.exit(f'bad argument {v!r}: want label=dir')
        label, dr = v.rsplit('=', 1)
        key = f'v{i}'; labels[key] = label; order.append(key); data[key] = {}
        files = sorted(f for f in glob.glob(os.path.join(dr, '*.json')) if not f.endswith('.reading.json'))
        if not files: sys.exit(f'no .json files in {dr}')
        for f in files:
            doc = json.load(open(f))
            r = a.radius if a.radius is not None else doc.get('tool_r', 5.0)
            for c in doc['cases']:
                id = c['id']; d = plan(c, r); data[key][id] = d
                sh = shapes.setdefault(id, dict(id=id, slug='shape-' + re.sub(r'[^a-z0-9]+', '-', id.lower()).strip('-'),
                                                name=NM.get(id) or clean(c.get('name', id)), v={}))
                sh['v'][key] = 1
                if 'st' not in sh: sh.update(thumb(d)); sh['sum'] = summary(d)
    doc = dict(labels=labels, order=order, shapes=list(shapes.values()), d=data)
    js = json.dumps(doc, separators=(',', ':')).replace('</', '<\\/').replace('<!--', '<\\!--')
    t = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'index.html')).read()
    t = t.replace('/*DATA*/null', js).replace('/*TITLE*/', html.escape(a.title))
    open(a.out, 'w').write(t)
    print(f'{a.out}: {len(shapes)} shapes, {len(a.variants)} versions, {len(t)/1e6:.2f} MB')


main()
