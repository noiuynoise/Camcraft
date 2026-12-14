import json,os,re,sys,glob
REST=2.0
H='<scratch>/'; out=H+'viewer/v2/site/'; os.makedirs(out+'d',exist_ok=True)
for f in glob.glob(out+'d/*'): os.remove(f)
NM={'ACC-2':'Seven-sided part in a square block','ACC-3b/2':'Seven-sided part, 2 mm band','ACC-3b/3':'Seven-sided part, 3 mm band','ACC-4':'L-shaped part, open all round','ACC-5':'Curved part against the stock edge'}
rd=lambda v:round(v,4)
pg=lambda g:[[[[rd(x),rd(y)] for x,y in l] for l in p] for p in g]
cap=lambda s:s[0].upper()+s[1:]
def clean(n): return cap(re.sub(r' \(loopdiag pin\)','',n).replace(' [Trochoidal]',', trochoidal').replace('(< tool)','(narrower than the tool)').replace('(> tool)','(wider than the tool)'))
C={}
def put(id,name,v,d):
    rp=(d.get('stats') or {}).get('rest_pct',0)
    if rp>REST: d['early']=f'This plan stops early and leaves {rp:.0f}% of the stock. The app does not use such a plan: it falls back to the older method and says so.'
    xs=[q for k in('stock','keep') for p in d[k] for l in p for q in l]+[q for m in d['moves'] for q in m['p']]
    d['box']=[min(q[0] for q in xs),min(q[1] for q in xs),max(q[0] for q in xs),max(q[1] for q in xs)]
    slug=re.sub(r'[^a-z0-9]+','-',id.lower()).strip('-')
    if id[-1]=='t': slug=id[:-1].lower()+'-troch'
    fn=f'd/{slug}.{v}.json'; open(out+fn,'w').write('['+json.dumps(d,separators=(',',':'))+']\n')
    c=C.setdefault(id,dict(id=id,slug='shape-'+slug,name=name,v={})); c['v'][v]=fn
    if v=='d' or 'st' not in c:
        P=lambda g:''.join('M'+'L'.join(f'{x:.1f} {-y:.1f}' for x,y in l)+'Z' for p in g for l in p)
        b=[q for p in d['stock'] for l in p for q in l]; x0,x1=min(q[0] for q in b),max(q[0] for q in b); y0,y1=min(q[1] for q in b),max(q[1] for q in b)
        c.update(st=P(d['stock']),kp=P(d['keep']),vb=f'{x0-1:.1f} {-y1-1:.1f} {x1-x0+2:.1f} {y1-y0+2:.1f}',sum='Refused, no path' if d.get('refused') else f"{d['passes']} pass{'es' if d['passes']!=1 else ''}"+(f", {d['stats']['rest_pct']:.1f}% left" if d['stats'].get('rest_pct',0)>=.05 else ''))
BEF={}
for f in sorted(glob.glob(H+'viewer/raw3/*.0.json'))+sorted(glob.glob(H+'viewer/raw/*.0.json'))+sorted(glob.glob(H+'viewer/raw3/*.2.json')):
    v='r2' if f.endswith('.2.json') else 'd' if '/raw3/' in f else 'b'
    for c in json.load(open(f))['cases']:
        id=c['id']
        if id=='T': continue
        if v=='b': BEF[id]=None if 'refused' in c else c['stats']['rest_pct']
        nm=NM.get(id) or clean(c['name'])+(', heavy load' if '5' in id else '')
        d=dict(r=5,stock=pg(c['stock']),keep=pg(c['keep']),unreach=pg(c.get('unreach',[])),moves=[],passes=0,notes=c.get('notes',[]))
        if 'refused' in c: d['refused']=c['refused']; d['stats']=None
        else:
            L={l['to']:l for l in c['links']}
            for k,w in enumerate(c['walks']):
                if k in L:
                    g=L[k]['legs']; d['moves'].append(dict(t=2,k=k,p=[[rd(q) for q in g[0][:3]]]+[[rd(q) for q in l[3:6]] for l in g],l=[round(l[6],3) for l in g]))
                d['moves'].append(dict(t=0,k=k,p=[[rd(x),rd(y)] for x,y in w['pts']],f=[0 if q else 1 for q in w['cut']],l=[round(q,3) for q in w['loads']]))
            d['passes']=len(c['walks']); s=c['stats']; d['stats']={k:s[k] for k in('worst','limit','rest_pct','cut_len','air_len','link_len')}
        put(id,nm,v,d)
for id in [i for i in C if 'd' not in C[i]['v']]: del C[id]
first=['ACC-2','ACC-3b/2','ACC-3b/3','ACC-4','ACC-5']
def left(i):
    t=C[i]['sum']; return None if 'Refused' in t else float(t.split(', ')[1].split('%')[0]) if 'left' in t else 0.0
LEFT={i:left(i) for i in C}
left=LEFT.get
def bad(x): return x is None or x>REST
fx=[i for i in C if i in BEF and bad(BEF[i]) and not bad(left(i))]
for i in fx: C[i]['sum']+=', was '+('no path' if BEF[i] is None else f'{BEF[i]:.0f}% left')
ids=sorted(fx,key=lambda i:(i!='U',i!='O',i))+[i for i in first if i in C and i not in fx]
ids+=sorted((i for i in C if i not in ids),key=lambda i:(bad(left(i)),i[-1]=='t','5' in i,len(i),i))
print('fixed:',fx,'| still bad:',[i for i in C if bad(left(i))],'| worse:',[i for i in C if i in BEF and not bad(BEF[i]) and bad(left(i))])
open(out+'shapes.json','w').write('[\n'+',\n'.join(json.dumps(C[i]) for i in ids)+'\n]\n')
import shutil; shutil.copy(H+'viewer/v2/index.html',out)
sz=[(os.path.getsize(f),f) for f in glob.glob(out+'d/*')]; print(len(C),'shapes',len(sz),'files',sum(a for a,_ in sz)/1e6,'MB; biggest',max(sz))
print([ (i,C[i]['sum'],list(C[i]['v'])) for i in ids])
# bundle
idx=[json.loads(l.rstrip(',\n')) for l in open(out+'shapes.json') if l.startswith('{')]
N=12; bun=[]; tot=sum(a for a,_ in sz)/N; cur=[]; n=0
for c in idx:
    for v,fn in c['v'].items():
        t=open(out+fn).read().strip()[1:-1]
        if n>tot and v=='d' and len(bun)<N-1: bun.append(cur); cur=[]; n=0
        c['v'][v]=[len(bun),len(cur)]; cur.append(t); n+=len(t)
bun.append(cur)
for f in glob.glob(out+'d/*'): os.remove(f)
os.rmdir(out+'d')
for f in glob.glob(out+'b*.json'): os.remove(f)
for i,b in enumerate(bun): open(out+f'b{i}.json','w').write('[\n'+',\n'.join(b)+'\n]\n')
open(out+'shapes.json','w').write('[\n'+',\n'.join(json.dumps(c) for c in idx)+'\n]\n')
print(sorted(os.listdir(out)),[os.path.getsize(out+f'b{i}.json')//1000 for i in range(len(bun))])
