import re,os
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
D=os.path.expanduser('~/.local/share/camcraft-adaptive/steer/')
rows=[]
for l in open(D+'logs/g1.log'):
    m=re.match(r'(.*?)\s+exact\s+([\d.]+)\s+old\s+([\d.]+) \|(.*)',l)
    if m: rows.append((m[1],float(m[2]),float(m[3]),{float(a):(float(b),float(c)) for a,b,c in re.findall(r'([\d.]+): ([+-][\d.]+)\.\.([+-][\d.]+)',m[4])}))
rows=[r for r in rows if ('ae 1.464' in r[0] and 'tilt 10' not in r[0]) or 'sliver 0.3' in r[0] or 'R8' in r[0] or 'R20' in r[0]]
fig,ax=plt.subplots(figsize=(11,7))
for i,(n,e,o,c) in enumerate(rows):
    for k,h in enumerate((0.08,0.02,0.01)):
        ax.plot(c[h],[i+.2*(k-1)]*2,lw=5,color=('#bbb','#2a6fdb','#1a9a5a')[k],label=f'grid cell {h} mm' if i==0 else None)
    ax.plot([o-e],[i],'rx',label='old oracle (0.083 mm)' if i==0 else None)
ax.axvline(0,color='k',lw=.6); ax.axvline(-.74,color='r',ls=':',lw=1); ax.axvline(.74,color='r',ls=':',lw=1,label='margin full step to limit')
ax.set_yticks(range(len(rows)),[f'{n}  ({e:.1f}%)' for n,e,_,_ in rows]); ax.set_xlim(-3,3); ax.invert_yaxis()
ax.set_xlabel('reading minus exact answer, % of D (bar: range over 16 cell shifts)'); ax.legend(loc='lower right'); ax.set_title('Gate 1: overlap reading against exact answers'); plt.tight_layout(); plt.savefig(D+'g1_overlap.png',dpi=90)
