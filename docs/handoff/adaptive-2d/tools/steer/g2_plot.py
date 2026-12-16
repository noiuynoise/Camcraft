import json,os,sys
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt, numpy as np
from matplotlib.collections import LineCollection
D=os.path.expanduser('~/.local/share/camcraft-adaptive/steer/')
doc=json.load(open(D+'front.json')); tag=sys.argv[1] if len(sys.argv)>1 else ''
fig,ax=plt.subplots(len(doc),3,figsize=(22,4.2*len(doc)),gridspec_kw=dict(width_ratios=[3,1.3,1.6]))
for i,c in enumerate(doc):
    for j in (0,1):
        a=ax[i][j]
        for g,col in((c['stock'],'#f3e3b0'),(c['keep'],'#ddd')):
            for l in g: a.fill(*zip(*l),color=col,zorder=0)
        for k,p in enumerate(c['passes']):
            P=np.array(p['pts']); lc=LineCollection(np.stack([P[:-1],P[1:]],1),array=np.array(p['loads'])*100,cmap='turbo',clim=(0,15.4),lw=1.2); a.add_collection(lc)
        a.set_aspect('equal')
    L=c['stock'][0]; xm=max(x for x,_ in L)
    ax[i][0].set_xlim(-8,xm+6); ax[i][0].set_ylim(-18,12); ax[i][0].set_title(f"wall at {c['deg']:g} deg, smallest turn {c['turn']:g} mm (colour: overlap, % of D)"); fig.colorbar(lc,ax=ax[i][0])
    e=[p['pts'][-1] for p in c['passes']]; x=sorted(q[0] for q in e)[len(e)//2]; y=sorted(q[1] for q in e)[len(e)//2]
    ax[i][1].set_xlim(x-10,x+8); ax[i][1].set_ylim(y-12,y+12)
    for k,p in enumerate(c['passes']):
        P=np.array(p['pts']); s=np.r_[0,np.cumsum(np.hypot(*np.diff(P,axis=0).T))][1:]
        ax[i][2].plot(s,np.array(p['loads'])*100+0*k,lw=.8)
    ax[i][2].axhline(15.38,color='r',ls=':'); ax[i][2].set_title('overlap (% of D) along each of the 12 passes'); ax[i][2].set_ylim(0,17)
plt.tight_layout(); plt.savefig(D+f'g2_fronts{tag}.png',dpi=65)
