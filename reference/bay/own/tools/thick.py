"""thick.py [prefix ...] : thickness of every visible hose, pipe or lead measured in the photos: brightness profile across the line, the pair of edges with the strongest steps"""
import sys, json, numpy as np; W='/tmp/claude-1000/s/059416708637/scratchpad/bay/'; sys.path.insert(0,W); from tube import ray, proj, Sm; from PIL import Image
from embreex import rtcore_scene as rs; from embreex.mesh_construction import TriangleMesh; from scipy.ndimage import map_coordinates, gaussian_filter1d
pre=tuple(sys.argv[1:]) or ('ac.','brk.vac','clu.feed','cool.','eng.','fuel.','ign.','int.','ste.','vac.','ele.wash','exh.o2')
T=np.load(W+'scene.npz')['T']; sc=rs.EmbreeScene(); TriangleMesh(sc,T); R=json.load(open(W+'rcar.json')); PH=[f'p{i:02d}' for i in range(1,15)]; IM={}; O={}
for ph in PH: IM[ph]=np.asarray(Image.open(W+f'ph/{ph}.jpg').convert('RGB')).astype(float); O[ph]=np.array(ray(ph,900,800,Sm)[0],float)
def dense(p,st=4.): p=np.array(p,float); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]; t=np.linspace(0,s[-1],max(3,int(s[-1]/st))); return np.c_[[np.interp(t,s,p[:,i]) for i in range(3)]].T
for r,v in sorted(R.items()):
    if not r.startswith(pre): continue
    P=dense(v['path']); D=v['D']; 
    if P[:,0].min()<-700: continue
    tg=np.gradient(P,axis=0); tg/=np.linalg.norm(tg,axis=1)[:,None]; res=[]; per={}
    for ph in PH:
        o=O[ph]; dr=P-o; L=np.linalg.norm(dr,axis=1); d=dr/L[:,None]; q=sc.run(np.broadcast_to(o,dr.shape).astype(np.float32).copy(),d.astype(np.float32),output=1); see=(q['tfar']>L-D/2-3)&(q['primID']>=0)
        n=np.cross(tg,d); sn=np.linalg.norm(n,axis=1); n/=sn[:,None]+1e-9; see&=sn>.55; uv=np.asarray(proj(ph,P)); see&=(uv[:,0]>30)&(uv[:,0]<2180)&(uv[:,1]>30)&(uv[:,1]<1630)
        k=np.where(see)[0]
        if len(k)<3: continue
        x=np.arange(-1.15*D-3,1.15*D+3.01,.2); prof=[]
        for i in k:
            Q=np.asarray(proj(ph,P[i]+n[i]*x[:,None])); prof.append(np.stack([map_coordinates(IM[ph][...,c],[Q[:,1]-.5,Q[:,0]-.5],order=1,mode='nearest') for c in range(3)],1))
        pr=np.array(prof); mmpx=1/max(np.linalg.norm(np.asarray(proj(ph,P[k[0]]+n[k[0]]*5))-np.asarray(proj(ph,P[k[0]])))/5,1e-6)
        for a in range(0,len(k)-2,2):
            g=gaussian_filter1d(pr[a:a+3].mean(0),max(1.2,.6*mmpx/.2),axis=0); G=np.linalg.norm(np.gradient(g,axis=0),axis=1); best=(0,0,0)
            for w in np.arange(.55*D,1.35*D,.2):
                for c in np.arange(-.22*D-1.5,.22*D+1.51,.4):
                    s=np.interp(c-w/2,x,G)*np.interp(c+w/2,x,G)
                    if s>best[0]: best=(s,w,c)
            res.append((best[1],best[2],np.sqrt(best[0]))); per.setdefault(ph,[]).append(best[1])
    if len(res)>=5:
        q=np.array(res); w=q[:,2]; o_=np.argsort(q[:,0]); cw=np.cumsum(w[o_])/w.sum(); m=q[o_,0][np.searchsorted(cw,.5)]; lo,hi=q[o_,0][np.searchsorted(cw,.25)],q[o_,0][min(np.searchsorted(cw,.75),len(q)-1)]
        print(f"{'>>' if abs(m-D)>.12*D and (hi-lo)<.3*D else '  '} {r:20s} model {D:5.1f}  photos {m:5.1f}  (middle half {lo:.1f} to {hi:.1f}, {len(q)} places)  "+' '.join(f"{p[1:]}:{np.median(z):.0f}" for p,z in per.items()))
