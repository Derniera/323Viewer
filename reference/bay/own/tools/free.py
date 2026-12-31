"""free.py: planned courses against all parts of the scene.  chk(name, pts, D, skip) -> closest parts along the course and tightest bend"""
import sys, numpy as np; sys.path.insert(0,'/tmp/claude-1000/s/059416708637/scratchpad/bay'); sys.path.insert(0,'/home/Derniera/Mazda/Model/cad')
from near import tri_dist, load; from core import spline; from scipy.spatial import cKDTree
T,I,N=load(); mid=T.mean(1); rad=np.linalg.norm(T-mid[:,None],axis=2).max(1); big=rad>25; tr=cKDTree(mid[~big]); ib=np.where(big)[0]; ism=np.where(~big)[0]
def dens(pts,st=5.):
    C=np.array(spline([tuple(map(float,p)) for p in pts],8)); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(C,axis=0),axis=1))]; m=max(3,int(s[-1]/st)+1); t=np.linspace(0,s[-1],m); return np.array([np.interp(t,s,C[:,k]) for k in range(3)]).T,t
def bend(C):
    a,b,c=C[:-2],C[1:-1],C[2:]; la=np.linalg.norm(b-a,axis=1); lb=np.linalg.norm(c-b,axis=1); lc=np.linalg.norm(c-a,axis=1); ar=np.linalg.norm(np.cross(b-a,c-a),axis=1)/2; return la*lb*lc/np.maximum(4*ar,1e-9)
def chk(name,pts,D,skip=(),g=2.5,n=9,quiet=False):
    C,t=dens(pts); hit={}
    for p,u in zip(C,t):
        k=np.r_[ism[tr.query_ball_point(p,D/2+g+26)],ib[np.linalg.norm(mid[ib]-p,axis=1)<rad[ib]+D/2+g+1]].astype(int)
        if not len(k): continue
        d=tri_dist(p,T[k,0],T[k,1],T[k,2])-D/2; q=k[d<g]
        for i_,dd in zip(I[q],d[d<g]):
            m=N[i_]
            if any(m.startswith(s) for s in skip): continue
            h=hit.setdefault(m,[9,None,[]]); h[2].append(u)
            if dd<h[0]: h[0]=float(dd); h[1]=p.round().astype(int).tolist()
    R=bend(C); i=int(np.argmin(R)); L=t[-1]
    if not quiet:
        print(f'{name}  D{D} L{L:.0f}  tightest bend R{R[i]:.0f} at {C[i+1].round().astype(int).tolist()}')
        for v in sorted(hit.items(),key=lambda q:q[1][0])[:n]: print(f'    {v[1][0]:6.1f} {v[0]:30s} at {v[1][1]}  mm {min(v[1][2]):.0f}-{max(v[1][2]):.0f}')
    return C,hit
