"""fits circles with a common axis (hose clamps ...) to edge points read in several photos"""
import sys; sys.path.insert(0,"/tmp/claude-1000/s/059416708637/scratchpad/bay"); sys.path.append("/home/Derniera/Mazda/Model/cad")
from pj import *; import numpy as np; from scipy.optimize import least_squares; from scipy.spatial import cKDTree
def fit(E, c0, n0, r0, offs, free_r=True, fix_n=False, pr=True, wr=None):
    """E: list of (composite, k, [(u,v)..]) k = index of circle; offs: start offsets along the axis per circle (first = 0)"""
    ob=[]; n0=np.array(n0,float)
    for c,k,pts in E:
        for q in pts: ph,x=one(c,*q); ob.append((ph,k,x))
    R_=np.array((0,0,1.)) if abs(n0[2])/np.linalg.norm(n0)<.8 else np.array([1.,0,0]); a=np.linspace(0,2*np.pi,241); n0=np.array(n0,float)/np.linalg.norm(n0); K=len(offs)
    def circ(p,k):
        n=n0+(p[4]*np.cross(n0,R_)+p[5]*np.cross(n0,np.cross(n0,R_)) if not fix_n else 0); n/=np.linalg.norm(n); u=np.cross(n,R_); u/=np.linalg.norm(u); v=np.cross(n,u); c=p[:3]+n*(offs[0] if k==0 else p[5+k]); return c+p[3]*(np.cos(a)[:,None]*u+np.sin(a)[:,None]*v), c, n
    def res(p):
        o=[]; P2={}
        for ph,k,x in ob:
            if (ph,k) not in P2: P2[ph,k]=proj(ph,circ(p,k)[0])
            Q=P2[ph,k]; d=np.linalg.norm(Q-x,axis=1); i=int(np.argmin(d)); t=Q[(i+1)%240]-Q[i-1]; t/=np.linalg.norm(t)+1e-9; w=np.array(x)-Q[i]; o.append(w[0]*-t[1]+w[1]*t[0])
        if not free_r: o.append((p[3]-r0)*50)
        if wr: o.append((p[3]-r0)/wr)
        return np.array(o)
    p0=np.r_[c0,r0,0,0,list(offs[1:])]; s=least_squares(res,p0,loss='soft_l1',f_scale=1.5,x_scale=np.r_[10,10,10,3,.1,.1,[5]*(K-1)]); r=res(s.x)
    out=[circ(s.x,k) for k in range(K)]
    if pr: print('centre',s.x[:3].round(1),'r',round(s.x[3],1),'axis',out[0][2].round(3),'offsets',s.x[6:].round(1),'rms px',round(float(np.sqrt((r**2).mean())),2),'max',round(float(abs(r).max()),1)); 
    return s.x,out
