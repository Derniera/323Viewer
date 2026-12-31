import json, numpy as np
from scipy.optimize import least_squares
D='/tmp/claude-1000/s/059416708637/scratchpad/bay/'; C={k:{a:(np.array(b) if a in 'Rt' else b) for a,b in v.items()} for k,v in json.load(open(D+'cams.json')).items()}
def und(c,u,v):
    x=(u-c['cx'])/c['f']; y=(v-c['cy'])/c['f']; X,Y=x,y
    for _ in range(8): r=X*X+Y*Y; d=1+c['k']*r+c.get('k2',0)*r*r; X,Y=x/d,y/d
    return X,Y
def proj(c,P):
    q=np.atleast_2d(P)@c['R'].T+c['t']; x,y=q[:,0]/q[:,2],q[:,1]/q[:,2]; r=x*x+y*y; d=1+c['k']*r+c.get('k2',0)*r*r; return np.stack([c['f']*x*d+c['cx'],c['f']*y*d+c['cy']],1), q[:,2]
def ray(ph,u,v,S=None):
    """origin and direction in SfM frame, or in the car frame with similarity S"""
    c=C[ph]; x,y=und(c,u,v); d=c['R'].T@np.array([x,y,1.]); o=-c['R'].T@c['t']; d/=np.linalg.norm(d)
    if S is not None: s,R,t=S; o=s*R@o+t; d=R@d
    return o,d
def tri(obs,S=None,ref=True):
    """obs: [(photo,u,v),...] -> point, rms px, min..max ray distance"""
    A=np.zeros((3,3)); b=np.zeros(3)
    for ph,u,v in obs: o,d=ray(ph,u,v); M=np.eye(3)-np.outer(d,d); A+=M; b+=M@o
    X=np.linalg.solve(A,b); f=lambda X: np.concatenate([(proj(C[ph],X)[0][0]-[u,v]) for ph,u,v in obs])
    if ref: X=least_squares(f,X,loss='soft_l1',f_scale=3.).x
    e=f(X).reshape(-1,2); 
    if S is not None: s,R,t=S; X=s*R@X+t
    return X, np.linalg.norm(e,axis=1)
def umeyama(A,B,w=None):
    A,B=np.asarray(A,float),np.asarray(B,float); w=np.ones(len(A)) if w is None else np.asarray(w,float); w=w/w.sum(); ma,mb=w@A,w@B; a,b=A-ma,B-mb; H=(b*w[:,None]).T@a; U,D_,Vt=np.linalg.svd(H); S_=np.diag([1,1,np.sign(np.linalg.det(U@Vt))]); R=U@S_@Vt; s=np.trace(np.diag(D_)@S_)/(w@(a**2).sum(1)); return s,R,mb-s*R@ma
def app(S,P): s,R,t=S; return s*np.atleast_2d(P)@R.T+t
def inv(S,P): s,R,t=S; return (np.atleast_2d(P)-t)@R/s
