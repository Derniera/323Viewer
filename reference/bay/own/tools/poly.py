"""poly.py : rigid pipe = straight pieces with round bends; the corner points are fitted to the middle points seen in several photos"""
from tube import *
def rnd(B,R):
    B=[np.asarray(b,float) for b in B]; o=[B[0]]
    for a,b,c in zip(B[:-2],B[1:-1],B[2:]):
        la,lc=np.linalg.norm(a-b),np.linalg.norm(c-b); u=(a-b)/la; v=(c-b)/lc; th=np.arccos(np.clip(u@v,-1,1)); h=min(R/np.tan(th/2),.48*la,.48*lc); r=h*np.tan(th/2); m=u+v; m=m/np.linalg.norm(m); ce=b+m*r/np.sin(th/2); p,q=b+u*h,b+v*h
        e1=(p-ce)/r; w=np.pi-th; e2=-u
        for t in np.linspace(0,w,9): o.append(ce+r*(np.cos(t)*e1+np.sin(t)*e2))
    o.append(B[-1]); return np.array(o)
def fine(P,st=2.):
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; t=np.linspace(0,s[-1],max(3,int(s[-1]/st))); return np.stack([np.interp(t,s,P[:,k]) for k in range(3)],1)
def polyfit(name,mids,B0,R=20.,r=5.5,hold=None,pull=.01,free_R=False,verb=True):
    B0=np.array(B0,float); n=len(B0); M={k:rays(k,v) for k,v in mids.items()}; W=np.full(n,pull); 
    for i,w in (hold or {}).items(): W[i]=w
    def f(x,full=None):
        C=fine(rnd(x[:3*n].reshape(n,3),x[-1] if free_R else R)); o=[]
        for k,(O,D) in M.items():
            d,j,_=dist(O,D,C); o.append(d)
            if full is not None: full[k]=np.round(d,1)
        o.append(((x[:3*n].reshape(n,3)-B0)*W[:,None]).ravel()); return np.concatenate(o)
    x0=np.r_[B0.ravel(),R] if free_R else B0.ravel(); q=least_squares(f,x0,loss='soft_l1',f_scale=1.,max_nfev=200); fu={}; f(q.x,fu); B=q.x[:3*n].reshape(n,3); C=fine(rnd(B,q.x[-1] if free_R else R))
    if verb: print(name,'cost %.2f'%q.cost,'R %.0f'%(q.x[-1] if free_R else R),'corners',B.round(1).tolist()); [print('  ',a,'rms %.1f'%np.sqrt((b**2).mean()),b.tolist()) for a,b in fu.items()]
    paint(name,C,r,{},mids); return B,C,q.cost
