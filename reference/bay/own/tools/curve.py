"""3D course of a hose or edge from its centre line in several photos.  curve({photo: [(u,v),...], ...}, frame) : first photo = reference (its whole length is solved)"""
from geo import *; from scipy.interpolate import CubicSpline
def pl(P,n=400):
    P=np.array(P,float); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]
    if len(P)==2: f=lambda t: np.stack([np.interp(t,s,P[:,i]) for i in (0,1)],-1)
    else: cs=CubicSpline(s,P); f=lambda t: cs(t)
    return f(np.linspace(0,s[-1],n)),s[-1],f
def near(Q,q):  # nearest point of dense polyline Q to points q: signed distance, end flag
    d=np.linalg.norm(Q[None]-q[:,None],axis=2); j=d.argmin(1); k=np.clip(j,1,len(Q)-2); t=Q[k+1]-Q[k-1]; t/=np.linalg.norm(t,axis=1)[:,None]; n=np.stack([-t[:,1],t[:,0]],1); e=q-Q[k]; return (e*n).sum(1), np.maximum(0,np.maximum(-(e*t).sum(1)*(j==0),(e*t).sum(1)*(j==len(Q)-1))), j/(len(Q)-1)
def curve(obs, S=(1.,np.eye(3),np.zeros(3)), n=None, zr=(250,1500), sm=.012, step=25., end=None, debug=0):
    ph=list(obs); A=ph[0]; QA,LA,fA=pl(obs[A]); B={k:pl(obs[k])[0] for k in ph[1:]}
    n=n or 14; U=fA(np.linspace(0,LA,n)); O,Dr=zip(*[ray(A,u,v) for u,v in U]); O=np.array(O); Dr=np.array(Dr); Z=np.linspace(*zr,260); fw=C[A]['R'][2]; Dr=Dr/(Dr@fw)[:,None]
    # cost volume and dynamic programme for the start depths
    V=np.zeros((n,len(Z)))
    for k,Q in B.items():
        P=(O[:,None]+Dr[:,None]*Z[None,:,None]).reshape(-1,3); q,z=proj(C[k],P); d,o,_=near(Q,q); inn=(z>50); c=np.minimum(np.abs(d),60)+np.where(o>12,25,0)*1.; c=np.where(inn,c,60); V+=c.reshape(n,-1)
    W=.35; G=np.abs(Z[:,None]-Z[None])*W; c=V[0]; bk=[]
    for i in range(1,n): t=c[None]+G; b=t.argmin(1); bk.append(b); c=t[np.arange(len(Z)),b]+V[i]
    j=c.argmin(); J=[j]
    for b in bk[::-1]: j=b[j]; J.append(j)
    z0=Z[np.array(J[::-1])]; L0=None
    def f(z,full=None):
        P=O+Dr*z[:,None]; r=[]
        for k,Q in B.items():
            q,_=proj(C[k],P); d,o,_=near(Q,q); w=(o<12).astype(float); r.append(np.where(w>0,d,np.sign(d)*np.minimum(np.abs(d),3)*.2)/1.5)
            if full is not None: full.setdefault(k,[]).append(np.round(d*w,1))
        seg=np.linalg.norm(np.diff(P,axis=0),axis=1).mean(); dd=(P[2:]-2*P[1:-1]+P[:-2])/max(seg,1); r.append((dd*seg*sm*10).ravel()/1.)
        if end:
            for i,p,w in end: r.append((P[i]-np.asarray(inv(S,p)[0]))/w)
        return np.concatenate(r)
    s=least_squares(f,z0,loss='soft_l1',f_scale=2.); z=s.x; full={}; f(z,full); P=O+Dr*z[:,None]
    a,b={},{}; f(z+10,a); f(z-10,b); full['sens']=[np.round(np.sqrt(sum(((np.array(a[k][0])-np.array(b[k][0]))/2)**2 for k in B)),1)]
    return app(S,P), full
def rep(name,obs,S,**k):
    P,fu=curve(obs,S,**k); print(name); print('  '+' '.join('('+','.join(f'{x:.0f}' for x in p)+')' for p in P)); [print('   ',a,'px' if a!='sens' else 'px per 10 mm depth',b[0].tolist()) for a,b in fu.items()]; return P
