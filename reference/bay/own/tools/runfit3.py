import io,contextlib
with contextlib.redirect_stdout(io.StringIO()):
    from chfit import *
from chf import ch,ce; from fr import e2m,m2e
# chamber frame: elliptical quarter arc from the riser (xr, z1) to the apex (xr+a, zt), then slope down; heading psi
def curve(q,i):
    xr,zt,a,b,psi,r,al=q[:7]; y0=q[7+i]; h=(np.cos(psi),np.sin(psi)); t=np.linspace(0,np.pi/2,24); u=a*(1-np.cos(t)); w=zt-b+b*np.sin(t); ur=np.zeros(6); wr=np.linspace(zt-b-50,zt-b,7)[:-1]; e=np.linspace(0,60,9)[1:]
    U=np.r_[ur,u,u[-1]+e*np.cos(al)]; W=np.r_[wr,w,w[-1]-e*np.sin(al)]; return e2m(ce(np.c_[xr+U*h[0],y0+U*h[1],W]))
def out(q):
    o=[]
    for i in range(4):
        C=curve(q,i); by={}; [by.setdefault(ph,[]).append(x) for ph,x in H[i+1]]
        for ph,X in by.items():
            c=proj(ph,C); o_,_=ray(ph,0,0,Sm); d=np.linalg.norm(C-o_,axis=1); v=(C-o_)/d[:,None]; w=np.cross(v,[0,1.,0]); w/=np.linalg.norm(w,axis=1)[:,None]; r=np.linalg.norm(proj(ph,C+w*q[5])-c,axis=1); X=np.array(X); D=np.linalg.norm(X[:,None]-c[None],axis=2)-r[None]; o.append((i+1,ph,D.min(1)))
    return o
def fit(q0,sg):
    pri=np.array(q0[:7]); S=least_squares(lambda q: np.r_[np.concatenate([m/2. for *_,m in out(q)]),(q[:7]-pri)/sg],q0,loss='soft_l1',x_scale=np.r_[10,10,10,10,.1,2,.1,10,10,10,10]); return S.x
best=[]
for psi in (.2,.5):
    for b in (50,80):
        q=fit(np.r_[-335,368,70,b,psi,23.,.05,np.array([-70,-18,51,111])],np.array([40,12,30,40,1,3.,.2])); e=float(np.sqrt(np.mean(np.concatenate([m for *_,m in out(q)])**2))); best.append((e,q)); print(round(e,2),q.round(2))
e,q=min(best,key=lambda t:t[0]); [print('   H',i,ph,'rms',round(float(np.sqrt((m**2).mean())),1),np.round(m,0).astype(int).tolist()) for i,ph,m in out(q)]; np.save('runfit3.npy',q)
