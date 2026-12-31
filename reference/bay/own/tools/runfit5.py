import io,contextlib
with contextlib.redirect_stdout(io.StringIO()):
    from runfit3 import *
X3=-222.
def path(q,i,n=34):
    xr,z0,h1,h2,be,z3,tp,r=q[:8]; y0=q[8+i]; kk=q[12]; t=np.linspace(0,1,n)[:,None]; P=[np.array(p) for p in ((xr,z0),(xr,z0+h1),(X3-h2*np.cos(be),z3+h2*np.sin(be)),(X3,z3))]; C=(1-t)**3*P[0]+3*(1-t)**2*t*P[1]+3*(1-t)*t*t*P[2]+t**3*P[3]
    R=np.c_[np.full(5,xr),np.linspace(z0-45,z0,6)[:-1]]; e=np.linspace(0,30,5)[1:]; E=np.c_[X3+e*np.cos(be),z3-e*np.sin(be)]; Q=np.vstack([R,C,E]); dx=Q[:,0]-xr; return np.c_[Q[:,0],y0+dx*tp+kk*dx*dx/100,Q[:,1]]
def curve(q,i): return e2m(ce(path(q,i)))
def out(q):
    o=[]
    for i in range(4):
        C=curve(q,i); by={}; [by.setdefault(ph,[]).append(x) for ph,x in H[i+1]]
        for ph,X in by.items():
            c=proj(ph,C); o_,_=ray(ph,0,0,Sm); d=np.linalg.norm(C-o_,axis=1); v=(C-o_)/d[:,None]; w=np.cross(v,[0,1.,0]); w/=np.linalg.norm(w,axis=1)[:,None]; r=np.linalg.norm(proj(ph,C+w*q[7])-c,axis=1); X=np.array(X); D=np.linalg.norm(X[:,None]-c[None],axis=2)-r[None]; o.append((i+1,ph,D.min(1)))
    return o
pri=np.array([-338,290,40,45,.1,364,.25,22.5]); sg=np.array([15,15,30,30,.15,2.,.4,1.5])
if __name__=='__main__':
    S=least_squares(lambda q: np.r_[np.concatenate([m/2. for *_,m in out(q)]),(q[:8]-pri)/sg],np.r_[pri,-70,-20,50,111,.1],loss='soft_l1',x_scale=np.r_[10,10,10,10,.1,5,.1,2,10,10,10,10,.1]); q=S.x
    print('rms',round(float(np.sqrt(np.mean(np.concatenate([m for *_,m in out(q)])**2))),2)); print('xr z0 h1 h2 beta z3 tan r',q[:8].round(3),'y',q[8:12].round(1),'k',q[12].round(3)); [print('   H',i,ph,'rms',round(float(np.sqrt((m**2).mean())),1),np.round(m,0).astype(int).tolist()) for i,ph,m in out(q)]; print(path(q,1)[::3].round(0).tolist()); np.save('runfit5.npy',q)
