import numpy as np, json, sys, time, importlib; from scipy.optimize import least_squares; from scipy.sparse import lil_matrix; from scipy.spatial.transform import Rotation as Ro
D='/tmp/claude-1000/s/059416708637/scratchpad/bay/'; sys.path.insert(0,D); from obs import O; import model as MD
z=np.load(D+'obs.npz'); names=[str(n) for n in z['names']]; C0=json.load(open(D+'cams0.json')); K=sorted(O); nA=len(z['X']); nM=len(K)
import geo; geo.C={k:{a:(np.array(b) if a in 'Rt' else b) for a,b in v.items()} for k,v in C0.items()}
XM=np.array([geo.tri(O[k])[0] for k in K]); X0=np.vstack([z['X'],XM]); cam=np.concatenate([z['cam'],[names.index(o[0]) for k in K for o in O[k]]]).astype(int); pt=np.concatenate([z['pt'],[nA+i for i,k in enumerate(K) for o in O[k]]]).astype(int); uv=np.vstack([z['uv'],[(o[1],o[2]) for k in K for o in O[k]]]); sg=np.concatenate([np.full(len(z['cam']),.8),np.full(len(uv)-len(z['cam']),1.6)])
s0=106.; nc=len(names); f0=C0[names[0]]['f']
rv=np.array([Ro.from_matrix(C0[n]['R']).as_rotvec() for n in names]); tv=np.array([C0[n]['t'] for n in names])
# work in mm
def start():
    Xm=X0*s0; tm=tv*s0; e=np.array([Xm[nA+K.index(k)] for k in MD.ENG]); m=np.array(list(MD.ENG.values())); S=geo.umeyama(e,m); Re=S[1]; te=S[2]
    b=[k for k in MD.BODY if k in K]; eb=np.array([Xm[nA+K.index(k)] for k in b]); mb=np.array([MD.BODY[k][0] for k in b]); S2=geo.umeyama(eb,mb); return np.concatenate([[f0/1000,0,0,0,0],rv.ravel(),tm.ravel()/100,Xm.ravel()/100,Ro.from_matrix(Re).as_rotvec(),te/100,Ro.from_matrix(S2[1]).as_rotvec(),S2[2]/100,[0.]*2])
nx=len(X0); iR=5; iT=iR+3*nc; iX=iT+3*nc; iE=iX+3*nx; iB=iE+6; iZ=iB+6
def unpack(p): return p[:5],p[iR:iT].reshape(-1,3),p[iT:iX].reshape(-1,3)*100,p[iX:iE].reshape(-1,3)*100,p[iE:iE+6],p[iB:iB+6],p[iZ:]
def res(p):
    g,r,t,X,e,b,zz=unpack(p); q=np.einsum('nij,nj->ni',Ro.from_rotvec(r).as_matrix()[cam],X[pt])+t[cam]; x,y=q[:,0]/q[:,2],q[:,1]/q[:,2]; rr=x*x+y*y; d=1+g[1]*rr+g[2]*rr*rr; P=np.stack([g[0]*1000*x*d+1106+g[3]*100,g[0]*1000*y*d+829.5+g[4]*100],1); a=((P-uv)/sg[:,None]).ravel(); a=np.sign(a)*np.sqrt(2*(np.sqrt(1+(a/2)**2)-1))*2  # soft l1
    Re=Ro.from_rotvec(e[:3]).as_matrix(); out=[a]
    for k,m in MD.ENG.items(): v=Re@X[nA+K.index(k)]+e[3:]*100-m; w=np.array(MD.ENGW[k],float); v=v+np.array([0,0,zz[0]*10 if k[0]=='B' else 0]); out.append(v/w)
    Rb=Ro.from_rotvec(b[:3]).as_matrix()
    for k,(m,w) in MD.BODY.items():
        if k in K: out.append((Rb@X[nA+K.index(k)]+b[3:]*100-np.array(m))/np.array(w,float))
    out.append(np.array([g[1]/.05,g[2]/.05,g[3]/.1,g[4]/.1])); return np.concatenate(out)
def spars():
    n=len(cam); ne=len(MD.ENG); bk=[k for k in MD.BODY if k in K]; A=lil_matrix((2*n+3*ne+3*len(bk)+4,iZ+2),dtype=int)
    for h in (0,1):
        i=2*np.arange(n)+h; A[i,0:5]=1
        for j in range(3): A[i,iR+3*cam+j]=1; A[i,iT+3*cam+j]=1; A[i,iX+3*pt+j]=1
    for a,k in enumerate(MD.ENG): A[2*n+3*a:2*n+3*a+3,iX+3*(nA+K.index(k)):iX+3*(nA+K.index(k))+3]=1; A[2*n+3*a:2*n+3*a+3,iE:iE+6]=1; A[2*n+3*a+2,iZ]=1
    o=2*n+3*ne
    for a,k in enumerate(bk): A[o+3*a:o+3*a+3,iX+3*(nA+K.index(k)):iX+3*(nA+K.index(k))+3]=1; A[o+3*a:o+3*a+3,iB:iB+6]=1
    A[-4:,0:5]=1; return A
if __name__=='__main__':
    t0=time.time(); p=start(); print('start cost',(res(p)**2).sum()/2, len(p)); r=least_squares(res,p,jac_sparsity=spars(),x_scale='jac',method='trf',max_nfev=25,tr_solver='lsmr'); p=r.x; print('cost',r.cost,r.nfev,round(time.time()-t0),'s'); g,rr,t,X,e,b,zz=unpack(p); print('f',g[0]*1000,'k',g[1:3],'c',g[3:]*100,'z boots',zz[0]*10)
    C={n:dict(R=Ro.from_rotvec(rr[i]).as_matrix().tolist(),t=t[i].tolist(),f=g[0]*1000,cx=1106+g[3]*100,cy=829.5+g[4]*100,k=g[1],k2=g[2]) for i,n in enumerate(names)}; json.dump(C,open(D+'cams.json','w')); Re=Ro.from_rotvec(e[:3]).as_matrix(); Rb=Ro.from_rotvec(b[:3]).as_matrix(); np.savez(D+'frames.npz',Re=Re,te=e[3:]*100,Rb=Rb,tb=b[3:]*100); np.save(D+'pts.npy',X[:nA]); 
    q=res(p); print('auto rms px',np.sqrt((q[:2*len(z['cam'])]**2).mean())*.8)
    for i,k in enumerate(K): m=pt==nA+i; 
