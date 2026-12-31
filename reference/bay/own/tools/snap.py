"""snap.py name:Dmm[:range%] ...  refine measured lines on the hose edges in all their photos -> lines2.json"""
import sys, json; from curve import *; from fr import Sm; from PIL import Image; from scipy.ndimage import gaussian_filter, map_coordinates; from scipy.interpolate import CubicSpline, make_lsq_spline, splprep, splev
_g={}
def grad(ph):
    if ph not in _g:
        a=np.asarray(Image.open(D+f'ph/{ph}.jpg').convert('RGB'),float); a=gaussian_filter(np.log(a+18)*70,(1.3,1.3,0)); _g[ph]=[(np.gradient(a[...,c],axis=1),np.gradient(a[...,c],axis=0)) for c in range(3)]
    return _g[ph]
def smooth3(P,n,s=0.):
    P=np.asarray(P); d=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; tck,u=splprep(P.T,u=d,s=s*len(P),k=min(3,len(P)-1)); return np.array(splev(np.linspace(0,d[-1],n),tck)).T
def refine(name,ln,Dm,rng=.25,M=46,it=3,R=12,ends=True,verb=True):
    P=np.array(ln['P'],float); obs={k:np.array(v) for k,v in ln['obs'].items()}; info=''
    E0=(P[0].copy(),P[-1].copy())
    for step in range(it):
        Q=smooth3(P,M,2. if step==0 else .5); T=np.gradient(Q,axis=0); T/=np.linalg.norm(T,axis=1)[:,None]; ms={}; Dl=[]
        rad=R if step==0 else (R*.7 if step==1 else R*.5)
        for ph,ob in obs.items():
            c=C[ph]; q,z=proj(c,inv(Sm,Q)); t=np.gradient(q,axis=0); t/=np.linalg.norm(t,axis=1)[:,None]+1e-9; nn=np.stack([-t[:,1],t[:,0]],1); O_=pl(ob)[0]; d,o,s=near(O_,q); ok=(o<4)&(np.abs(d)<60)&(q[:,0]>8)&(q[:,0]<2204)&(q[:,1]>8)&(q[:,1]<1651)
            if ok.sum()<5: continue
            cen=np.where(ok[:,None],O_[np.round(s*(len(O_)-1)).astype(int)],q) if step==0 else q  # first pass: around the reading itself
            G=grad(ph); off=np.arange(-rad-60,rad+60.5,1.); X=cen[:,None,:]+nn[:,None,:]*off[None,:,None]; g=0
            for gx,gy in G: v=map_coordinates(gx,[X[...,1],X[...,0]],order=1,mode='nearest')*nn[:,None,0]+map_coordinates(gy,[X[...,1],X[...,0]],order=1,mode='nearest')*nn[:,None,1]; g=g+np.abs(v)
            g=np.minimum(g/3,14.); cand=np.arange(-rad,rad+.1,1.); best=None
            for f in (np.linspace(1-rng,1+rng,9) if step<2 else [1.]):
                w=c['f']*Dm*f/z; S_=np.zeros((M,len(cand)))
                for i in range(M):
                    a=np.interp(cand-w[i]/2,off,g[i]); b=np.interp(cand+w[i]/2,off,g[i]); mid=np.interp(cand,off,g[i])+np.interp(cand-w[i]*.25,off,g[i])*.5+np.interp(cand+w[i]*.25,off,g[i])*.5; S_[i]=np.minimum(a,b)*1.4+.3*(a+b)-.12*mid-(.035 if step==0 else .02)*cand**2
                S_[~ok]=0; pen=np.abs(cand[:,None]-cand[None])*.9; V=S_[0]; bk=[]
                for i in range(1,M): m=V[None]-pen; j=m.argmax(1); bk.append(j); V=m[np.arange(len(cand)),j]+S_[i]
                j=V.argmax(); J=[j]
                for b in bk[::-1]: j=b[j]; J.append(j)
                J=np.array(J[::-1]); sc=V.max()/max(ok.sum(),1)
                if best is None or sc>best[0]: best=(sc,f,cand[J],S_[np.arange(M),J])
            sc,f,cc,ss=best; good=ok&(ss>2.2); ms[ph]=(cen+nn*cc[:,None],good,np.clip(ss/6,.1,1.),nn); Dl.append((f*Dm,sc,good.sum(),ph))
        # least squares for the curve: control points
        nk=max(5,min(16,int(np.linalg.norm(np.diff(Q,axis=0),axis=1).sum()/28)+3)); K0=smooth3(Q,nk); par=np.linspace(0,1,nk); pm=np.linspace(0,1,M); B=np.array([CubicSpline(par,np.eye(nk)[i])(pm) for i in range(nk)]).T
        def f_(k):
            A=B@k.reshape(nk,3); r=[]
            for ph,(uv,gd,w,nn) in ms.items():
                q,_=proj(C[ph],inv(Sm,A)); r.append(((q-uv)*nn).sum(1)*gd*w/1.2)
            h=np.linalg.norm(np.diff(A,axis=0),axis=1).mean(); r.append(((A[2:]-2*A[1:-1]+A[:-2])/h*2.2).ravel()); r.append(((A-Q)*.05).ravel()); r.append((A[0]-E0[0])*.35); r.append((A[-1]-E0[1])*.35); sg=np.linalg.norm(np.diff(A,axis=0),axis=1); r.append((sg-sg.mean())*.3); return np.concatenate(r)
        s=least_squares(f_,K0.ravel(),loss='soft_l1',f_scale=2.,max_nfev=30); A=B@s.x.reshape(nk,3); P=A
    if Dl: w=np.array([d[1]*d[2] for d in Dl]); Dn=float((np.array([d[0] for d in Dl])*w).sum()/w.sum())
    res={}
    for ph,(uv,gd,w,nn) in ms.items(): q,_=proj(C[ph],inv(Sm,P)); r=np.abs(((q-uv)*nn).sum(1))[gd]; res[ph]=(int(gd.sum()),float(np.sqrt((r**2).mean())) if len(r) else 0,float(r.max()) if len(r) else 0)
    sh=np.linalg.norm(P[:,None]-smooth3(ln['P'],200)[None],axis=2).min(1)
    if verb: print(f'{name}: D {Dm} ' + ' '.join(f'{p}:{n}pts rms{a:.1f} max{b:.1f}' for p,(n,a,b) in res.items())+f' | moved mean {sh.mean():.1f} max {sh.max():.1f} mm')
    return P,res
if __name__=='__main__':
    LN=json.load(open(D+'lines.json')); 
    try: L2=json.load(open(D+'lines2.json'))
    except Exception: L2={}
    for a in sys.argv[1:]:
        q=a.split(':'); P_,res=refine(q[0],LN[q[0]],float(q[1]),float(q[2])/100 if len(q)>2 else .2); L2[q[0]]=dict(P=P_.tolist(),D=float(q[1]),obs=LN[q[0]]['obs'],res=res)
        if '-v' in q: print('   ',[tuple(int(x) for x in p) for p in P_[::5]])
    json.dump(L2,open(D+'lines2.json','w'))
