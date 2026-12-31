"""tube.py : course of a hose from its visible edges (or its middle) in several photos.
fit(name, edges={photo:(left,right)}, mids={photo:[(u,v)..]}, r=radius, P0=[first guess], ...) : every line of sight through an edge point must touch the tube
(distance to the middle line = r; edges={photo:(left side, right side)} as seen when going from the first to the last point), every one through a middle point must meet the middle line.  Prints the misses in mm, draws the result over the photos."""
import sys, json, numpy as np; W='/tmp/claude-1000/s/059416708637/scratchpad/bay/'; sys.path.insert(0,W)
from circ import ray, proj, Sm; from scipy.interpolate import CubicSpline; from scipy.optimize import least_squares; from PIL import Image, ImageDraw
def dense(Q,n=240):
    Q=np.asarray(Q,float); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(Q,axis=0),axis=1))]; return CubicSpline(s,Q)(np.linspace(0,s[-1],n))
def dist(O,D,C):  # smallest distance of every ray to the polyline C, index of the nearest place, and the distance with its sign (+ on the left hand side when going along the hose in the photo)
    e=C[None]-O[:,None]; t=np.einsum('ijk,ik->ij',e,D); v=t[...,None]*D[:,None]-e; d=np.linalg.norm(v,axis=2); j=d.argmin(1); i=np.arange(len(O)); T=np.gradient(C,axis=0)[j]; n=np.cross(T,D); n/=np.linalg.norm(n,axis=1)[:,None]+1e-9; return d[i,j],j,(n*v[i,j]).sum(1)
def rays(ph,P):
    R=[ray(ph,u,v,Sm) for u,v in P]; O=np.array([r[0] for r in R],float); D=np.array([r[1] for r in R],float); return O,D/np.linalg.norm(D,axis=1)[:,None]
def fit(name,edges={},mids={},r=5.,P0=(),K=None,sm=.35,hold=.03,free_r=False,ends=(.5,.02),show=True,box=30,verb=True):
    P0=np.array(P0,float); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P0,axis=0),axis=1))]; K=K or len(P0); X0=np.stack([np.interp(np.linspace(0,s[-1],K),s,P0[:,i]) for i in range(3)],1)
    E={}; allp={k:list(v[0])+list(v[1]) for k,v in edges.items()}
    for k,(l_,r_) in edges.items(): E[k]=(*rays(k,allp[k]),np.r_[np.ones(len(l_)),-np.ones(len(r_))])
    M={k:rays(k,v) for k,v in mids.items()}
    def f(x,full=None):
        rr=x[-1] if free_r else r; Q=x[:3*K].reshape(K,3); C=dense(Q); o=[]
        for k,(O,D,sg) in E.items():
            d,j,sd=dist(O,D,C); o.append(sd-rr*sg)
            if full is not None: full[k+' edge']=np.round(sd-rr*sg,1)
        for k,(O,D) in M.items():
            d,j,_=dist(O,D,C); o.append(d)
            if full is not None: full[k+' mid']=np.round(d,1)
        h=np.linalg.norm(np.diff(Q,axis=0),axis=1); o.append(((Q[2:]-2*Q[1:-1]+Q[:-2])*sm/ max(h.mean(),1)*4).ravel()); o.append((h-h.mean())*.05); w=np.full(K,hold); w[0],w[-1]=ends; o.append(((Q-X0)*w[:,None]).ravel())
        return np.concatenate(o)
    x0=np.r_[X0.ravel(),r] if free_r else X0.ravel(); q=least_squares(f,x0,loss='soft_l1',f_scale=1.5,max_nfev=60); fu={}; f(q.x,fu); Q=q.x[:3*K].reshape(K,3); C=dense(Q)
    if verb:
        print(name,'radius',round(float(q.x[-1]),1) if free_r else r); [print('  ',a,'rms %.1f'%np.sqrt((b**2).mean()),b.tolist()) for a,b in fu.items()]; L=np.linalg.norm(np.diff(C,axis=0),axis=1).sum(); m=dense(Q,max(3,int(L/14)+1)); print('   length %.0f :'%L,' '.join('(%d,%d,%d)'%tuple(np.round(p)) for p in (m if len(m)<40 else m[::len(m)//12])))
    if show:
        T=[]; rr=q.x[-1] if free_r else r
        for k in dict.fromkeys(list(edges)+list(mids)):
            pts=np.array(allp.get(k,[])+list(mids.get(k,[])),float); x0_,y0_=pts.min(0)-box; x1_,y1_=pts.max(0)+box; z=520/max(y1_-y0_,1); im=Image.open(W+f'ph/{k}.jpg').convert('RGB').crop((int(x0_),int(y0_),int(x1_),int(y1_))); im=im.resize((int((x1_-x0_)*z),520),Image.LANCZOS); a=np.asarray(im,float)/255; im=Image.fromarray(((a**.65)*255).astype(np.uint8)); d=ImageDraw.Draw(im)
            u=(np.asarray(proj(k,C))-[int(x0_),int(y0_)])*z; o_=np.array(ray(k,100,100,Sm)[0],float); t=np.gradient(C,axis=0); vw=C-o_; n=np.cross(t,vw); n/=np.linalg.norm(n,axis=1)[:,None]+1e-9
            for s_ in (-1,1): e=(np.asarray(proj(k,C+n*rr*s_))-[int(x0_),int(y0_)])*z; d.line([tuple(p) for p in e],fill=(255,60,60),width=2)
            d.line([tuple(p) for p in u],fill=(60,255,60),width=2)
            for p in pts: q_=(p-[int(x0_),int(y0_)])*z; d.ellipse([q_[0]-3,q_[1]-3,q_[0]+3,q_[1]+3],outline=(255,255,0))
            d.text((4,4),k,fill=(255,255,0)); T.append(im)
        w=sum(t.width+6 for t in T); S=Image.new('RGB',(min(w,1990),526*(1+w//1990)),'white'); x=y=0
        for t in T:
            if x+t.width>1990: x=0; y+=526
            S.paste(t,(x,y)); x+=t.width+6
        S.save(W+f'S/{name}.jpg',quality=88)
    return Q,C
def put(name,C,note=''):
    """stores the course in the project's list of measured lines"""
    f='/home/Derniera/Mazda/Model/reference/bay/own/lines.json'; L=json.load(open(f)); C=np.asarray(C); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(C,axis=0),axis=1))]; n=max(3,int(s[-1]/8)+1); L[name]=dict(P=np.stack([np.interp(np.linspace(0,s[-1],n),s,C[:,k]) for k in range(3)],1).round(1).tolist(),how='edges in several photos (tube.py)'+(', '+note if note else '')); json.dump(L,open(f,'w')); print('stored',name,n,'points')
def bend(name,edges,r,p0,d0,m0,L0=40.,R0=25.,th0=140.,L1=70.,wp=.15,show=True,free_r=False,pR=.02,mids={}):
    """hose as straight piece, one bend and straight piece: start p0, direction d0, turning towards m0 by th0 degrees with radius R0"""
    p0=np.array(p0,float); u=lambda v: np.asarray(v,float)/np.linalg.norm(v); d0=u(d0); m0=u(np.asarray(m0,float)-d0*(np.asarray(m0,float)@d0)); b0=np.cross(d0,m0)
    allp={k:list(v[0])+list(v[1]) for k,v in edges.items()}; E={k:(*rays(k,allp[k]),np.r_[np.ones(len(v[0])),-np.ones(len(v[1]))]) for k,v in edges.items()}; M={k:rays(k,v) for k,v in mids.items()}
    def cur(x,n=60):
        p=p0+x[:3]; d=u(d0+m0*x[3]+b0*x[4]); m=m0+b0*x[5]; m=u(m-d*(m@d)); L=max(x[6],2.); R=max(x[7],10.); th=np.radians(x[8]); c=p+d*L; a=np.linspace(0,th,n); arc=c+R*(np.sin(a)[:,None]*d+(1-np.cos(a))[:,None]*m); e=np.cos(th)*d+np.sin(th)*m; return np.vstack([p+d*np.linspace(0,L,max(3,n//2))[:-1,None],arc,arc[-1]+e*np.linspace(0,L1,n//2)[1:,None]])
    def f(x,full=None):
        C=cur(x); o=[]; rr=r+(x[9] if free_r else 0)
        for k,(O,D,sg) in E.items():
            d,j,sd=dist(O,D,C); o.append(sd-rr*sg)
            if full is not None: full[k]=np.round(sd-rr*sg,1)
        for k,(O,D) in M.items():
            d,j,_=dist(O,D,C); o.append(d)
            if full is not None: full[k+' mid']=np.round(d,1)
        o.append(np.r_[x[:3]*wp,x[3:6]*1.5,(x[7]-R0)*pR,(x[8]-th0)*.01,(x[9]*.5 if free_r else 0)]); return np.concatenate(o)
    x0=np.r_[0,0,0,0,0,0,L0,R0,th0]; x0=np.r_[x0,0.] if free_r else x0; best=None
    for dth in (-25,0,25):
        for db in (-.5,0,.5):
            y=x0.copy(); y[8]+=dth; y[5]=db; q=least_squares(f,y,loss='soft_l1',f_scale=1.5,max_nfev=120)
            if best is None or q.cost<best.cost: best=q
    x=best.x; fu={}; f(x,fu); C=cur(x); print(name,'cost %.1f L0 %.0f R %.0f angle %.0f'%(best.cost,x[6],x[7],x[8]),'radius %.1f'%(r+x[9]) if free_r else ''); [print('  ',a,'rms %.1f'%np.sqrt((b**2).mean()),b.tolist()) for a,b in fu.items()]
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(C,axis=0),axis=1))]; print('   ',' '.join('(%d,%d,%d)'%tuple(np.round([np.interp(t,s,C[:,k]) for k in range(3)])) for t in np.arange(0,s[-1]+1,12)))
    if show: paint(name,C,r+(x[9] if free_r else 0),allp,mids)
    return C
def paint(name,C,rr,allp,mids={},box=40,H=520):
    T=[]
    for k in dict.fromkeys(list(allp)+list(mids)):
        pts=np.array(list(allp.get(k,[]))+list(mids.get(k,[])),float); x0_,y0_=(pts.min(0)-box).astype(int); x1_,y1_=(pts.max(0)+box).astype(int); z=H/max(y1_-y0_,1); im=Image.open(W+f'ph/{k}.jpg').convert('RGB').crop((x0_,y0_,x1_,y1_)); im=im.resize((int((x1_-x0_)*z),H),Image.LANCZOS); a=np.asarray(im,float)/255; im=Image.fromarray(((a**.65)*255).astype(np.uint8)); d=ImageDraw.Draw(im)
        u=(np.asarray(proj(k,C))-[x0_,y0_])*z; o_=np.array(ray(k,100,100,Sm)[0],float); t=np.gradient(C,axis=0); n=np.cross(t,C-o_); n/=np.linalg.norm(n,axis=1)[:,None]+1e-9
        for s_ in (-1,1): e=(np.asarray(proj(k,C+n*rr*s_))-[x0_,y0_])*z; d.line([tuple(p) for p in e],fill=(255,60,60),width=2)
        d.line([tuple(p) for p in u],fill=(60,255,60),width=2)
        for p in pts: q_=(p-[x0_,y0_])*z; d.ellipse([q_[0]-3,q_[1]-3,q_[0]+3,q_[1]+3],outline=(255,255,0))
        d.text((4,4),k,fill=(255,255,0)); T.append(im)
    X=Y=0; pos=[]
    for t in T:
        if X+t.width>1990 and X>0: X=0; Y+=H+6
        pos.append((X,Y)); X+=t.width+6
    S=Image.new('RGB',(max(p[0]+t.width for p,t in zip(pos,T)),Y+H),'white'); [S.paste(t,p) for p,t in zip(pos,T)]; S.save(W+f'S/{name}.jpg',quality=88)
def tri(name='',**q):
    A_=np.zeros((3,3)); b=np.zeros(3); R=[]
    for ph,(u,v) in q.items(): o,d=ray(ph,u,v,Sm); d=np.asarray(d,float)/np.linalg.norm(d); o=np.asarray(o,float); M=np.eye(3)-np.outer(d,d); A_+=M; b+=M@o; R.append((o,d))
    x=np.linalg.solve(A_,b); print(f'{name:34s}',x.round(1).tolist(),'miss mm',[round(float(np.linalg.norm((np.eye(3)-np.outer(d,d))@(x-o))),1) for o,d in R]); return x
