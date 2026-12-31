"""near.py [min_gap]            -> every route of the bay: places where its tube is closer than min_gap to another part (scene from view.py scene)
   near.py id-prefix ...        -> only these routes, more detail"""
import sys, json, pickle, numpy as np; from scipy.spatial import cKDTree
W='/tmp/claude-1000/s/059416708637/scratchpad/bay/'; sys.path.insert(0,'/home/Derniera/Mazda/Model/cad')
def tri_dist(p,A,B,C):
    """distance of point p to triangles"""
    ab,ac,ap=B-A,C-A,p-A; d1,d2=(ab*ap).sum(1),(ac*ap).sum(1); bp=p-B; d3,d4=(ab*bp).sum(1),(ac*bp).sum(1); cp=p-C; d5,d6=(ab*cp).sum(1),(ac*cp).sum(1)
    vc=d1*d4-d3*d2; vb=d5*d2-d1*d6; va=d3*d6-d5*d4; den=va+vb+vc; den=np.where(np.abs(den)<1e-12,1e-12,den); v,w=vb/den,vc/den; Q=A+ab*v[:,None]+ac*w[:,None]
    def seg(P,D,L): t=np.clip((L)/np.maximum((D*D).sum(1),1e-12),0,1); return P+D*t[:,None]
    ins=(va>=0)&(vb>=0)&(vc>=0); q1=seg(A,ab,d1); q2=seg(A,ac,d2); bc=C-B; q3=seg(B,bc,(bc*bp).sum(1)); D=np.stack([np.linalg.norm(p-q,axis=1) for q in (q1,q2,q3)],1).min(1); return np.where(ins,np.linalg.norm(p-Q,axis=1),D)
def load():
    Z=np.load(W+'scene.npz'); return Z['T'].astype(np.float64),Z['I'],pickle.load(open(W+'scene.pkl','rb'))
def main():
    a=sys.argv[1:]; g=1.; 
    if a and a[0].replace('.','').replace('-','').isdigit(): g=float(a.pop(0))
    T,I,N=load(); R=json.load(open('/home/Derniera/Mazda/Model/reference/routes.json')); mid=T.mean(1); rad=np.linalg.norm(T-mid[:,None],axis=2).max(1); big=rad>25; tr=cKDTree(mid[~big]); ib=np.where(big)[0]; ism=np.where(~big)[0]
    import asm; D=asm.load(asm.MODS,raw=True); RQ={}; [RQ.update(q['routes']) for q in D.values()]
    from core import spline
    for i in sorted(RQ):
        if a and not any(i.startswith(x) for x in a): continue
        r=RQ[i]; st=R.get(i); P=np.array(st['path'] if st and st['pts']==r['pts'] else r['pts'],float); F=np.array(r['F']); P=P@F[:3,:3].T+F[:3,3]
        if P[:,0].max()<-420: continue
        C=np.array(spline([tuple(p) for p in P],8)); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(C,axis=0),axis=1))]; m=max(2,int(s[-1]/5)); C=np.array([np.interp(np.linspace(0,s[-1],m),s,C[:,k]) for k in range(3)]).T; t=np.linspace(0,s[-1],m); hit={}
        own={i,i.rsplit('.',1)[0]} if i.startswith(('ele.harness',)) else {i}; own|={'ele.plugs','ele.loomtube'} if i.startswith('ele.harness') else set()
        for p,u in zip(C,t):
            k=np.r_[ism[tr.query_ball_point(p,r['D']/2+g+26)],ib[np.linalg.norm(mid[ib]-p,axis=1)<rad[ib]+r['D']/2+g+1]].astype(int)
            if not len(k): continue
            d=tri_dist(p,T[k,0],T[k,1],T[k,2])-r['D']/2; q=k[d<g]
            for n,dd in zip(I[q],d[d<g]):
                if N[n] in own: continue
                h=hit.setdefault(N[n],[9,None,[]]); h[2].append(u)
                if dd<h[0]: h[0]=float(dd); h[1]=p.round().astype(int).tolist()
        L=s[-1]; out=[(v[0],n,v[1],round(min(v[2])),round(max(v[2]))) for n,v in hit.items() if not (max(v[2])<r['D']*1.3+6 or min(v[2])>L-r['D']*1.3-6)]
        if out: print(f"{i}  D{r['D']} L{L:.0f}"); [print(f'     {d:6.1f} {n:34s} at {p}  mm {u0}-{u1}') for d,n,p,u0,u1 in sorted(out)[:7]]
if __name__=='__main__': main()
