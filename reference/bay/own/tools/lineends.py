import sys; sys.path.insert(0,'/tmp/claude-1000/s/059416708637/scratchpad/bay'); from free import *; import json
R=json.load(open('rcar.json')); H={k:np.array(v['path'],float) for k,v in R.items()}; D={k:v['D'] for k,v in R.items()}
def cpd(p,K):  # distance of p to triangles K
    a,b,c=T[K,0].astype(float),T[K,1].astype(float),T[K,2].astype(float); best=np.full(len(K),9e9)
    n=np.cross(b-a,c-a); nn=np.linalg.norm(n,axis=1)+1e-12; n=n/nn[:,None]; d=((p-a)*n).sum(1); q=p-d[:,None]*n
    ins=np.ones(len(K),bool)
    for u,v in ((a,b),(b,c),(c,a)): ins&=(np.cross(v-u,q-u)*n).sum(1)>=-1e-6
    best[ins]=np.abs(d[ins])
    for u,v in ((a,b),(b,c),(c,a)):
        w=v-u; t=np.clip(((p-u)*w).sum(1)/((w*w).sum(1)+1e-12),0,1); best=np.minimum(best,np.linalg.norm(p-u-t[:,None]*w,axis=1))
    return best
own=lambda k:'ele.harness' if k.startswith('ele.harness') else k
bad=0
for k,p in sorted(H.items()):
    for e,(q,r) in enumerate(((p[0],p[1]),(p[-1],p[-2]))):
        if q[0]<-700: continue
        # other lines
        m=9e9; w=''
        for j,o in H.items():
            if j==k: continue
            a,b=o[:-1],o[1:]; v=b-a; t=np.clip(((q-a)*v).sum(1)/((v*v).sum(1)+1e-9),0,1); dd=np.linalg.norm(q-a-t[:,None]*v,axis=1).min()-D[j]/2
            if dd<m: m=dd; w=j
        s=np.array([N[i]!=own(k) for i in range(len(N))]); K=np.where((np.linalg.norm(mid-q,axis=1)<rad+25)&s[I])[0]; f=9e9; g=''
        if len(K): dd=cpd(q,K); i=int(np.argmin(dd)); f=float(dd[i]); g=N[I[K[i]]]
        lim=D[k]/2+1.5
        if m>1.5 and f>lim: bad+=1; print(f'{k:24s} end {e} D{D[k]} at {np.round(q).astype(int).tolist()}  next line {w} {m:.1f} mm, next part {g} {f:.1f} mm')
print('open',bad)
