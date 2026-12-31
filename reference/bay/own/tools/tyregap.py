"""tyregap.py : smallest distance of the front tyres to everything fixed, for a grid of steering angles and bump travel"""
import sys, json, numpy as np, os; sys.path.insert(0,'/home/Derniera/Mazda/Model/cad'); os.chdir('/home/Derniera/Mazda/Model/cad'); import poses as Q; from concurrent.futures import ProcessPoolExecutor
def one(n):
    G=Q.mats(Q.J[n]); I=np.eye(4); o={}
    for s in ('L','R'):
        ty=[i for i,p in enumerate(Q.P) if p['id']==f'whl.tyre.F{s}'][0]; w=Q.at(ty,G); T=Q.solid(w,Q.P[ty]['t']); lo,hi=w.min(0)-12,w.max(0)+12; best=[]
        for i,p in enumerate(Q.P):
            if p['fx'] or np.abs(G.get(p['mot'],I)-I).max()>1e-6 or p['id'].startswith('whl.'): continue
            if (np.minimum(hi,Q.HI0[i])-np.maximum(lo,Q.LO0[i])<=0).any(): continue
            g=T.min_gap(Q.solid(p['w'],p['t']),12.); v=(T^Q.solid(p['w'],p['t'])).volume() if g<=0 else 0
            if g<12: best.append((round(g,1),round(v),p['id']))
        o[s]=sorted(best,key=lambda b:(b[0],-b[1]))[:4]
    return n,o
if __name__=='__main__':
    Q.J.update(json.load(open(sys.argv[1]))); Q.prep();
    import asm; D=asm.load(asm.MODS); C={}
    for q in D.values():  # weld nuts are not part of the position check: add them here
        for b in q['bolts']:
            if b['spec'].startswith('WD'):
                if b['spec'] not in C:
                    try: C[b['spec']]=Q.boltmesh(b['spec'])
                    except Exception as e: C[b['spec']]=None; print('no mesh',b['spec'],e)
                if C[b['spec']] is None: continue
                v,f=C[b['spec']]; Q.P.append(dict(id='~'+b['n']+' (weld nut)',mot=b['mot'] or 'body',w=v@b['at'][:3,:3].T+b['at'][:3,3],t=f,mat='bolt',fx=None))
    Q.LO0=np.array([p['w'].min(0) for p in Q.P]); Q.HI0=np.array([p['w'].max(0) for p in Q.P]); N=[n for n in Q.J if n!='rest']
    with ProcessPoolExecutor(7) as ex:
        for n,o in ex.map(one,N): print(n,' '.join(f"{s}:{o[s]}" for s in 'LR'))
