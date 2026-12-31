"""parts in the engine frame for probing: from eprobe import G"""
import sys; sys.path.insert(0,'/home/Derniera/Mazda/Model/cad')
import asm, trim, numpy as np, layout as L
def load(mods,ids,raw=True):
    D=asm.load(mods,raw=raw); I=np.linalg.inv(L.ENGINE); G={}
    for q in D.values():
        for p in q['parts']:
            if p['id'] in ids: M=I@p['at']; G.setdefault(p['id'],[]).extend(trim._man(b[0],b[1]).transform(M[:3,:4]) for b in q['geo'][p['geo']])
    return {k:trim.m3.Manifold.batch_boolean(v,trim.m3.OpType.Add) for k,v in G.items()}
def ray(m,a,b): a,b=np.array(a,float),np.array(b,float); return [(a+(b-a)*h.distance).round(1).tolist() for h in m.ray_cast(tuple(a),tuple(b))]
