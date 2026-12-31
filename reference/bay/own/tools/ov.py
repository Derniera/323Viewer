"""ov.py raw|cut idA idB ...: overlap volume and place between two parts (raw = before seats and holes)"""
import sys; sys.path.insert(0,'/home/Derniera/Mazda/Model/cad'); import asm, trim, numpy as np
raw=sys.argv[1]=='raw'; ids=sys.argv[2:]; D=asm.load(asm.MODS,raw=raw); P={}
for q in D.values():
    for p in q['parts']:
        if p['id'] in ids: P[p['id']]=[(trim._man(b[0],b[1]).transform(p['at'][:3,:4]),b[2]) for b in q['geo'][p['geo']]]
import itertools
for a,b in itertools.combinations(ids,2):
    for i,(x,m1) in enumerate(P.get(a,[])):
        for j,(y,m2) in enumerate(P.get(b,[])):
            z=x^y; v=z.volume()
            if v>1: bb=z.bounding_box(); print(a,i,m1,'x',b,j,m2,round(v),'mm3 at',[round((bb[k]+bb[k+3])/2) for k in range(3)],'size',[round(bb[k+3]-bb[k],1) for k in range(3)])
            else: print(a,i,m1,'x',b,j,m2,'gap',round(x.min_gap(y,60),2))
