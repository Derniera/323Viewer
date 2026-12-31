"""rt.py id ...: requested points and stored path of routes, in the car frame"""
import sys, json, numpy as np; sys.path.insert(0,'/home/Derniera/Mazda/Model/cad')
import asm; D=asm.load(asm.MODS,raw=True); RQ={}; [RQ.update(q['routes']) for q in D.values()]; R=json.load(open('/home/Derniera/Mazda/Model/reference/routes.json'))
for i in sorted(RQ):
    if not any(i==x or (x.endswith('*') and i.startswith(x[:-1])) for x in sys.argv[1:]): continue
    r=RQ[i]; F=np.array(r['F']); f=lambda P: (np.array(P,float)@F[:3,:3].T+F[:3,3]).round(0).astype(int).tolist(); print(i,'D',r['D'],'a',r['a'],'b',r['b']); o=r.get('own') or [0]*len(r['pts'])
    print('  want',' '.join(('*' if k else '')+str(tuple(p)).replace(' ','') for p,k in zip(f(r['pts']),o))); st=R.get(i)
    if st: print('  path' if st['pts']==r['pts'] else '  OLD path',' '.join(str(tuple(p)).replace(' ','') for p in f(st['path'])))
