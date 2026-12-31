"""every part id and bolt name used in the guides must exist in the model"""
import sys,re,json; sys.path.insert(0,'/home/Derniera/Mazda/Model/cad'); import asm
D=asm.load(asm.MODS,raw=True); ID=set(); BN=set()
for q in D.values():
    for p in q['parts']: ID.add(p['id'])
    for b in q['bolts']: BN.add(b['n'] if isinstance(b,dict) else b.n)
print(len(ID),'parts',len(BN),'bolt names')
import glob
for f in ('procedures','app','kin','phone','still','materials'):
    s=open(f'/home/Derniera/Mazda/Model/viewer/src/{f}.js').read(); U=set(re.findall(r"'((?:eng|int|exh|fuel|cool|ac|ste|brk|clu|ele|vac|ign|tim|gbx|gear|frt|fr|rr|rear|sus|bod|shl|drv|ax|whl|bot|susp|front|body)\.[A-Za-z0-9_.]+)'",s))
    miss=[]
    for u in sorted(U):
        if u in ID or any(i.startswith(u+'.') or (u.endswith('.') and i.startswith(u)) for i in ID): continue
        miss.append(u)
    print(f,len(U),'missing',miss)
s=open('/home/Derniera/Mazda/Model/viewer/src/procedures.js').read()
i=s.find('bolts:'); print(s[i-200:i+300]) if i>0 else print('no bolts: key'); 
json.dump([sorted(ID),sorted(BN)],open('/tmp/claude-1000/s/059416708637/scratchpad/bay/idset.json','w'))
