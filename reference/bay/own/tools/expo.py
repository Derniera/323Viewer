"""measured lines -> project data (reference/bay/own/lines.json): 3D points in the car frame, spacing about 12 mm"""
import json, numpy as np; from curve import *
D1=json.load(open(D+'lines.json')); D2=json.load(open(D+'lines2.json')); o={}
SKIP={'loom.lamp','ste.suction','lid ridge','flange front','flange outer','seal rear edge','panel rear edge L','panel front edge L','loom.fw'}
for n in sorted(set(D1)|set(D2)):
    if n in SKIP: continue
    v=D2.get(n) or D1[n]; P=np.array(v['P']); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; m=max(4,int(s[-1]/12)+1); Q=np.array([np.interp(np.linspace(0,s[-1],m),s,P[:,k]) for k in range(3)]).T
    for _ in range(3): Q[1:-1]=.25*Q[:-2]+.5*Q[1:-1]+.25*Q[2:]  # irons out reading noise of 1-2 mm
    o[n]=dict(P=np.round(Q,1).tolist(),photos=sorted(v['obs']),rms_px=round(float(np.mean([r[1] for r in v['res'].values()])),1) if 'res' in v else None)
json.dump(o,open('/home/Derniera/Mazda/Model/reference/bay/own/lines.json','w'),separators=(',',':')); print(len(o),{k:(len(v['P']),v['rms_px']) for k,v in o.items()})
