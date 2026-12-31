import numpy as np, sys; from geo import *
Z=np.load(D+'frames.npz'); Se=(1.,Z['Re'],Z['te']); Sb=(1.,Z['Rb'],Z['tb'])
DEL=2.4; YC=1.5; DZ=-25.   # pitch from battery, fender bolts, fender edge; centre plane; tower height against skin and wheels
_c,_s=np.cos(np.radians(DEL)),np.sin(np.radians(DEL)); Rp=np.array([[_c,0,_s],[0,1,0],[-_s,0,_c]]); P0=np.array([-14.8,0,541.])
Sm=(1.,Rp@Z['Rb'],Rp@(Z['tb']-P0)+P0+np.array([0,-YC,DZ]))   # model frame (skin and wheels)
def e2m(P): return app(Sm,inv(Se,P))
def m2e(P): return app(Se,inv(Sm,P))
def pt(n,**k):
    o=[(p,*v) for p,v in k.items()]; X,e=tri(o); print(f'{n:28s} car {app(Sm,X)[0].round(1)}  eng {app(Se,X)[0].round(1)}  px {e.round(1).tolist()}'); return app(Sm,X)[0]
if __name__=='__main__':
    from obs import O; import model as MD
    for k,v in O.items(): pt(k,**{o[0]:(o[1],o[2]) for o in v})
    R=Sm[1]@Se[1].T; o=e2m([0,0,0])[0]; print('engine origin',o.round(1),'model (168,-137,72)','lean',np.degrees(np.arctan2(R[0,2],R[2,2])).round(2),'roll',np.degrees(np.arctan2(R[2,1],R[1,1])).round(2),'yaw',np.degrees(np.arctan2(R[0,1],R[1,1])).round(2)); print('diff',e2m([-165,299,-95])[0].round(1))
