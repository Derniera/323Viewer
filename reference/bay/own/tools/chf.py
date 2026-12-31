"""chamber frame: level in the car, engine scale.  ch(P_eng)"""
import numpy as np
a=np.radians(9.2); c,s_=np.cos(a),np.sin(a)
def ch(P): P=np.asarray(P,float); d=P-np.array([-270,0,265.]); return np.stack([-270+c*d[...,0]+s_*d[...,2],P[...,1],265-s_*d[...,0]+c*d[...,2]],-1)
def ce(P): P=np.asarray(P,float); d=P-np.array([-270,0,265.]); return np.stack([-270+c*d[...,0]-s_*d[...,2],P[...,1],265+s_*d[...,0]+c*d[...,2]],-1)
