"""proj(ph, P) model frame -> photo pixel;  comp(c, P) -> composite pixel(s)"""
from rl import *; import rl; from fr import C as CAM; import geo, numpy as np
def proj(ph,P):
    P=np.atleast_2d(P).astype(float); return geo.proj(CAM[ph],inv(Sm,P))[0]
def comp(c,P):
    o=[]
    for t in rl._t(c): o.append((t['ph'],[(round(float(t['X']+(a-t['x0'])*t['k'])),round(float(t['Y']+(b-t['y0'])*t['k']))) for a,b in proj(t['ph'],P)]))
    return o
