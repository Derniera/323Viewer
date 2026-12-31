"""readings in composites -> photo coordinates;  G(name) returns a function (u,v)->(photo,(x,y));  L(comp,[(u,v)..]) -> (photo,[..]);  P(comp,(u,v),..) -> {photo:(x,y)}"""
import json; from curve import *; from fr import Sm, Se, pt
_c={}
def _t(c):
    if c not in _c: _c[c]=json.load(open(D+f'S/{c}.json'))
    return _c[c]
def one(c,u,v):
    for t in _t(c):
        if t['X']<=u<=t['X']+t['w'] and t['Y']<=v<=t['Y']+t['h']: return t['ph'],(t['x0']+(u-t['X'])/t['k'],t['y0']+(v-t['Y'])/t['k'])
    raise ValueError((c,u,v))
def L(c,p): q=[one(c,*a) for a in p]; assert len({a[0] for a in q})==1,(c,p,[a[0] for a in q]); return q[0][0],[a[1] for a in q]
def Pt(*a):
    o={}
    for i in range(0,len(a),2):
        for q in ([a[i+1]] if isinstance(a[i+1][0],(int,float)) else a[i+1]): ph,x=one(a[i],*q); o[ph]=x
    return o
def show(n,o): return pt(n,**o)
def line(nm,*a,**k):
    """line(name, comp,[..], comp,[..], n=)  -> 3D points in the car frame, prints and stores"""
    o={}
    for i in range(0,len(a),2): ph,q=L(a[i],a[i+1]); o[ph]=q
    P=rep(nm,o,Sm,**k); LN[nm]=dict(P=P.tolist(),obs={p:[list(map(float,x)) for x in q] for p,q in o.items()}); return P
LN={}
def save(f='lines.json'):
    try: old=json.load(open(D+f))
    except Exception: old={}
    old.update(LN); json.dump(old,open(D+f,'w'))
