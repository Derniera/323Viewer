# pixel polylines of one photo -> 3D lines on the fitted skin
import pickle, sys, json; from view import *; from rays import ray; from lib import snap, smooth2, D
from fitc import cr
class Proj:
    def __init__(s, f='skin.pkl'): d = pickle.load(open(f, 'rb')); s.X, s.F = d['X'], d['F']; X, F = full(s.X, s.F); s.S = Scene(X, F)
    def __call__(s, j, P, kind='raw', side=None, step=6., r=5):
        Q = snap(j, P, kind, r=r) if kind != 'raw' else smooth2(P, step); O, Dd = zip(*[ray(j, *q) for q in Q]); O, Dd = np.array(O), np.array(Dd); t = s.S.trace(O, Dd); ok = t['primID'] >= 0; X = O[ok] + Dd[ok] * t['tfar'][ok][:, None]
        if len(X) == 0: return X
        # drop jumps to other surfaces
        d = np.linalg.norm(np.diff(X, axis=0), axis=1); k = np.r_[True, d < 60]; X = X[k]; X[:, 1] = np.abs(X[:, 1]); return X
F0, F1, F4, F4C = cr(0, 440, 780, 2.6), cr(1, 640, 820, 2.4), cr(4, 1160, 740, 2.6), cr(4, 460, 780, 2.)
A5, B3, A2 = cr(5, 90, 150, 1.25), cr(3, 720, 180, 1.4), cr(2, 60, 180, 1.45)
if __name__ == '__main__':
    P = Proj(); f = lambda a: np.round(a[::max(1, len(a) // 7)]).astype(int).tolist()
    for n, a in dict(rb5=A5((120, 1235), (200, 1255), (300, 1268), (450, 1278), (600, 1285), (750, 1290), (970, 1293)), rb3=B3((240, 1270), (330, 1300), (430, 1318), (560, 1312), (700, 1285), (850, 1240), (1000, 1180), (1150, 1110)), rb2=A2((300, 1150), (450, 1230), (600, 1290), (750, 1340), (900, 1370), (1050, 1385), (1200, 1375), (1390, 1320)),
        fs4=F4((290, 1005), (440, 975), (640, 942), (880, 892), (1000, 865), (1100, 835), (1150, 812)), fs0=F0((130, 705), (320, 752), (520, 800), (700, 828), (780, 835), (900, 835), (1050, 815), (1200, 775), (1330, 735), (1420, 705))).items(): print(n, f(P(*a)))
