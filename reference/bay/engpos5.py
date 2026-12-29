# body cameras of 0017 + 0023 from sheet references (struts, fender flange holes) and shared bolts; then the engine in 0023; then a joint check with 0011
import os; os.environ['OPENBLAS_NUM_THREADS'] = '1'
import sys, numpy as np; from scipy.optimize import least_squares; from scipy.spatial.transform import Rotation as Ro
from engpos4 import proj, cam, lean, COV, OBS, SZ, E0
#        0017 right, 0017 left, 0023 right, 0023 left, start xyz, prior sigma
P = dict(A=((406, 686), (1126, 697), (284.3, 472.3), (725.5, 460.8), (690, 300, 385), (80, 80, 25)), B=((636, 693), (901.6, 697), (426.8, 472), (590, 468.4), (700, 115, 385), (80, 40, 25)), C=((280.5, 590.3), (1247.5, 606.9), (195.1, 421), (790.5, 404.7), (570, 430, 400), (80, 80, 25)), D=((159, 538.2), (1363.4, 558.4), (113.5, 391.2), None, (520, 560, 405), (80, 80, 25)),
         E=((96.9, 502.6), (1421, 524.2), (70.4, 372.9), None, (490, 647, 415), (60, 3, 12)), G=((346.5, 708.8), (1180.4, 720.6), (243, 491), (759, 472.3), (700, 370, 370), (80, 80, 40)), H=((238.4, 579.4), (1288.8, 594.6), (169.2, 413.7), (811.2, 400.1), (550, 470, 400), (80, 80, 25)), I=((192.8, 538.6), (1331.6, 555.6), (133.2, 390.1), (841.7, 376), (510, 520, 405), (80, 80, 25)), R=((264, 93), (1272, 124.8), None, None, (-230, 703, 605), (60, 12, 12)), M=((188, 235), (1340, 264), None, None, (100, 675, 520), (80, 20, 40)), S=((326, 161), (1210.4, 184.8), (200, 184), (729, 181.6), (-14.8, 552.7, 543), (5, 1.5, 6)))
N = list(P); X0 = np.array([P[n][4] for n in N], float); SG = np.array([P[n][5] for n in N], float); K = X0.size; F0 = [1250., 800.]
def res(v, full=False, jit=None):
    X = v[:K].reshape(-1, 3); r = [((X - X0) / SG).ravel()]; out = {}; m = 0; e, q = X[N.index('E')], X[N.index('R')]; r.append([(np.linalg.norm(e - q) - 743.5) / 12])
    for k in (0, 1):
        c = v[K + 7 * k:K + 7 * k + 7]
        for i, n in enumerate(N):
            for s in (0, 1):
                o = P[n][2 * k + s]
                if o is None: continue
                d = proj(c, (X[i] * [1, 1 if s else -1, 1])[None], SZ[k])[0] - o - (jit[m] if jit is not None else 0); m += 1; r.append(d / (2.5 if k == 0 else 1.6)); out[(n, k, 'RL'[s])] = float(np.hypot(*d))
        r.append([(c[6] - np.log(F0[k])) / .25])
    return out if full else np.concatenate([np.ravel(x) for x in r])
def solve(jit=None, v0=None):
    best = None
    for e1, e2 in (((35, 30), (45, 40)) if v0 is None else ((0, 0),)):
        v = np.r_[X0.ravel(), cam(e1, 1600, F0[0]), cam(e2, 1600, F0[1])] if v0 is None else v0; s = least_squares(res, v, kwargs=dict(jit=jit), loss='soft_l1', max_nfev=80); best = s if best is None or s.cost < best.cost else best
    return best.x, best.cost
q = np.array(list(COV.values()), float); ob = np.array([OBS['0023'][n] for n in COV])
def engine(c, free=True, jit=0, diffp=None):
    def g(w):
        a = w[3] if free else 0; r = [((proj(c, lean(q, a) + E0 + w[:3], SZ[1]) - ob - jit) / 1.5).ravel(), [w[1] / 25, w[3] / .5]]
        if diffp: D = lean(np.array([[-165., 299, -95]]), a)[0] + E0 + w[:3]; r.append([(D[0] + 8) / diffp[0], (D[2] - 10) / diffp[1]])
        return np.concatenate(r)
    t = min((least_squares(g, [0, 0, 0, a], loss='soft_l1') for a in (0, .2)), key=lambda t: t.cost); return t.x, t.cost
def show(t, w, c, free): D = lean(np.array([[-165., 299, -95]]), w[3] * free)[0] + E0 + w[:3]; print(f'   {t:34s} crank {np.round(E0 + w[:3]).tolist()} lean {np.degrees(w[3] * free):5.1f} diff {np.round(D).tolist()} cost {c:.1f}')
if __name__ == '__main__':
    v, cost = solve(); o = res(v, True); print('body solve cost', round(cost, 1), 'median px', round(float(np.median(list(o.values()))), 1), 'worst', sorted(((round(b, 1), a) for a, b in o.items()), reverse=True)[:5]); print({n: np.round(p).astype(int).tolist() for n, p in zip(N, v[:K].reshape(-1, 3))})
    for k in (0, 1): c = v[K + 7 * k:K + 7 * k + 7]; print('   camera', k, 'f', round(float(np.exp(c[6]))), np.round(-Ro.from_rotvec(c[:3]).inv().apply(c[3:6])).tolist())
    c = v[K + 7:K + 14]; show('free', *engine(c), True); show('upright', *engine(c, False), False); show('with drive shaft limits', *engine(c, True, 0, (20, 30)), True); show('upright, with drive shaft limits', *engine(c, False, 0, (20, 30)), False)
    rng = np.random.default_rng(0); W = []
    for _ in range(8): u, _c = solve(rng.normal(0, 2., (60, 2)), v); W.append(engine(u[K + 7:K + 14], True, rng.normal(0, 1.2, ob.shape), (20, 30))[0])
    W = np.array(W); print('   noise: crank spread', np.round(W[:, :3].std(0), 1).tolist(), 'lean', np.round(np.degrees(W[:, 3]), 1).tolist()); np.save('bodycams.npy', v)
