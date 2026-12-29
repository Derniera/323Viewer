"""Joint solve: camera of the sedan photo (pose, focal length, distortion, crop offset) + engine pose + engine feature positions.
Body lines, strut rod ends and engine features all contribute."""
import os; os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import sys, numpy as np; from scipy.optimize import least_squares; import sedancam as S, engsed as E
def projS(c, P): return S.proj(c[:8], P) + [0, c[8]]
def body(c, jit=0.):
    r = []; 
    for n, s, q in S.OBS: Q = projS(c, S.LS[n, s]); r += [S.dseg(np.array(p) + (jit * RNG.normal(size=2) if jit else 0), Q) for p in q]
    return np.array(r)
TOPS = np.array([[-15.5, -552., 551], [-15.5, 552., 551]]); TPX = np.array([[268.3, 31.7], [1252.7, 55]])
def res(v, a=None, diff=None, det=False, drop=None, W=None):
    c = v[:9]; w = v[9:]; g = w[:4]; ang = g[3] if a is None else a; X = w[4:4 + E.K].reshape(-1, 3); b = body(c) / 3.5; b = b if W is None else b * W[:, None]; t = (projS(c, TOPS) - TPX) / 5.
    r = [b.ravel(), t.ravel(), [c[7] / .05, c[8] / CY, (c[6] - np.log(FP[0])) / FP[1]], ((X - E.X0) / E.SX).ravel()]; k = 4 + E.K; out = dict(body=np.round(np.median(np.hypot(*(b * 3.5).T)), 1), strut=np.round(np.hypot(*t.T) * 5, 1).tolist())
    for n in 'PRS':
        ix = [E.N.index(m) for m in E.O[n]]; o = np.array(list(E.O[n].values()), float)
        if n == 'S': m = projS(c, E.lean(X[ix], ang) + g[:3])
        else: q = w[k:k + 8]; k += 8; m = E.prj(q, X[ix], E.SZ[n]); r.append([(q[6] - np.log(E.F0[n])) / .25, q[7] / .05])
        e = m - o; e = e if drop is None or n != 'S' else e * drop[:, None]; out[n] = dict(zip(E.O[n], np.round(np.hypot(*e.T), 1).tolist())); r.append((e / E.SG[n]).ravel())
    if diff: D = E.lean(np.array([[-165., 299, -95]]), ang)[0] + g[:3]; r.append([D[0] / diff, (D[2] - 15) / (1.5 * diff)])
    return out if det else np.concatenate([np.ravel(x) for x in r])
def solve(v0, **k): return least_squares(res, v0, kwargs=k, loss='soft_l1', max_nfev=120)
def show(t, s, a=None): g = s.x[9:13]; ang = g[3] if a is None else a; D = E.lean(np.array([[-165., 299, -95]]), ang)[0] + g[:3]; print(f'{t:30s} lean {np.degrees(ang):5.1f} crank {np.round(g[:3]).tolist()} diff {np.round(D).tolist()} f {np.exp(s.x[6]):.0f} k1 {s.x[7]:.3f} cy {s.x[8]:.0f} cost {s.cost:.1f}')
CY = 25.; FP = [1225., .035]  # phone main camera, 26-28 mm equivalent: 1200-1290 px for a 1600 px wide frame
if __name__ == '__main__':
    S.FP[:] = FP; c0 = S.solve(); s0 = E.solve(c0); s = solve(np.r_[c0, 0., s0.x]); show('free', s); v = s.x; np.save(S.H + '/engsed2.npy', v)
    for n, q in res(v, det=True).items(): print('  ', n, q)
    X = v[13:13 + E.K].reshape(-1, 3); print('   features', {n: np.round(x).astype(int).tolist() for n, x in zip(E.N, X) if n not in ('p1', 'p2', 'p3', 'p4')})
    print('   camera S at', np.round(S.centre(v[:8])).tolist())
