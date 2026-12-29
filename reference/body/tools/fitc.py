# single curve fits with the solved cameras (parallel)
import os; os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import json, pickle, sys, time, numpy as np; from concurrent.futures import ProcessPoolExecutor
from lib import *; import net; from net import nearest
from scipy.interpolate import BSpline
NP = pickle.load(open(D + '/net.pkl', 'rb'))
def P(X, j, sd=1): return NP.P(np.asarray(X, float), j, sd)
def cr(j, x0, y0, s): return lambda *p: (j, np.array([(x0 + a / s, y0 + b / s) for a, b in p], float))
def per(K, n, k=3): t = np.arange(-k, K + k + 1) / K; x = np.arange(n) / n; B = BSpline.design_matrix(x, t, k).toarray(); B[:, :k] += B[:, K:K + k]; return B[:, :K]
def fit(name, K, init, obs, closed=False, cen=False, reg=.5, N=160, ends=.08, plane=None, it=40, reg2=.03):
    """obs [(side, kind, (img, rough polyline))]; plane=(axis fn weight) soft prior toward the initial shape"""
    init = np.asarray(init, float)
    if closed: init = np.vstack([init, init[:1]])
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(init, axis=0), axis=1))]; g = np.linspace(0, d[-1], K, endpoint=not closed); c = np.stack([np.interp(g, d, init[:, i]) for i in range(3)], 1); A = per(K, N) if closed else lib_bs(K, N); c00 = c.copy()
    O = [(j, sd, snap(j, q, kind) if kind != 'raw' else smooth2(q, 6.)) for sd, kind, (j, q) in obs]
    if not closed:  # same direction as the initial curve
        for i, (j, sd, Q) in enumerate(O):
            pr = P(A @ c, j, sd); a, b = nearest(Q[[0, -1]], pr); a = a + b
            if a[0] > a[1]: O[i] = (j, sd, Q[::-1])
    for i in range(it):
        H = np.zeros((3 * K, 3 * K)); gr = np.zeros(3 * K); rob = max(2.5, 40 * .8 ** i); G = A @ c; e = []
        def add(J, r, w=1.): 
            nonlocal H, gr; JW = J.T * w; H += JW @ J; gr += JW @ r
        for j, sd, Q in O:
            q = Q[::max(1, len(Q) // 50)]; pr = P(G, j, sd)
            if cen: G2 = np.vstack([(G * [1, -1, 1])[:0:-1], G]); A2 = np.vstack([A[:0:-1], A]); sg = np.r_[-np.ones(N - 1), np.ones(N)]; cl = P(G2, j, sd)
            else: A2 = A; sg = np.ones(N); cl = np.vstack([pr, pr[:1]]) if closed else pr
            I, T = nearest(q, cl); I2 = (I + 1) % len(A2); W = A2[I] * (1 - T)[:, None] + A2[I2] * T[:, None]; Sg = np.ones((len(q), 3)); Sg[:, 1] = np.where(T < .5, sg[I], sg[I2]); t = cl[I + 1] - cl[I]; t /= np.hypot(*t.T)[:, None] + 1e-9; end = np.zeros(len(q), bool) if closed else ((I == 0) & (T <= 0)) | ((I == len(cl) - 2) & (T >= 1)); nn = np.c_[-t[:, 1], t[:, 0]]
            X = (W @ c) * Sg; p0, JX, _, _ = NP.jac(X, j, sd); JX = JX * Sg[:, None, :]; r = ((p0 - q) * nn).sum(1); jx = np.einsum('ij,ijk->ik', nn, JX); J = (W[:, :, None] * jx[:, None, :]).reshape(len(q), -1); add(J, r, 14. / len(q) / (1 + (r / rob) ** 2)); e.append(float(np.sqrt(np.mean(r ** 2))))
            if end.any(): rt = ((p0 - q) * t).sum(1)[end]; jt = np.einsum('ij,ijk->ik', t, JX)[end]; add((W[end][:, :, None] * jt[:, None, :]).reshape(end.sum(), -1), rt, 6. / len(q) / (1 + (rt / (4 * rob)) ** 2))
            if ends and not closed:
                for k0, q2 in zip((0, N - 1), Q[[0, -1]]):
                    if cen and k0 == 0: continue
                    p1, J1, _, _ = NP.jac(G[[k0]], j, sd); tt = pr[1] - pr[0] if k0 == 0 else pr[-1] - pr[-2]; tt = tt / (np.hypot(*tt) + 1e-9); rr = float(tt @ (p1[0] - q2))
                    if abs(rr) < 25: add((A[k0][:, None] * (tt @ J1[0])[None]).ravel()[None] * ends, np.array([rr * ends]))
        if closed: M = np.eye(K); M = (np.roll(M, -2, 0) - 3 * np.roll(M, -1, 0) + 3 * M - np.roll(M, 1, 0)) * reg * .1
        else: M = np.diff(np.eye(K), 3, axis=0) * reg * .1
        J = np.kron(M, np.eye(3)); add(J, J @ c.ravel())
        if not closed: J = np.kron(np.diff(np.eye(K), 2, axis=0) * reg2, np.eye(3)); add(J, J @ c.ravel())
        if cen: J = np.zeros((3, 3 * K)); J[0, 1] = 5; J[1, 0], J[1, 3] = -2, 2; J[2, 2], J[2, 5] = -2, 2; add(J, J @ c.ravel())
        if plane is not None: J = np.eye(3 * K) * np.tile(np.asarray(plane, float), K); add(J, J @ (c - c00).ravel())
        dx = -np.linalg.solve(H + np.eye(3 * K) * 1e-6 * np.trace(H), gr).reshape(K, 3); m = np.abs(dx).max(); c = c + dx * min(1, 120 / m)
        if m < .02 and i > 20: break
    X = A @ c; return name, X, e, [(j, sd) for j, sd, _ in O], [(j, q) for (sd, k, (j, q)) in obs], [(j, q) for j, sd, q in O]
def lib_bs(K, n): from lib import bs; return bs(K, n)
def _run(a): return fit(a[0], *a[1], **a[2])
def run(C, names=None, show=True):
    t = time.time(); L = [(n, *C[n]) for n in (names or C)]
    with ProcessPoolExecutor(6) as ex: R = list(ex.map(_run, L))
    try: old = json.load(open(D + '/curves.json'))
    except Exception: old = {}
    lay = {j: [] for j in range(6)}
    for n, X, e, o, rough, sn in R:
        old[n] = X.tolist()
        if show: print(f'{n:12s}', ' '.join(f'{j}{"L" if sd > 0 else "R"}:{a:.1f}' for (j, sd), a in zip(o, e)), np.round(X[0]).astype(int).tolist(), np.round(X[len(X) // 2]).astype(int).tolist(), np.round(X[-1]).astype(int).tolist())
        for j, q in sn: lay[j].append((q, (0, 255, 0)))
        cl = C[n][1].get('closed')
        for j, sd in set(o): lay[j].append((P(np.vstack([X, X[:1]]) if cl else X, j, sd), (255, 0, 0)))
    json.dump(old, open(D + '/curves.json', 'w')); print(round(time.time() - t, 1), 's'); return lay
