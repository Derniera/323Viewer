"""fair skin through the measured body lines (half car).  mesh in an unrolled plane, thin-plate energy in 3D"""
import json, sys, time, numpy as np, scipy.sparse as sp, scipy.sparse.linalg as sl
from scipy.spatial import Delaunay, cKDTree
from scipy.interpolate import LinearNDInterpolator
from numba import njit
XF, XR, YC, RC = 330., -3010., 420., 300.
class Net:
    def __init__(s, f):
        N = json.load(open(f)); s.L = {n: dict(p=np.array(v['p'], float), gap=v['gap'], crease=v['crease'], w=v['w']) for n, v in N.items()}
        P = [s.L['hood_front']['p'], s.L['hood_gap']['p'], s.L['belt']['p'], s.L['tg_side']['p'][s.L['tg_side']['p'][:, 2] > 662], s.L['lip']['p'][::-1]]; P = np.vstack(P); w, _, _ = s.per(P[:, :2]); o = np.argsort(w); w, z = w[o], P[o, 2]; k = np.r_[True, np.diff(w) > .5]; s.wz = w[k], z[k] - 4.
    def per(s, q):
        x, y = q[:, 0], np.abs(q[:, 1]); cx = np.clip(x, XR, XF); cy = np.minimum(y, YC); ox, oy = x - cx, y - cy; r = np.hypot(ox, oy); n = np.c_[ox, oy] / np.maximum(r, 1e-9)[:, None]; n[r < 1e-9] = 0; phi = np.arctan2(oy, np.abs(ox)); C = np.pi / 2 * RC
        front = x > XF; rear = x < XR; W = np.where(front, np.where(y < YC, y, YC + phi * RC), np.where(rear, np.where(y < YC, YC + C + (XF - XR) + C + (YC - y), YC + C + (XF - XR) + (np.pi / 2 - phi) * RC), YC + C + (XF - x))); return W, n, r
    def plane(s, X):
        X = np.asarray(X, float); w, n, r = s.per(X[:, :2]); zr = np.interp(w, *s.wz); d = np.where(r > 1e-9, np.maximum(0, zr - X[:, 2]), 0); return X[:, :2] + d[:, None] * n
def rs(P, h):
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]; n = max(2, int(round(d[-1] / h)) + 1); u = np.linspace(0, d[-1], n); return np.stack([np.interp(u, d, P[:, i]) for i in range(P.shape[1])], 1)
@njit(cache=True)
def inpoly(q, P):
    o = np.zeros(len(q), np.bool_); n = len(P)
    for i in range(len(q)):
        x, y = q[i]; c = False; j = n - 1
        for k in range(n):
            if (P[k, 1] > y) != (P[j, 1] > y) and x < (P[j, 0] - P[k, 0]) * (y - P[k, 1]) / (P[j, 1] - P[k, 1]) + P[k, 0]: c = not c
            j = k
        o[i] = c
    return o
@njit(cache=True)
def poisson(X, order, r, cell, fixed):
    """greedy 3D dart throwing; first `fixed` points always stay"""
    lo = np.array([X[:, 0].min(), X[:, 1].min(), X[:, 2].min()]); d = np.empty(3, np.int64)
    for a in range(3): d[a] = int((X[:, a].max() - lo[a]) / cell) + 3
    head = np.full(d[0] * d[1] * d[2], -1, np.int64); nxt = np.full(len(X), -1, np.int64); keep = np.zeros(len(X), np.bool_)
    for t in range(len(order)):
        i = order[t]; a, b, c = int((X[i, 0] - lo[0]) / cell) + 1, int((X[i, 1] - lo[1]) / cell) + 1, int((X[i, 2] - lo[2]) / cell) + 1; ok = True
        if i >= fixed:
            for p in range(a - 1, a + 2):
                for q in range(b - 1, b + 2):
                    for s in range(c - 1, c + 2):
                        k = head[(p * d[1] + q) * d[2] + s]
                        while k >= 0 and ok:
                            if (X[k, 0] - X[i, 0]) ** 2 + (X[k, 1] - X[i, 1]) ** 2 + (X[k, 2] - X[i, 2]) ** 2 < (r * r if k >= fixed else r * r * .8): ok = False
                            k = nxt[k]
        if ok: keep[i] = True; g = (a * d[1] + b) * d[2] + c; nxt[i] = head[g]; head[g] = i
    return keep
def cotan(X, F):
    I, J, V = [], [], []; n = len(X); A = np.zeros(n)
    for k in range(3):
        i, j, o = F[:, (k + 1) % 3], F[:, (k + 2) % 3], F[:, k]; u, v = X[i] - X[o], X[j] - X[o]; cr = np.linalg.norm(np.cross(u, v), axis=1) if X.shape[1] == 3 else np.abs(u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]); cr = np.maximum(cr, 1e-6); c = np.clip((u * v).sum(1) / cr, -.5, 12) / 2; I += [i, j]; J += [j, i]; V += [c, c]; np.add.at(A, o, cr / 6)
    W = sp.coo_matrix((np.concatenate(V), (np.concatenate(I), np.concatenate(J))), (n, n)).tocsr(); return sp.diags(np.asarray(W.sum(1)).ravel()) - W, A
@njit(cache=True)
def flips(X, F, locked, it=6):
    """edge flips towards 3D Delaunay; locked: sorted array of protected edge keys"""
    n = len(X); m = len(F); tot = 0
    for _ in range(it):
        keys = np.empty(3 * m, np.int64)
        for t in range(m):
            for k in range(3): a, b = F[t, k], F[t, (k + 1) % 3]; keys[t * 3 + k] = (a * n + b) if a < b else (b * n + a)
        o = np.argsort(keys); used = np.zeros(m, np.bool_); c = 0
        for q in range(3 * m - 1):
            i, j = o[q], o[q + 1]
            if keys[i] != keys[j]: continue
            s = np.searchsorted(locked, keys[i])
            if s < len(locked) and locked[s] == keys[i]: continue
            t1, k1, t2, k2 = i // 3, i % 3, j // 3, j % 3
            if used[t1] or used[t2]: continue
            a, b, p = F[t1, k1], F[t1, (k1 + 1) % 3], F[t1, (k1 + 2) % 3]; r = F[t2, (k2 + 2) % 3]
            u, v = X[a] - X[p], X[b] - X[p]; w, z = X[a] - X[r], X[b] - X[r]; c1 = (u * v).sum() / np.sqrt((u * u).sum() * (v * v).sum()); c2 = (w * z).sum() / np.sqrt((w * w).sum() * (z * z).sum())
            if np.arccos(max(-1., min(1., c1))) + np.arccos(max(-1., min(1., c2))) > np.pi + 1e-3:
                n1, n2 = np.cross(X[r] - X[p], X[b] - X[p]), np.cross(X[a] - X[p], X[r] - X[p]); n0 = np.cross(X[b] - X[a], X[p] - X[a])
                if (n1 * n0).sum() <= 0 or (n2 * n0).sum() <= 0: continue
                F[t1] = np.array([p, r, b]); F[t2] = np.array([p, a, r]); used[t1] = used[t2] = True; c += 1
        tot += c
        if c == 0: break
    return tot
class Skin:
    def __init__(s, f, h=14., lam=1.):
        s.N = Net(f); s.h = h; s.lam = lam; L = s.N.L; g = lambda n: L[n]['p']; s.t0 = time.time()
        s.bd = [('bump_bot', 1), ('arch_f', 1), ('sill_bot', 1), ('arch_r', 1), ('rbump_bot', -1)]; s.emb = [n for n, v in L.items() if v['w'] > 0 and n not in dict(s.bd)]; 
    def lines(s, h):
        L = s.N.L; P, own, loops, ED = [], [], [], []; b = 0; bnd = []
        for n, d in s.bd: p = rs(L[n]['p'], h)[::d]; P.append(p); own += [n] * len(p); ED.append(np.c_[np.arange(b, b + len(p) - 1), np.arange(b + 1, b + len(p))]); bnd.append(p); b += len(p)
        for n in s.emb: p = rs(L[n]['p'], h); P.append(p); own += [n] * len(p); ED.append(np.c_[np.arange(b, b + len(p) - 1), np.arange(b + 1, b + len(p))]); b += len(p)
        P = np.vstack(P); own = np.array(own); ED = np.vstack(ED); t = cKDTree(P); idx = np.arange(len(P))  # weld junctions
        for i, j in t.query_pairs(h * .55): a, c = max(idx[i], idx[j]), min(idx[i], idx[j]); idx[idx == a] = c
        u, inv = np.unique(idx, return_inverse=True); Q = np.array([P[idx == k].mean(0) if (idx == k).sum() > 1 else P[k] for k in u]); mem = [set(own[idx == k]) for k in u]; ED = inv[ED]; ED = ED[ED[:, 0] != ED[:, 1]]; return Q, mem, ED, np.vstack(bnd)
    def tri(s, q, poly):
        T = Delaunay(q).simplices; c = q[T].mean(1); a = q[T]; ar = np.abs((a[:, 1, 0] - a[:, 0, 0]) * (a[:, 2, 1] - a[:, 0, 1]) - (a[:, 2, 0] - a[:, 0, 0]) * (a[:, 1, 1] - a[:, 0, 1])); T = T[inpoly(c, poly) & (ar > 1e-3)]; a = q[T]; sg = (a[:, 1, 0] - a[:, 0, 0]) * (a[:, 2, 1] - a[:, 0, 1]) - (a[:, 2, 0] - a[:, 0, 0]) * (a[:, 1, 1] - a[:, 0, 1]); T[sg < 0] = T[sg < 0][:, ::-1]; return T
    def poly(s, b): q = s.N.plane(b); return np.vstack([q, [[q[-1, 0], -.01], [q[0, 0], -.01]]])
    def centre(s, h): q = s.N.plane(np.array([[769, 0, -56], [-3512, 0, 36.]])); return np.linspace(q[0, 0], q[1, 0], int((q[0, 0] - q[1, 0]) / h) + 1)
    def solve(s, X, F, mem, metric, wc, ctr, ex=None, lam=None):
        """X: start positions with constraint values for line vertices (first len(mem)); ctr: centre line mask"""
        n = len(X); m = len(mem); C, A = cotan(metric, F); cr = np.zeros(n); bdn = {k for k, _ in s.bd}; 
        for i, z in enumerate(mem): cr[i] = max(s.N.L[k]['crease'] for k in z); w_ = max(s.N.L[k]['w'] for k in z); wc[i] = w_
        B = np.zeros(n, bool); e = np.sort(np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1); u, c = np.unique(e, axis=0, return_counts=True); be = u[c == 1]; be = be[~(ctr[be[:, 0]] & ctr[be[:, 1]])]; B[be] = True; keep = np.where(B, 0., 1.) * (1 - cr) ** 2
        O = np.empty_like(X); q = 1 / np.maximum(A, 1e-3)
        for ax in ([0, 2], [1]):
            k = keep.copy(); fix = np.zeros(n)
            if ax == [1]: k[ctr] = 0; fix[ctr] = 1e4
            K = C.T @ sp.diags(k * q) @ C; w = np.zeros(n); w[:m] = wc[:m] * (lam or s.lam); T_ = X * w[:, None]
            if ex is not None: i_, t_, u_ = ex; np.add.at(w, i_, u_); np.add.at(T_, i_, t_ * u_[:, None])
            M = (K + sp.diags(w + fix + 1e-9)).tocsc(); lu = sl.splu(M, permc_spec='MMD_AT_PLUS_A', diag_pivot_thresh=0., options=dict(SymmetricMode=True)); 
            for a in ax: r = T_[:, a]; r = r * (1 if a != 1 else (~ctr)); O[:, a] = lu.solve(r)
        return O
    def solve3(s, X, F, metric, ctr, dat, wave=300., wbi=1500., it_h=26.):
        """minimum curvature-variation skin.  dat = (index, target, weight[, direction]) : soft data; creases from s.cr (per vertex)"""
        n = len(X); C, A = cotan(metric, F); cr = s.cr; e = np.sort(np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1); u, c = np.unique(e, axis=0, return_counts=True); be = u[c == 1]; be = be[~(ctr[be[:, 0]] & ctr[be[:, 1]])]; B = np.zeros(n, bool); B[be] = True
        keep = np.where(B, 0., 1.) * (1 - cr) ** 2; k = 2 * np.pi / wave; beta = (1. / it_h) / (16 / 3 * k ** 5); alpha = 4 / 3 * (2 * np.pi / wbi) ** 2 * beta; q = 1 / np.maximum(A, 1e-3); O = np.empty_like(X); i_, t_, u_ = dat[:3]; w = np.zeros(n); np.add.at(w, i_, u_); T = np.zeros_like(X); np.add.at(T, i_, t_ * u_[:, None])
        for ax in ([0, 2], [1]):
            H = sp.diags(q) @ C; kb = keep.copy()
            if ax == [1]: H = sp.diags((~ctr) * 1.) @ H; kb[ctr] = 0
            cc = -C.tocoo(); m = cc.row < cc.col; I, J, V = cc.row[m], cc.col[m], np.clip(cc.data[m], 0, None) * keep[cc.row[m]] * keep[cc.col[m]]; E = sp.coo_matrix((np.r_[np.sqrt(V), -np.sqrt(V)], (np.r_[np.arange(len(I)), np.arange(len(I))], np.r_[I, J])), (len(I), n)).tocsr(); G = E @ H
            K = beta * (G.T @ G) + alpha * (H.T @ sp.diags(kb * A) @ H) + 1e-3 * alpha * (H.T @ sp.diags(A) @ H); fix = np.zeros(n)
            if ax == [1]: fix[ctr] = 1e3
            M = (K + sp.diags(w + fix + 1e-7)).tocsc(); lu = sl.splu(M, permc_spec='MMD_AT_PLUS_A', diag_pivot_thresh=0., options=dict(SymmetricMode=True))
            for a in ax: r = T[:, a] + 1e-7 * X[:, a]; r = r * (1 if a != 1 else (~ctr)); O[:, a] = lu.solve(r)
        return O
    def coarse(s):
        h = 32.; Q, mem, ED, b = s.lines(h); q = s.N.plane(Q); po = s.poly(b); g = 52.; x, y = np.meshgrid(np.arange(po[:, 0].min(), po[:, 0].max(), g), np.arange(0, po[:, 1].max(), g * .87)); x[1::2] += g / 2; G = np.c_[x.ravel(), y.ravel()]; G = G[(G[:, 1] > g * .5) & inpoly(G, po)]; G = G[cKDTree(q).query(G)[0] > g * .55]
        cx = s.centre(g); c = np.c_[cx, cx * 0]; c = c[cKDTree(q).query(c)[0] > g * .4]; P = np.vstack([q, c, G]); F = s.tri(P, po); n = len(P); X = np.zeros((n, 3)); X[:len(Q)] = Q; ctr = P[:, 1] < 1e-6; wc = np.zeros(n); X = s.solve(X, F, mem, P, wc, ctr); s.X, s.F, s.q = X, F, P; print('coarse', n, len(F), round(time.time() - s.t0, 1), 's')
    def fine(s, k):
        h = s.h; Q, mem, ED, b = s.lines(h); q = s.N.plane(Q); po = s.poly(b); f = LinearNDInterpolator(s.q, s.X); rng = np.random.default_rng(3)
        g = 5.; x, y = np.meshgrid(np.arange(po[:, 0].min(), po[:, 0].max(), g), np.arange(g, po[:, 1].max(), g)); G = np.c_[x.ravel(), y.ravel()] + rng.uniform(-1.5, 1.5, (x.size, 2)); G = G[inpoly(G, po)]; cx = s.centre(1.); c = np.c_[cx, cx * 0]
        Xc = f(c); d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(np.nan_to_num(Xc), axis=0), axis=1))]; cc = np.interp(np.arange(0, d[-1], h), d, cx); c = np.c_[cc, cc * 0]; kc = cKDTree(q).query(c)[0] > h * .5; c = c[kc]; P = np.vstack([q, c, G]); X = f(P); X[:len(Q)] = Q; ok = ~np.isnan(X[:, 0]); ok[:len(Q)] = True; P, X = P[ok], X[ok]; nf = len(Q) + int(ok[len(Q):len(Q) + len(c)].sum())
        o = np.r_[np.arange(nf), nf + rng.permutation(len(P) - nf)]; keep = poisson(X, o, h * .82, h, nf); P, X = P[keep], X[keep]; F = s.tri(P, po)
        for _ in range(4):  # relax free points in the plane, weights by 3D length
            e = np.unique(np.sort(np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1), axis=0); l = np.linalg.norm(X[e[:, 0]] - X[e[:, 1]], axis=1); S = np.zeros_like(P); W = np.zeros(len(P))
            for a, c_ in ((0, 1), (1, 0)): np.add.at(S, e[:, a], P[e[:, c_]] * l[:, None]); np.add.at(W, e[:, a], l)
            M = S / np.maximum(W, 1e-9)[:, None]; P[nf:] += .7 * (M[nf:] - P[nf:]); X[nf:] = f(P[nf:]); bad = np.isnan(X[:, 0]); X[bad] = 0; F = s.tri(P, po)
        lk = np.sort(np.where(ED[:, 0] < ED[:, 1], ED[:, 0] * len(X) + ED[:, 1], ED[:, 1] * len(X) + ED[:, 0])); F = F.astype(np.int64); fl = flips(X, F, lk); ctr = P[:, 1] < 1e-6; wc = np.zeros(len(P)); X[:len(Q)] = Q; Y = X.copy()
        for _ in range(2 if k < 2 else 4): Z = X.copy(); Z[:len(Q)] = Q; X = s.solve(Z, F, mem, X, wc, ctr); flips(X, F, lk)
        s.X, s.F, s.q, s.mem, s.ED, s.nq, s.ctr = X, F, P, mem, ED, len(Q), ctr; r = np.linalg.norm(X[:len(Q)] - Q, axis=1); w = np.array([max(s.N.L[k_]['w'] for k_ in z) for z in mem]); print('fine', k, len(P), len(F), 'flips', fl, 'line residual mm: median', round(float(np.median(r[w > .5])), 2), 'p95', round(float(np.percentile(r[w > .5], 95)), 1), 'max', round(float(r[w > .5].max()), 1), sorted(mem[int((r * (w > .5)).argmax())]), round(time.time() - s.t0, 1), 's'); s.res = r
def vnorm(X, F):
    n = np.cross(X[F[:, 1]] - X[F[:, 0]], X[F[:, 2]] - X[F[:, 0]]); N = np.zeros_like(X); [np.add.at(N, F[:, k], n) for k in range(3)]; return N / np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-9)
def sil_targets(X, F, SIL, NP, gate=90., w=1.):
    """outline constraints: the outermost rim point of the mesh in each photo is moved onto the traced outline"""
    from scipy.spatial.transform import Rotation as Ro
    n = len(X); Y = np.vstack([X, X * [1, -1, 1]]); N = vnorm(X, F); M = np.vstack([N, N * [1, -1, 1]]); I, T, U, E = [], [], [], []
    for j in {q[0] for q in SIL}:
        c = NP.cam[j]; R = Ro.from_rotvec(c['c'][:3]).as_matrix(); C = -R.T @ c['c'][3:] * 1000; uv = NP.P(Y, j, 1); v = C - Y; dep = (Y - C) @ R[2]; v /= np.linalg.norm(v, axis=1)[:, None]; rim = np.where(np.abs((M * v).sum(1)) < .45)[0]; t = cKDTree(uv[rim]); cen = NP.P(np.array([[-1400., 0, 300]]), j, 1)[0]
        for jj, Q in SIL:
            if jj != j: continue
            Q = np.asarray(Q); tg = np.gradient(Q, axis=0); tg /= np.hypot(*tg.T)[:, None]; m = np.c_[-tg[:, 1], tg[:, 0]]; m *= np.sign(((Q - cen) * m).sum(1))[:, None]
            for p, a, b in zip(Q, tg, m):
                k = rim[t.query_ball_point(p, gate)]
                if not len(k): continue
                d = uv[k] - p; k = k[np.abs(d @ a) < 9]
                if not len(k): continue
                o = (uv[k] - p) @ b; i = k[o.argmax()]; e = -o.max(); m3 = R.T @ np.r_[b, 0]; dl = m3 * e * dep[i] / c['f']; tgt = Y[i] + dl
                if i >= n: tgt = tgt * [1, -1, 1]
                I.append(i % n); T.append(tgt); U.append(w / (1 + (e / 25) ** 2) if abs(e) > 25 else w); E.append(e)
    return np.array(I), np.array(T), np.array(U), np.array(E)
@njit(cache=True)
def _cp(P, V, K):
    n = len(P); Q = np.zeros((n, 3)); D = np.full(n, 1e18); T = np.zeros(n, np.int64)
    for i in range(n):
        p = P[i]
        for t in K[i]:
            a, b, c = V[t, 0], V[t, 1], V[t, 2]; ab, ac, ap = b - a, c - a, p - a; d1, d2 = (ab * ap).sum(), (ac * ap).sum()
            if d1 <= 0 and d2 <= 0: q = a
            else:
                bp = p - b; d3, d4 = (ab * bp).sum(), (ac * bp).sum(); cp = p - c; d5, d6 = (ab * cp).sum(), (ac * cp).sum(); vc = d1 * d4 - d3 * d2; vb = d5 * d2 - d1 * d6; va = d3 * d6 - d5 * d4
                if d3 >= 0 and d4 <= d3: q = b
                elif vc <= 0 and d1 >= 0 and d3 <= 0: q = a + ab * (d1 / (d1 - d3))
                elif d6 >= 0 and d5 <= d6: q = c
                elif vb <= 0 and d2 >= 0 and d6 <= 0: q = a + ac * (d2 / (d2 - d6))
                elif va <= 0 and d4 - d3 >= 0 and d5 - d6 >= 0: q = b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)))
                else: s = 1 / (va + vb + vc); q = a + ab * (vb * s) + ac * (vc * s)
            d = ((p - q) ** 2).sum()
            if d < D[i]: D[i] = d; Q[i] = q; T[i] = t
    return Q, np.sqrt(D), T
def closest(P, X, F, k=16): V = X[F]; return _cp(np.asarray(P, float), V, cKDTree(V.mean(1)).query(P, k=k)[1])
def fit(net, SIL, NP, h1=26., wave=300., wsil=.5, it=7, W=None, log=True, wbi=1500., wp=.05):
    S = Skin(net, h=h1, lam=1.); L = S.N.L
    for n, v in (W or {}).items(): L[n]['w'] = v
    S.emb = [n for n in S.emb if L[n]['w'] > 0]; S.coarse(); S.fine(0); X, F = S.X, S.F; Qt = S.lines(h1)[0].copy(); m = S.nq; S.cr = np.zeros(len(X)); wl = np.zeros(m)
    for i, z in enumerate(S.mem): S.cr[i] = max(L[k]['crease'] for k in z); wl[i] = max(L[k]['w'] for k in z)
    from patch import Patch, PATCH; PT = []
    for n in PATCH:
        p = Patch(L, S.N.plane, n); lo = p.loop; lo = np.vstack([lo, [[lo[-1, 0], -.5], [lo[0, 0], -.5]]]) if p.even else lo; ins = inpoly(S.q, lo); d = cKDTree(S.q[:m]).query(S.q)[0]; p.idx = np.where(ins & (d > 30))[0]; p.ins = ins; PT.append(p)
    for i in range(it):
        ex = sil_targets(X, F, SIL, NP, 90 if i < 3 else 40); di, dt, dw = [np.arange(m), ex[0]], [Qt, ex[1]], [wl, ex[2] * wsil * 28 / h1]; rp = []
        for p in PT: r = p.fit(ex[1][p.ins[ex[0]] & (np.abs(ex[3]) < 20)]); rp.append((p.name, len(p.idx), round(r[0], 1), round(r[1], 1))); own_ = np.isin(ex[0], p.idx); dw[1][own_] = 0; di.append(p.idx); dt.append(p.target(X[p.idx])); dw.append(np.full(len(p.idx), wp * h1 / 28))
        if i == 0:  # door lines share one surface
            dp = PT[0]; own = np.array([('b_gap' in z) * 1. or .7 * bool(z & {'fd_gap', 'rq_gap', 'sill', 'belt'}) for z in S.mem]); ok = (own > 0) & (Qt[:, 2] > 12) & (Qt[:, 0] < -430); Qt[ok, 1] += own[ok] * (dp.target(Qt[ok])[:, 1] - Qt[ok, 1]).clip(-6, 6); dt[0] = Qt
        dat = (np.concatenate(di), np.vstack(dt), np.concatenate(dw)); X = S.solve3(X, F, X, S.ctr, dat, wave, wbi, it_h=h1)
        if i in (1, 3): e = S.ED; lk = np.sort(np.where(e[:, 0] < e[:, 1], e[:, 0] * len(X) + e[:, 1], e[:, 1] * len(X) + e[:, 0])); flips(X, F, lk)
    q, d, _ = closest(Qt, X, F)
    if log:
        print('patches (points, rms, max):', rp); print('soft fit: outline px median', round(float(np.median(np.abs(ex[3]))), 2), 'p90', round(float(np.percentile(np.abs(ex[3]), 90)), 1), '| line to surface mm median', round(float(np.median(d)), 2), 'p90', round(float(np.percentile(d, 90)), 1)); by = {}
        for z, e in zip(S.mem, d):
            for k in z: by.setdefault(k, []).append(e)
        print('  '.join(f'{k}:{np.mean(v):.1f}/{max(v):.0f}' for k, v in sorted(by.items(), key=lambda a: -np.mean(a[1]))[:24]))
    return S, X, F, ex
if __name__ == '__main__':
    import pickle; from fitc import NP
    SIL = [(j, np.array(q)) for j, q in json.load(open('sil.json'))]; W = dict(indicator=.3, fog=.2, lgr_side=.4, lamp_split=.2, lamp_low=.7, panel_top=.6, panel_bot=.4, tail_out=.6, lip=.2, tg_low=.5, ws_side=.5, rg_side=.5, roof_side=.35, hood_gap=.6, tg_side=.5, rbump_top=.5, bump_top=.7, door_top=.6, arch_f=.7, arch_r=.7)
    a = sys.argv; out = a[4] if len(a) > 4 else 'skin.pkl'; S, X, F, ex = fit(a[6] if len(a) > 6 else 'network_f.json', SIL, NP, float(a[1]) if len(a) > 1 else 26, wave=float(a[2]) if len(a) > 2 else 300, wsil=float(a[3]) if len(a) > 3 else .5, W=None, wbi=float(a[5]) if len(a) > 5 else 400); print(len(X), round(time.time() - S.t0, 1), 's'); pickle.dump(dict(X=X, F=F, ctr=S.ctr, q=S.q, ED=S.ED, mem=S.mem, nq=S.nq), open(out, 'wb'))
