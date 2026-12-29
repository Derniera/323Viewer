"""photo network: cameras + points + 3D curves + height-field surfaces solved together (Gauss-Newton, robust)"""
import json, os, time, numpy as np
from numba import njit
from scipy.interpolate import BSpline
from scipy.spatial.transform import Rotation as Ro
import lib
@njit(cache=True, fastmath=True)
def nearest(Q, P):
    n, m = len(Q), len(P) - 1; I = np.zeros(n, np.int64); T = np.zeros(n)
    for i in range(n):
        b = 1e18
        for k in range(m):
            ax, ay = P[k]; bx, by = P[k + 1, 0] - ax, P[k + 1, 1] - ay; L = bx * bx + by * by + 1e-12; t = ((Q[i, 0] - ax) * bx + (Q[i, 1] - ay) * by) / L; t = 0. if t < 0 else 1. if t > 1 else t
            d = (Q[i, 0] - ax - t * bx) ** 2 + (Q[i, 1] - ay - t * by) ** 2
            if d < b: b = d; I[i] = k; T[i] = t
    return I, T
def proj(X, cam, f, k1, cx, cy):
    q = Ro.from_rotvec(cam[:3]).apply(X) + cam[3:] * 1000; x, y = q[:, 0] / q[:, 2], q[:, 1] / q[:, 2]; d = 1 + k1 * (x * x + y * y); return np.stack([cx + f * d * x, cy + f * d * y], 1)
def knots(a, b, n, k=3): h = (b - a) / (n - k); return a + h * np.arange(-k, n + 1)
def basis(t, x, n, nu=0):
    x = np.clip(np.asarray(x, float), t[3] + 1e-6, t[-4] - 1e-6)
    if nu == 0: return BSpline.design_matrix(x, t, 3).toarray()
    return np.stack([BSpline(t, np.eye(n)[i], 3).derivative(nu)(x) for i in range(n)], 1)
class Net:
    def __init__(s): s.cam = {}; s.pt = {}; s.cu = {}; s.sf = {}; s.po = []; s.co = []; s.pri = []
    def camera(s, j, c, f, k1, cx=960., cy=720., grp=None): s.cam[j] = dict(c=np.r_[c[:3], np.array(c[3:]) / 1000], f=f, k1=k1, cx=cx, cy=cy, grp=grp or j)
    def point(s, n, X, obs, cen=False, fix=None): s.pt[n] = dict(X=np.array(X, float), cen=cen, fix=fix or {}); s.po += [(n, sd, j, np.array([u, v], float), w) for sd, j, u, v, w in obs]
    def surface(s, n, x0, x1, nx, z0, z1, nz, init, ax=1, reg=.02): s.sf[n] = dict(kx=knots(x0, x1, nx), kz=knots(z0, z1, nz), nx=nx, nz=nz, c=np.array(init, float), ax=ax, reg=reg)
    def curve(s, n, K, init, obs, on=None, cen=False, reg=.5, ends=.08, N=140):
        init = np.asarray(init, float); d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(init, axis=0), axis=1))]; g = np.linspace(0, d[-1], K); c = np.stack([np.interp(g, d, init[:, i]) for i in range(init.shape[1])], 1); s.cu[n] = dict(K=K, A=lib.bs(K, N), c=c, on=on, cen=cen, reg=reg, ends=ends)
        for j, sd, Q in obs: s.co.append([n, sd, j, np.asarray(Q, float)[::max(1, len(Q) // 60)], np.asarray(Q, float)[[0, -1]]])
    def layout(s, cams=True):
        i = 0; s.ix = {}; s.camfree = cams
        for g in sorted({c['grp'] for c in s.cam.values()}, key=str): s.ix[('f', g)] = i; i += 2
        for j in s.cam: s.ix[('c', j)] = i; i += 6
        for n in s.pt: s.ix[('p', n)] = i; i += 3
        for n, c in s.cu.items(): s.ix[('q', n)] = i; i += c['c'].size
        for n, c in s.sf.items(): s.ix[('s', n)] = i; i += c['c'].size
        s.n = i
    def surf(s, f, u, v, der=False):
        S = s.sf[f]; bu, bv = basis(S['kx'], u, S['nx']), basis(S['kz'], v, S['nz']); y = np.einsum('ij,ik,jk->i', bu, bv, S['c'])
        if not der: return y
        return y, np.einsum('ij,ik,jk->i', basis(S['kx'], u, S['nx'], 1), bv, S['c']), np.einsum('ij,ik,jk->i', bu, basis(S['kz'], v, S['nz'], 1), S['c']), bu, bv
    def xyz(s, n):
        c = s.cu[n]; q = c['A'] @ c['c']
        if not c['on']: return q
        ax = s.sf[c['on']]['ax']; y = s.surf(c['on'], q[:, 0], q[:, 1]); return np.insert(q, ax, y, axis=1)
    def P(s, X, j, sd): c = s.cam[j]; return proj(np.asarray(X, float) * [1, sd if sd else 1, 1], c['c'], c['f'], c['k1'], c['cx'], c['cy'])
    def jac(s, X, j, sd):
        c = s.cam[j]; m = np.array([1., sd if sd else 1., 1.]); Y = X * m; f = lambda Y, cc=c['c'], ff=c['f'], kk=c['k1']: proj(Y, cc, ff, kk, c['cx'], c['cy']); p0 = f(Y); JX = np.stack([(f(Y + np.eye(3)[i] * .5) - f(Y - np.eye(3)[i] * .5)) * m[i] for i in range(3)], 2)
        JC = np.stack([(f(Y, c['c'] + np.eye(6)[i] * 1e-5) - p0) / 1e-5 for i in range(6)], 2); JF = np.stack([(f(Y, ff=c['f'] + 1) - p0), (f(Y, kk=c['k1'] + 1e-4) - p0) / 1e-4], 2); return p0, JX, JC, JF
    def step(s, lam, rob=2.5, cams=True):
        H = np.zeros((s.n, s.n)); g = np.zeros(s.n); cost = 0.; stat = {}
        def add(cols, J, r, w):  # J: m x len(cols)
            nonlocal cost
            k = w / (1 + (r / rob) ** 2) if rob else np.full(len(r), w) if np.isscalar(w) else w; JW = J * np.asarray(k)[:, None]; H[np.ix_(cols, cols)] += JW.T @ J; g[cols] += JW.T @ r; cost += float((np.asarray(k) * r * r).sum())
        def reg(cols, J, r): H[np.ix_(cols, cols)] += J.T @ J; g[cols] += J.T @ r
        for n, sd, j, uv, w in s.po:
            p = s.pt[n]; X = p['X'][None]; p0, JX, JC, JF = s.jac(X, j, sd); r = (p0 - uv)[0]; J = np.hstack([JX[0], JC[0], JF[0]]); cols = np.r_[s.ix[('p', n)] + np.arange(3), s.ix[('c', j)] + np.arange(6), s.ix[('f', s.cam[j]['grp'])] + np.arange(2)]; e = np.hypot(*r); k = w * w / (1 + (e / rob) ** 2); H[np.ix_(cols, cols)] += k * J.T @ J; g[cols] += k * J.T @ r; cost += k * e * e; stat.setdefault(n, []).append((j, sd, float(e)))
        for n, sd, j, Q, E in s.co:
            c = s.cu[n]; K = c['K']; G = s.xyz(n); pr = s.P(G, j, sd); I, T = nearest(Q, pr); W = c['A'][I] * (1 - T)[:, None] + c['A'][I + 1] * T[:, None]; t = pr[I + 1] - pr[I]; t /= np.hypot(*t.T)[:, None] + 1e-9; nn = np.c_[-t[:, 1], t[:, 0]]; q = W @ c['c']
            D = c['c'].shape[1]; base = s.ix[('q', n)]; extra = []
            if c['on']:
                ax = s.sf[c['on']]['ax']; y, yu, yv, bu, bv = s.surf(c['on'], q[:, 0], q[:, 1], True); X = np.insert(q, ax, y, axis=1)
            else: X = q
            p0, JX, JC, JF = s.jac(X, j, sd); d = p0 - Q; r = (d * nn).sum(1); jx = np.einsum('ij,ijk->ik', nn, JX); 
            if c['on']:
                oth = [i for i in range(3) if i != ax]; du = jx[:, oth[0]] + jx[:, ax] * yu; dv = jx[:, oth[1]] + jx[:, ax] * yv; JQ = np.stack([W * du[:, None], W * dv[:, None]], 2).reshape(len(Q), -1); JS = (jx[:, ax][:, None, None] * bu[:, :, None] * bv[:, None, :]).reshape(len(Q), -1); extra = [(s.ix[('s', c['on'])], JS)]
            else: JQ = (W[:, :, None] * jx[:, None, :]).reshape(len(Q), -1)
            jc = np.einsum('ij,ijk->ik', nn, JC); jf = np.einsum('ij,ijk->ik', nn, JF); cols = np.r_[base + np.arange(K * D), s.ix[('c', j)] + np.arange(6), s.ix[('f', s.cam[j]['grp'])] + np.arange(2)]; J = np.hstack([JQ, jc, jf])
            for b, JJ in extra: cols = np.r_[cols, b + np.arange(JJ.shape[1])]; J = np.hstack([J, JJ])
            add(cols, J, r, 14. / len(Q)); stat.setdefault(n, []).append((j, sd, float(np.sqrt(np.mean(r ** 2)))))
            if c['ends']:  # keep the curve ends near the traced ends (tangential, weak)
                for e, q2 in zip((0, len(pr) - 1), E):
                    if c['cen'] and e == 0: continue
                    k = int(np.hypot(*(pr[[0, -1]] - q2).T).argmin()); 
                    if (k == 0) != (e == 0): continue
                    X1 = G[[e]]; p1, JX1, *_ = s.jac(X1, j, sd); tt = pr[1] - pr[0] if e == 0 else pr[-1] - pr[-2]; tt = tt / (np.hypot(*tt) + 1e-9); rr = float(tt @ (p1[0] - q2))
                    if abs(rr) > 60: continue
                    jx1 = tt @ JX1[0]; we = c['A'][e]
                    if c['on']: oth = [i for i in range(3) if i != ax]; qq = we @ c['c']; _, yu, yv, _, _ = s.surf(c['on'], qq[:1], qq[1:2], True); JQ1 = np.stack([we * (jx1[oth[0]] + jx1[ax] * yu[0]), we * (jx1[oth[1]] + jx1[ax] * yv[0])], 1).ravel()
                    else: JQ1 = (we[:, None] * jx1[None]).ravel()
                    reg(base + np.arange(K * D), JQ1[None] * c['ends'], np.array([rr * c['ends']]))
        for n, c in s.cu.items():
            K, D = c['c'].shape; b = s.ix[('q', n)]; M = np.diff(np.eye(K), 3, axis=0) * c['reg'] * .1; J = np.kron(M, np.eye(D)); reg(b + np.arange(K * D), J, J @ c['c'].ravel())
            if c['cen']:
                J = np.zeros((3, K * D)); J[0, 1] = 5; J[1, 0], J[1, 3] = -2, 2; J[2, 2], J[2, 5] = -2, 2; reg(b + np.arange(K * D), J, J @ c['c'].ravel())
        for n, S in s.sf.items():
            nx, nz = S['nx'], S['nz']; b = s.ix[('s', n)]; k = S['reg']
            for M in (np.kron(np.diff(np.eye(nx), 2, axis=0), np.eye(nz)), np.kron(np.eye(nx), np.diff(np.eye(nz), 2, axis=0)), 1.4 * np.kron(np.diff(np.eye(nx), axis=0), np.diff(np.eye(nz), axis=0))): reg(b + np.arange(nx * nz), M * k, M @ S['c'].ravel() * k)
        for n, p in s.pt.items():
            b = s.ix[('p', n)]
            if p['cen']: reg([b + 1], np.array([[20.]]), np.array([p['X'][1] * 20]))
            for a, (v, w) in p['fix'].items(): reg([b + a], np.array([[w]]), np.array([(p['X'][a] - v) * w]))
        for kind, n, u, v, y, w in s.pri:  # surface priors S(u,v)=y or tie to point
            S = s.sf[n]; bu, bv = basis(S['kx'], [u], S['nx']), basis(S['kz'], [v], S['nz']); J = (bu[0][:, None] * bv[0][None]).ravel()[None]; reg(s.ix[('s', n)] + np.arange(J.shape[1]), J * w, np.array([((J @ S["c"].ravel())[0] - y) * w]))
        for g_ in {c['grp'] for c in s.cam.values()}: j = next(j for j in s.cam if s.cam[j]['grp'] == g_); b = s.ix[('f', g_)]; reg([b + 1], np.array([[30.]]), np.array([(s.cam[j]['k1'] - .02) * 30]))
        d = np.diag(H).copy(); H[np.diag_indices(s.n)] += lam * d + 1e-9
        if not cams:
            for k, b in s.ix.items():
                if k[0] in 'cf': m = 6 if k[0] == 'c' else 2; H[b:b + m] = 0; H[:, b:b + m] = 0; H[np.arange(b, b + m), np.arange(b, b + m)] = 1; g[b:b + m] = 0
        dx = -np.linalg.solve(H, g); return dx, cost, stat
    def apply(s, dx, k=1.):
        for j, c in s.cam.items(): b = s.ix[('c', j)]; c['c'] = c['c'] + dx[b:b + 6] * k; b = s.ix[('f', c['grp'])]; c['f'] += dx[b] * k; c['k1'] += dx[b + 1] * k
        for n, p in s.pt.items(): b = s.ix[('p', n)]; p['X'] = p['X'] + dx[b:b + 3] * k
        for n, c in s.cu.items(): b = s.ix[('q', n)]; c['c'] = c['c'] + dx[b:b + c['c'].size].reshape(c['c'].shape) * k
        for n, c in s.sf.items(): b = s.ix[('s', n)]; c['c'] = c['c'] + dx[b:b + c['c'].size].reshape(c['c'].shape) * k
    def solve(s, it=30, lam=1e-2, rob=(30, 12, 6, 3), cams=True, verbose=True):
        s.layout(); t = time.time(); c0 = None
        for i in range(it):
            rb = rob[min(len(rob) - 1, i * len(rob) // max(1, it - it // 3))]; fr = cams and i >= it // 3; dx, cost, st = s.step(lam, rb, fr)
            mx = max(np.abs(dx[s.ix[('q', n)]:s.ix[('q', n)] + c['c'].size]).max() for n, c in s.cu.items()) if s.cu else 0; s.apply(dx, min(1., 150 / max(mx, 1e-9)))
            if mx < .02 and i > it * .7: break
        dx, cost, st = s.step(lam, rob[-1], cams)
        if verbose: print(f'{i + 1} steps {time.time() - t:.1f} s cost {cost:.0f}  f', {str(c["grp"]): round(c['f']) for c in s.cam.values()}, 'k1', {str(c["grp"]): round(c['k1'], 3) for c in s.cam.values()})
        return st
