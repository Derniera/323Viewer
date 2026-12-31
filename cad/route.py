"""Hose, pipe and cable router.  Every flexible part is defined by a rough path in its module (core.route); this script bends the middle of all
paths out of the solid parts and away from each other while the ends stay where they plug in, and stores them in reference/routes.json.
    route.py [id-prefix ...]     only re-route the given ids (all others stay as obstacles in their stored shape)"""
import sys, os, json, time, glob, hashlib, numpy as np, numba as nb
from scipy import ndimage as ni; from scipy.spatial import cKDTree; from scipy.linalg import lu_factor, lu_solve
from multiprocessing import shared_memory as shm; from concurrent.futures import ProcessPoolExecutor
import asm, core
OUT = os.path.join(asm.H, '..', 'reference', 'routes.json'); CLR, LIM = 2.5, 3.5  # wanted clearance, largest shift of a measured stretch (mm)
REG = [((-470., -770., -190.), (760., 770., 640.), 4.), ((-3560., -760., -170.), (-440., 760., 640.), 6.)]


@nb.njit(cache=True)
def voxel(T, lo, h, n, W, S):
    """winding number increments along z in W, surface samples in S"""
    for q in range(len(T)):
        a, b, c = T[q, 0], T[q, 1], T[q, 2]; mn = np.array([min(a[k], b[k], c[k]) for k in range(3)]); mx = np.array([max(a[k], b[k], c[k]) for k in range(3)]); o = False
        for k in range(3): o |= mx[k] < lo[k] or mn[k] > lo[k] + h * n[k]
        if o: continue
        e = max(np.sqrt(((a - b) ** 2).sum()), np.sqrt(((b - c) ** 2).sum()), np.sqrt(((c - a) ** 2).sum())); m = int(e / (h * .7)) + 1
        for i in range(m + 1):
            for j in range(m + 1 - i):
                u, v = i / m, j / m; p = a + (b - a) * u + (c - a) * v; x, y, z = int((p[0] - lo[0]) / h), int((p[1] - lo[1]) / h), int((p[2] - lo[2]) / h)
                if 0 <= x < n[0] and 0 <= y < n[1] and 0 <= z < n[2]: S[x, y, z] = 1
        d = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        if abs(d) < 1e-9: continue
        for x in range(max(0, int(np.ceil((mn[0] - lo[0]) / h - .5))), min(n[0] - 1, int(np.floor((mx[0] - lo[0]) / h - .5))) + 1):
            X = lo[0] + (x + .5) * h + .01371
            for y in range(max(0, int(np.ceil((mn[1] - lo[1]) / h - .5))), min(n[1] - 1, int(np.floor((mx[1] - lo[1]) / h - .5))) + 1):
                Y = lo[1] + (y + .5) * h + .00731; u = ((X - a[0]) * (c[1] - a[1]) - (Y - a[1]) * (c[0] - a[0])) / d; v = ((b[0] - a[0]) * (Y - a[1]) - (b[1] - a[1]) * (X - a[0])) / d
                if u < 0 or v < 0 or u + v > 1: continue
                z = int(np.ceil((a[2] + (b[2] - a[2]) * u + (c[2] - a[2]) * v - lo[2]) / h - .5)); z = max(0, z)
                if z < n[2]: W[x, y, z] += -1 if d > 0 else 1


def _edt(a):
    """distance transform of one slab in a worker (exact up to 20 cells); result through shared memory"""
    nm, shp, inv, out, i0, i1 = a; x = shm.SharedMemory(nm); y = shm.SharedMemory(out); o = np.ndarray(shp, np.uint8, x.buf); p0, p1 = max(0, i0 - 20), min(shp[0], i1 + 20); q = o[p0:p1]
    d = ni.distance_transform_edt(q == 0 if inv else q != 0).astype(np.float32); np.ndarray(shp, np.float32, y.buf)[i0:i1] = np.minimum(d, 60)[i0 - p0:i1 - p0]; del o, q; x.close(); y.close()


def _vox(a):
    nm, i, out, shp, nT = a; lo, hi, h = REG[i]; x = shm.SharedMemory(nm); T = np.ndarray((nT, 3, 3), np.float64, x.buf); W = np.zeros(shp, np.int16); S = np.zeros(shp, np.uint8); voxel(T, np.array(lo), h, np.array(shp, np.int64), W, S); y = shm.SharedMemory(out); C = np.cumsum(W, axis=2); C[C[:, :, -1] != 0] = 0; np.ndarray(shp, np.uint8, y.buf)[:] = (C > 0) | (S > 0); del T; x.close(); y.close()


class Field:
    """signed distance to all solid parts, positive outside"""
    def __init__(s, D, lo, h): s.lo, s.h, s.D = np.array(lo), h, D; s.hi = s.lo + np.array(D.shape) * h
    def __call__(s, P):
        q = ((P - s.lo) / s.h - .5).T; f = lambda dx: ni.map_coordinates(s.D, q + np.array(dx, float)[:, None], order=1, mode='nearest'); v = f((0, 0, 0)); g = np.stack([f((1, 0, 0)) - f((-1, 0, 0)), f((0, 1, 0)) - f((0, -1, 0)), f((0, 0, 1)) - f((0, 0, -1))], 1)
        l = np.linalg.norm(g, axis=1); return v, g / np.maximum(l, 1e-6)[:, None]


def fields(T):
    """distance fields of both regions, worker processes, slab by slab"""
    M = []; new = lambda n: (M.append(shm.SharedMemory(create=True, size=int(n))), M[-1])[1]; mt = new(T.nbytes); np.ndarray(T.shape, np.float64, mt.buf)[:] = T; shp = [tuple(int(v) for v in np.ceil((np.array(hi) - lo) / h)) for lo, hi, h in REG]; oc = [new(np.prod(q)) for q in shp]
    with ProcessPoolExecutor(7) as ex:
        list(ex.map(_vox, [(mt.name, i, oc[i].name, shp[i], len(T)) for i in range(len(REG))])); di = [(new(np.prod(q) * 4), new(np.prod(q) * 4)) for q in shp]; J = []
        for i in range(len(REG)):
            c = np.linspace(0, shp[i][0], 7).astype(int); J += [(oc[i].name, shp[i], k, di[i][1 - k].name, int(a), int(b)) for k in (1, 0) for a, b in zip(c[:-1], c[1:])]
        list(ex.map(_edt, J))
    o = []
    for i, (lo, hi, h) in enumerate(REG): x, y = [np.ndarray(shp[i], np.float32, m.buf) for m in di[i]]; d = (x - y) * h; o.append(Field(d - np.sign(d) * h * .5, lo, h)); del x, y
    for m in M: m.close(); m.unlink()
    return o


def cached(T):
    k = hashlib.md5(T.tobytes()[::7] if len(T) > 9e6 else T.tobytes()).hexdigest()[:12]; f = os.path.join(asm.B, 'field_%s.npz' % k)
    if os.path.exists(f): z = np.load(f); return [Field(z[f'd{i}'], REG[i][0], REG[i][2]) for i in range(len(REG))]
    for o in glob.glob(os.path.join(asm.B, 'field_*.npz')): os.remove(o)
    F = fields(T); np.savez(f, **{f'd{i}': q.D for i, q in enumerate(F)}); return F


def cr(P, n):
    """Catmull-Rom curve as used by core.pipe(sp=True); returns points and curve parameter of every point (in control point units)"""
    P = np.asarray(P, float); Q = np.vstack([2 * P[0] - P[1], P, 2 * P[-1] - P[-2]]); o, t_ = [], []
    for i in range(1, len(Q) - 2):
        a, b, c, d = Q[i - 1:i + 3]
        for t in np.linspace(0, 1, n, endpoint=False): o.append(.5 * ((2 * b) + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (3 * b - a - 3 * c + d) * t ** 3)); t_.append(i - 1 + t)
    o.append(Q[-2]); t_.append(len(P) - 1.); return np.array(o), np.array(t_)


def resample(C, t, step):
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(C, axis=0), axis=1))]; n = max(6, int(round(s[-1] / step)) + 1); u = np.linspace(0, s[-1], n); return np.stack([np.interp(u, s, C[:, k]) for k in range(3)], 1), np.interp(u, s, t), s[-1]


def keepouts():
    """space that other parts need when they move: steering shaft, springs with full droop"""
    import m_front as mf, m_rear as mr, m_steer as ms, layout as L; from core import cyl, tub, unit, A; o = []
    j0 = ms.P0 + ms.PA * ms.JC; j1 = A(L.fw(L.COLUMN[1]) - 4, *L.COLUMN); u = unit(j1 - j0); C = [cyl(52, float(np.linalg.norm(j1 - j0)) - 6, tuple(j0 - u * 14), tuple(u))]
    for s in (1, -1): C += [tub(618, 392, 232, (-L.WB, s * 606, z), 'y' if s > 0 else '-y') for z in (-60, 0, 70)]  # rear tyres
    for s in (1, -1): C += [cyl(172, 250, tuple((mf.SC + mf.ZS * 124) * A(1, s, 1)), tuple(mf.ZS * A(1, s, 1))), cyl(158, 360, tuple((mr.SC + mr.ZS * 56) * A(1, s, 1)), tuple(mr.ZS * A(1, s, 1)))]
    for c in C: me = c.m.to_mesh(); o.append(np.asarray(me.vert_properties)[:, :3][np.asarray(me.tri_verts)])
    return o


def main(only):
    t0 = time.time(); D = asm.load(asm.MODS); R = {}
    old = json.load(open(OUT)) if os.path.exists(OUT) else {}
    for q in D.values(): R.update(q['routes'])
    ids = set(R); isr = lambda p: p['id'] in ids or p['geo'] in ids or p['id'][:-2] in ids; T = []
    for m, q in D.items():
        for p in q['parts']:
            if isr(p) or p['id'].startswith(('shl.splash_r', 'ign.comb', 'ele.harness', 'ele.loomtube', 'ele.loomcover', 'ele.ties', 'ele.washclip', 'ac.clip', 'ac.liqnut', 'ac.unions', 'ste.hiclip', 'ste.hiholder', 'int.accelclip', 'eng.breathercl', 'vac.damper', 'brk.vacclamp', 'fuel.clamp')): continue  # the lead holders follow the leads; the rear splash shield is cut for the filler pipe afterwards
            for v, t, *_ in q['geo'][p['geo']]: w = v @ p['at'][:3, :3].T + p['at'][:3, 3]; T.append(w[t] if np.linalg.det(p['at'][:3, :3]) > 0 else w[t[:, ::-1]])
    import fasteners
    for q in D.values():
        for b in q['bolts']:
            for s, _ in fasteners.get(b['spec'])[0]: me = s.m.to_mesh(); v = np.asarray(me.vert_properties)[:, :3] @ b['at'][:3, :3].T + b['at'][:3, 3]; T.append(v[np.asarray(me.tri_verts)])
    T += keepouts(); T = np.vstack(T).astype(np.float64); print(len(T), 'triangles', len(R), 'routes', round(time.time() - t0, 1), 's'); FL = cached(T); print('distance fields', round(time.time() - t0, 1), 's')
    lrs = {i for q in D.values() for p in q['parts'] for i in [p['geo']] if i in ids and p['id'] != i}
    def sdf(P):
        v = np.full(len(P), 99.); g = np.zeros_like(P)
        for f in FL:
            k = ((P > f.lo + f.h) & (P < f.hi - f.h)).all(1) & (v > 98)
            if k.any(): v[k], g[k] = f(P[k])
        return v, g
    I = []
    for i, r in R.items():
        F = np.array(r['F']); st = old.get(i); fresh = not st or st['pts'] != r['pts'] or not only or any(i.startswith(o) for o in only); base = r['pts'] if fresh else st['path']; P0 = np.array(base, float) @ F[:3, :3].T + F[:3, 3]; C, t = cr(P0, 24); step = 5. if r['D'] < 9 else 6. if r['D'] < 20 else 8.
        P, tt, L_ = resample(C, t, step); n = len(P); a, b = r['a'], r['b']; k0 = len(base) - 1; fix = (tt <= a - 1 + 1e-6) | (tt >= k0 - b + 1 - 1e-6) if fresh else np.ones(n, bool); fix[[0, 1, -2, -1]] = True; s = np.linspace(0, L_, n); fr0 = np.where(~fix)[0]; f0 = s[fr0[0] - 1] if len(fr0) else L_ / 2; f1 = L_ - s[fr0[-1] + 1] if len(fr0) else L_ / 2
        w = np.clip(np.minimum((s - f0 - 2) / (r['D'] * .5 + 5), (L_ - f1 - s - 2) / (r['D'] * .5 + 5)), 0, 1) if fresh else (np.minimum(s, L_ - s) > r['D']) * 1.; q = dict(id=i, r=r, F=F, P=P, fix=fix, w=w, R=r['D'] / 2, lr=i in lrs, fresh=fresh, step=step, ends=(f0, f1, L_))
        if fresh:  # elastic rod: bending + a little tension + weak hold on the drawn path
            D2 = np.zeros((n - 2, n)); D2[np.arange(n - 2), np.arange(n - 2)] = 1; D2[np.arange(n - 2), np.arange(n - 2) + 1] = -2; D2[np.arange(n - 2), np.arange(n - 2) + 2] = 1; D1 = np.zeros((n - 1, n)); D1[np.arange(n - 1), np.arange(n - 1)] = -1; D1[np.arange(n - 1), np.arange(n - 1) + 1] = 1
            kb = (r['D'] / step) ** 2 * 1.2 + 2.; hd = np.full(n, 4e-3 if r['D'] < 10 else 3e-4); ow = np.array(r.get('own') or [0] * (k0 + 1), bool); om = ow[np.clip(np.floor(tt).astype(int), 0, k0)] & ow[np.clip(np.ceil(tt).astype(int), 0, k0)]; hd[om] = .06; q['om'], q['P0'] = om & ~fix, P.copy(); K = kb * D2.T @ D2 + .012 * D1.T @ D1 + np.diag(hd); fr = ~fix; q.update(K=K, K0=hd[:, None] * P, fr=fr, lu=lu_factor(K[np.ix_(fr, fr)] + .05 * np.eye(fr.sum())) if fr.any() else None)
        I.append(q)
    own = np.concatenate([np.full(len(q['P']), k) for k, q in enumerate(I)]); Ra = np.concatenate([np.full(len(q['P']), q['R']) for q in I]); fx = np.concatenate([q['fix'] for q in I]); W = np.concatenate([q['w'] for q in I]); of = np.r_[0, np.cumsum([len(q['P']) for q in I])]; P = np.vstack([q['P'] for q in I]); lrm = np.concatenate([np.full(len(q['P']), q['lr']) for q in I]); lam = np.zeros(len(P)); KS = np.concatenate([np.full(len(q['P']), ((q['r']['D'] / q['step']) ** 2 * 1.2 + 2.) / 3.) for q in I]); M_ = np.array([1, -1, 1.])
    def field(P):
        v, g = sdf(P)
        if lrm.any(): v2, g2 = sdf(P[lrm] * M_); idx = np.where(lrm)[0]; c = v2 < v[idx]; v[idx[c]] = v2[c]; g[idx[c]] = g2[c] * M_
        return v, g
    N = 500
    for it in range(N):
        al = min(1., .03 + it / 160)
        v, g = field(P); pen = np.clip(Ra + CLR - v, -6, 10); lam = np.clip(lam + .07 * pen, 0, 5.) * (W > 0); f = g * (lam * W * KS)[:, None]
        tr = cKDTree(P); pr = tr.query_pairs(32., output_type='ndarray'); pr = pr[own[pr[:, 0]] != own[pr[:, 1]]]; d = P[pr[:, 0]] - P[pr[:, 1]]; l = np.linalg.norm(d, axis=1); need = Ra[pr[:, 0]] + Ra[pr[:, 1]] + 2.; k = l < need; pr, d, l, need = pr[k], d[k], l[k], need[k]; push = d / np.maximum(l, .3)[:, None] * ((need - l) * .15)[:, None]; np.add.at(f, pr[:, 0], push * KS[pr[:, 0]][:, None]); np.add.at(f, pr[:, 1], -push * KS[pr[:, 1]][:, None])
        for k, q in enumerate(I):
            if not q['fresh'] or q['lu'] is None: continue
            s_ = slice(of[k], of[k + 1]); p = P[s_]; r_ = (f[s_] + al * (q['K0'] - q['K'] @ p))[q['fr']]; dp = lu_solve(q['lu'], r_); m = np.abs(dp).max(); dp *= min(1., 5. / max(m, 1e-9)) * .7; p[q['fr']] += dp
            if q['om'].any(): e = p - q['P0']; l_ = np.linalg.norm(e, axis=1); o_ = q['om'] & (l_ > LIM); p[o_] = q['P0'][o_] + e[o_] * (LIM / l_[o_])[:, None]  # measured on the photos: may only give way by the accuracy of the measurement
            P[s_] = p
    bad = []; res = []
    for k, q in enumerate(I):  # store: end points as drawn, evenly spaced points in between
        p = P[of[k]:of[k + 1]]; r = q['r']; i = q['id']; f0, f1, L_ = q['ends']; s_ = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
        if q['fresh']:
            fr0 = np.where(~q['fix'])[0]; i0, i1 = (fr0[0] - 1, fr0[-1] + 1) if len(fr0) else (0, 1); Lf = s_[i1] - s_[i0]; m = max(2, int(round(Lf / max(15., r['D'] * .95)))); u = s_[i0] + Lf * np.arange(1, m) / m; mid = np.stack([np.interp(u, s_, p[:, j]) for j in range(3)], 1); F = np.linalg.inv(q['F']); pts = np.array(r['pts']); mid = mid @ F[:3, :3].T + F[:3, 3]; old[i] = dict(pts=r['pts'], path=np.round(np.vstack([pts[:r['a']], mid, pts[len(pts) - r['b']:]]), 2).tolist())
            if not len(fr0): old[i]['path'] = r['pts']
        G_ = q['F']; C, t = cr(np.array(old[i]['path'] if i in old else r['pts']) @ G_[:3, :3].T + G_[:3, 3], 12); C, t, L2 = resample(C, t, 4.); vv, _ = sdf(C); vv = np.minimum(vv, sdf(C * M_)[0]) if q['lr'] else vv; s2 = np.linspace(0, L2, len(C)); c = (s2 > f0 + r['D'] * .5 + 6) & (s2 < L2 - f1 - r['D'] * .5 - 6); vv = vv - q['R']; tn = np.diff(C, axis=0); e = np.linalg.norm(tn, axis=1); tn /= e[:, None]; rb = 4. / np.maximum(np.arccos(np.clip((tn[2:] * tn[:-2]).sum(1), -1, 1)) / 2, 1e-3) / r['D']; j = int(np.argmin(rb)); m = vv[c].min() if c.any() else 9.
        res.append((m, rb.min(), i))
        if m < -1.2 or rb.min() < .9: jj = np.where(c)[0][np.argmin(vv[c])] if c.any() else 0; bad.append((m, i, np.round(C[jj]).astype(int).tolist(), round(float(rb.min()), 1), np.round(C[j + 1]).astype(int).tolist()))
    old = {k: old[k] for k in sorted(old) if k in R}; json.dump(old, open(OUT, 'w'), separators=(',', ':')); print(len(bad), 'of', len(I), 'routes need attention:'); [print(f'  {m:6.1f} mm  {i:22s} at {p}   tightest bend {rb} x D at {pj}') for m, i, p, rb, pj in sorted(bad)]; print('done', round(time.time() - t0, 1), 's')


if __name__ == '__main__': main(sys.argv[1:])
