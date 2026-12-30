"""collision check in moving positions:  poses.py [matrices.json] [min_mm3] [id-prefix,...] [pose-prefix,...]
matrices.json: {pose name: {motion: [16 numbers, column major]}} as computed by viewer/src/kin.js, default reference/poses.json"""
import sys, json, time, numpy as np, manifold3d as m3, asm, trim
from concurrent.futures import ProcessPoolExecutor
P = []; J = {}
# rubber that gives way, and balls that roll in their tracks: contact is normal
SOFT = {frozenset(q) for q in (('fsus.spring', 'fsus.rub_up'), ('fsus.spring', 'fsus.rub_lo'), ('fsus.spring', 'fsus.seat_up'), ('fsus.strut', 'fsus.bump'), ('fsus.rod', 'fsus.mount'), ('rsus.rod', 'rsus.mount'), ('rsus.strut', 'rsus.bump'), ('farm.shaft', 'farm.rbush'), ('farm.balljoint', 'farm.bjstud'), ('ste.tieend', 'ste.tiestud'), ('drv.outer', 'drv.balls'), ('drv.race', 'drv.balls'), ('drv.cage', 'drv.balls'), ('drv.tripod', 'drv.inner'), ('clu.fork', 'clu.boot'), ('shl.boot', 'shl.rgmould'), ('shl.bootseal', 'shl.boot'))}
BELTS = ('tbelt', 'abelt', 'pbelt')  # run along their path in the viewer


def skin(w, u, A, B): return ((1 - u)[:, None] * (w @ A[:3, :3].T + A[:3, 3]) + u[:, None] * (w @ B[:3, :3].T + B[:3, 3]))


def path_weight(w, path, u01):
    """0 at the start of the path, 1 at its end, smooth between u0 and u1"""
    if u01[-1] == 'radial':  # weight by distance from an axis: 0 at radius u0, 1 at u1
        p, d = np.array(path[0], float), np.array(path[1], float) - path[0]; d /= np.linalg.norm(d); v = w - p; r = np.linalg.norm(v - np.outer(v @ d, d), axis=1); return np.clip((r - u01[0]) / (u01[1] - u01[0]), 0, 1.15)
    from core import spline; C = np.array(path, float); C = spline(C, 12) if len(C) > 2 else C; s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(C, axis=0), axis=1))]; s /= s[-1]
    from scipy.spatial import cKDTree; n = 400; t = np.linspace(0, 1, n); Q = np.stack([np.interp(t, s, C[:, k]) for k in range(3)], 1); u = t[cKDTree(Q).query(w)[1]]; a, b = u01[:2]; x = np.clip((u - a) / max(b - a, 1e-6), 0, 1); return x if len(u01) > 2 else x * x * (3 - 2 * x)


def flex_path(D, p):
    """relaxed path of a soft part in vehicle coordinates"""
    import os; R = json.load(open(os.path.join(asm.H, '..', 'reference', 'routes.json'))); f = p['flex']; b = trim.base(p['id']); s = -1 if p['id'].endswith('.R') and p['id'] not in R else 1; r = R.get(p['id'], R.get(b)); C = np.array(f['path'], float)
    if r is None: return C
    Q = np.array(r['path'], float); Q = Q * [1, s, 1] if s < 0 else Q; return Q if np.linalg.norm(Q[0] - C[0]) < np.linalg.norm(Q[-1] - C[0]) else Q[::-1]


def boltmesh(spec):
    import fasteners; m = m3.Manifold.batch_boolean([s.m for s, _ in fasteners.get(spec)[0]], m3.OpType.Add).to_mesh(); return np.asarray(m.vert_properties)[:, :3].astype(np.float64), np.ascontiguousarray(np.asarray(m.tri_verts))


def prep():
    D = asm.load(asm.MODS)
    for m, q in D.items():
        for p in q['parts']:
            F = p['at']; fx = p.get('flex')
            for v, t, mat, *_ in q['geo'][p['geo']]:
                w = v @ F[:3, :3].T + F[:3, 3]; t = t if np.linalg.det(F[:3, :3]) > 0 else t[:, ::-1]; P.append(dict(id=p['id'], mot=p['mot'] or 'body', w=w.astype(np.float64), t=np.ascontiguousarray(t), mat=mat, fx=(fx['b'], path_weight(w, flex_path(D, p), fx['u'])) if fx else None))
    import re; S = sorted({b['spec'] for q in D.values() for b in q['bolts'] if not re.match('(WD|CP|WA)', b['spec'])})
    with ProcessPoolExecutor(2) as ex: M = dict(zip(S, ex.map(boltmesh, S)))  # in a worker: the solid library must not start its threads before the big pool forks
    for q in D.values():  # bolts, nuts and screws as one body each
        for b in q['bolts']:
            if b['spec'] not in M: continue
            v, t = M[b['spec']]; P.append(dict(id='~' + b['n'], mot=b['mot'] or 'body', w=v @ b['at'][:3, :3].T + b['at'][:3, 3], t=t, mat='bolt', fx=None))


def mats(g): return {k: np.array(v, float).reshape(4, 4).T for k, v in g.items()}


def at(i, G):
    p = P[i]; I = np.eye(4)
    if p['fx']: return skin(p['w'], p['fx'][1], G.get(p['mot'], I), G.get(p['fx'][0], I))
    A = G.get(p['mot'], I); return p['w'] @ A[:3, :3].T + A[:3, 3]


def solid(v, t): me = m3.Mesh(vert_properties=v.astype(np.float32), tri_verts=t); me.merge(); return m3.Manifold(me)


STAT = {}; LO0 = HI0 = None


def one(job):
    name, TH, sel = job; G = mats(J[name]); I = np.eye(4); hit = lambda i: not sel or any(P[i]['id'].startswith(k) for k in sel); lo, hi = LO0.copy(), HI0.copy(); W = {}; C = {}; o = []
    for i, p in enumerate(P):
        if p['fx'] or np.abs(G.get(p['mot'], I) - I).max() > 1e-6: W[i] = at(i, G); lo[i], hi[i] = W[i].min(0), W[i].max(0)
    def get(i):
        if i in W:
            if i not in C: C[i] = solid(W[i], P[i]['t'])
            return C[i]
        if i not in STAT: STAT[i] = solid(P[i]['w'], P[i]['t'])
        return STAT[i]
    for i in W:
        for j in np.where(((np.minimum(hi[i], hi) - np.maximum(lo[i], lo)) > .3).all(1))[0]:
            if j == i or P[i]['mot'] in BELTS or P[j]['mot'] in BELTS or P[i]['id'] == P[j]['id'] and P[i]['mat'] != 'bolt' or (j in W and j < i) or not (hit(i) or hit(j)): continue
            if P[i]['mot'] == P[j]['mot'] and not P[i]['fx'] and not P[j]['fx'] or frozenset((trim.base(P[i]['id']), trim.base(P[j]['id']))) in SOFT: continue
            try:
                x = get(i) ^ get(j); V = x.volume(); d = 2 * V / max(x.surface_area(), 1e-9)
                if V > TH and d > .35: b = x.bounding_box(); o.append((round(V), round(d, 1), P[i]['id'], P[j]['id'], [round((b[a] + b[a + 3]) / 2) for a in range(3)], [round(b[a + 3] - b[a], 1) for a in range(3)], name))
            except Exception as e: o.append((-1, 0, P[i]['id'], P[j]['id'], str(e)[:30], '', name))
    return o


if __name__ == '__main__':
    t0 = time.time(); sys.argv.insert(1, asm.H + '/../reference/poses.json') if len(sys.argv) < 2 or not sys.argv[1].endswith('.json') else None; J.update(json.load(open(sys.argv[1]))); TH = float(sys.argv[2]) if len(sys.argv) > 2 else 40.; sel = [k for k in sys.argv[3].split(',') if k] if len(sys.argv) > 3 else None; only = tuple(sys.argv[4].split(',')) if len(sys.argv) > 4 else ('',); names = [n for n in J if n != 'rest' and n.startswith(only)]; prep(); R = []; LO0 = np.array([p['w'].min(0) for p in P]); HI0 = np.array([p['w'].max(0) for p in P])
    with ProcessPoolExecutor(7) as ex:
        for r in ex.map(one, [(n, TH, sel) for n in names]): R += r
    B = {}
    for r in R:
        k = tuple(sorted((r[2], r[3]))); B.setdefault(k, []).append(r)
    L = sorted((max(v, key=lambda r: r[0]) + (len(v),) for v in B.values()), key=lambda r: -r[0]); print(len(L), 'pairs touch in', len(names), 'positions,', round(time.time() - t0, 1), 's')
    for r in L[:90]: print(f'{r[0]:7d} {r[1]:4.1f}  {r[2]:20s} {r[3]:20s} {r[4]} {r[5]}  {r[6]} ({r[7]}x)')
