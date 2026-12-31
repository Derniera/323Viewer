"""finds parts and hose or cable ends that touch nothing:   loose.py [largest gap in mm, default 1.2]
1) every part must be joined to the car body through a chain of parts with gaps below the limit
2) both ends of every hose, pipe and cable must sit on or in another part
--pieces: every separate piece of a part counts on its own, so nothing can float inside a part either"""
import sys, json, time, numpy as np, manifold3d as m3, asm, trim
from pool import ProcessPoolExecutor
GAP = float(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1][0].isdigit() else 1.2; P = []


def prep():
    D = asm.load(asm.MODS); asm.D_ = D
    for m, q in D.items():
        for p in q['parts']:
            V = np.vstack([b[0] for b in q['geo'][p['geo']]]) @ p['at'][:3, :3].T + p['at'][:3, 3]; P.append((p['id'], [(b[0], b[1]) for b in q['geo'][p['geo']]], p['at'], V.min(0), V.max(0)))
        for k, b in enumerate(q['bolts']):  # a bolt joins what lies along it
            import fasteners; i = fasteners.info(b['spec']); L = max(6., float(i.get('length') or 6)); x = b['at'][:3, 3]; d = b['at'][:3, 2]; r = max(3., float(i.get('head') or 8) / 2); c = m3.Manifold.cylinder(L + 6, r, r, 12).translate((0, 0, -4)).transform(b['at'][:3, :4]); me = c.to_mesh(); v = np.asarray(me.vert_properties)[:, :3]
            P.append((f'bolt {b["n"]}', [(v.astype(np.float32), np.asarray(me.tri_verts))], np.eye(4), v.min(0), v.max(0)))


def split(i):
    """separate pieces of a part (None when it is one piece)"""
    C = [c for m in man(i) for c in m.decompose() if c.volume() > 2]
    if len(C) < 2: return None
    o = []
    for c in C: me = c.to_mesh(); v = np.asarray(me.vert_properties)[:, :3].astype(np.float32); o.append((v, np.asarray(me.tri_verts).astype(np.uint32), round(c.volume())))
    return o


MC = {}
def man(i):
    if i not in MC:
        o = []
        for v, t in P[i][1]:
            me = m3.Mesh(vert_properties=v, tri_verts=t); me.merge()
            try: o.append(m3.Manifold(me).transform(P[i][2][:3, :4]))
            except Exception: pass
        MC[i] = o
    return MC[i]


def near(job):
    i, js = job; o = []
    for j in js:
        g = min((a.min_gap(b, GAP + .01) for a in man(i) for b in man(j)), default=9e9)
        if g <= GAP: o.append(j)
    return i, o


def gapto(job):
    """nearest part of the joined car for a loose group"""
    ids, js = job; best = (99., '', '', None)
    for i in ids:
        for j in js:
            if (np.maximum(P[i][3] - P[j][4], P[j][3] - P[i][4]) > min(best[0], 40.)).any(): continue
            for a in man(i):
                for b in man(j):
                    g = a.min_gap(b, 40.)
                    if g < best[0]: best = (g, P[i][0], P[j][0], np.round((np.maximum(P[i][3], P[j][3]) + np.minimum(P[i][4], P[j][4])) / 2).astype(int).tolist())
    return best


def ends(job):
    """gap between the last 26 mm of a line (with its boot, lug or clamp) and the nearest other part"""
    rid, k, x, d, own, js = job; s = m3.Manifold.sphere(d, 24).translate(tuple(x)); best = (99., ''); E = [q for q in (a ^ s for i in own for a in man(i)) if q.volume() > .1]
    for j in js:
        for b in man(j):
            for a in E:
                g = a.min_gap(b, 40.)
                if g < best[0]: best = (g, P[j][0])
    return rid, k, best, np.round(x).astype(int).tolist()


if __name__ == '__main__':
    t0 = time.time(); prep()
    if '--pieces' in sys.argv:
        with ProcessPoolExecutor(7) as ex: R = list(ex.map(split, range(len(P)), chunksize=8))
        Q = [(P[i], r) for i, r in enumerate(R)]; P.clear()
        for p, r in Q: P.extend([p] if r is None else [(f'{p[0]}#{k + 1} ({w} mm³)', [(v, t)], np.eye(4), v.min(0), v.max(0)) for k, (v, t, w) in enumerate(r)])
    n = len(P); lo = np.array([p[3] for p in P]) - GAP; hi = np.array([p[4] for p in P]) + GAP; J = []
    for i in range(n): c = np.where((lo[i] <= hi).all(1) & (hi[i] >= lo).all(1))[0]; c = c[c > i]; J.append((i, c.tolist()))
    if '--ends' in sys.argv: J = []
    with ProcessPoolExecutor(7) as ex: E = dict(ex.map(near, sorted(J, key=lambda j: -len(j[1])), chunksize=8))
    par = list(range(n)); groups = '--ends' not in sys.argv
    def f(a):
        while par[a] != a: par[a] = par[par[a]]; a = par[a]
        return a
    for i, js in E.items():
        for j in js: par[f(i)] = f(j)
    G = {}; [G.setdefault(f(i) if groups else 0, []).append(i) for i in range(n)]; main_ = 0 if not groups else f(max((i for i in range(n) if P[i][0].split('#')[0] == 'bod.bay'), key=lambda i: float(np.prod(P[i][4] - P[i][3])))); L = [v for k, v in G.items() if k != main_]; mj = [i for i in G[main_] if not P[i][0].startswith('bolt')]
    with ProcessPoolExecutor(7) as ex: W = list(ex.map(gapto, [([i for i in v if not P[i][0].startswith('bolt')] or v, mj) for v in L]))
    print(f'{n} parts and bolts, {len(G[main_])} joined to the body; loose groups: {len(L)}'); [print(f'  {g:5.1f} mm  {a} -> {b} near {x}   group: ' + ', '.join(P[i][0] for i in v[:6])) for v, (g, a, b, x) in sorted(zip(L, W), key=lambda q: -len(q[0]))]
    R = json.load(open(asm.H + '/../reference/routes.json')); K = []; Q_ = {k: v for q in asm.D_.values() for k, v in q.get('routes', {}).items()}
    for rid, r in R.items():
        if rid not in Q_: print('  unused route', rid); continue
        F = np.array(Q_[rid]['F']); X = np.array(r['path'], float) @ F[:3, :3].T + F[:3, 3]; own = [i for i in range(n) if P[i][0] == rid or P[i][0].startswith(rid + '.')]; own = [i for i in own if len(own) == 1 or not P[i][0].endswith(('.L', '.R')) or True]
        R_ = max(26., Q_[rid]['D'] * .75); own = own or [i for i in range(n) if P[i][0].startswith(rid)] or [i for i in range(n) if P[i][0].split('#')[0] == rid.rsplit('.', 1)[0]]  # a branch of the wiring harness
        for s in ((1., -1.) if rid + '.R' in {P[i][0] for i in own} else (1.,)):
            for k, x in ((0, X[0]), (1, X[-1])): x = x * [1, s, 1]; js = [i for i in np.where((np.array([p[3] for p in P]) - 30 <= x).all(1) & (np.array([p[4] for p in P]) + 30 >= x).all(1))[0] if i not in own]; K.append((rid + ('.R' if s < 0 else ''), 'start' if k == 0 else 'end', x, R_, own, js))
    with ProcessPoolExecutor(7) as ex: Q = list(ex.map(ends, K))
    bad = [q for q in Q if q[2][0] > GAP]; print(f'{len(Q)} line ends, {len(bad)} further than {GAP} mm from the next part'); [print(f'  {g:6.1f} mm  {rid} {k} at {x}   next: {w}') for rid, k, (g, w), x in sorted(bad, key=lambda q: -q[2][0])]; print(round(time.time() - t0, 1), 's')
