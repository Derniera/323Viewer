"""check of every bolt, nut and screw:   bolts.py [part of the name ...]
  seat     head or nut face that touches nothing
  thread   screw end with no thread, nut or weld nut around it
  head     head or nut that runs into another part
  hole     shank that goes through a part without a hole
  double   two fasteners in the same place
bolts.py --drill   finds every place where a shank or a head goes into a part and writes the holes and spot faces to reference/drills.json;
                   trim.py cuts them into the parts. Run it after bolts or brackets were moved (after weld.py)."""
import sys, re, json, time, numpy as np, manifold3d as m3, asm, fasteners, trim
from concurrent.futures import ProcessPoolExecutor
P, B, MC = [], [], {}
SKIP = ('.hose', '.pipe', 'rackpipe', '.wire', 'cable', '.lead', '.line_', '.belt', 'timingbelt', 'fuel.filler', '.breather', 'heater', '.duct', 'cool.thermostat', 'whl.')  # never drilled: these have to be moved


def prep(drill=True):
    D = asm.load(asm.MODS, drill=drill)
    for q in D.values():
        for p in q['parts']: V = np.vstack([b[0] for b in q['geo'][p['geo']]]) @ p['at'][:3, :3].T + p['at'][:3, 3]; P.append((p['id'], [(b[0], b[1]) for b in q['geo'][p['geo']]], p['at'], V.min(0), V.max(0), p['geo'].split('~')[0]))
        B.extend(q['bolts'])


def man(i):
    if i not in MC:
        MC[i] = []
        for v, t in P[i][1]: me = m3.Mesh(vert_properties=v, tri_verts=t); me.merge(); MC[i].append(m3.Manifold(me).transform(P[i][2][:3, :4]))
    return MC[i]


def solid(b): return m3.Manifold.batch_boolean([s.m for s, _ in fasteners.get(b['spec'])[0]], m3.OpType.Add)
def thick(m): a = m.surface_area(); return 2 * m.volume() / a if a > 1e-6 else 0.


def one(k):
    b = B[k]; i = fasteners.info(b['spec']); kind = re.match('[A-Z]+', b['spec']).group(); F = b['at']; x, u = F[:3, 3], F[:3, 2]; L = float(i.get('length') or 0); q = re.search(r'\d+(\.\d+)?', i.get('thread') or ''); d = float(q.group()) if q else 3.; h = float(i.get('head') or 1.6 * d); o = []
    lo, hi = np.minimum(x - u * d, x + u * L) - h, np.maximum(x - u * d, x + u * L) + h; near = [j for j in range(len(P)) if (P[j][3] < hi).all() and (P[j][4] > lo).all()]
    m = solid(b); at = lambda s: s.transform(F[:3, :4]); hd = at(m.trim_by_plane((0, 0, -1), .03))
    if kind != 'ST':
        ring = at(m3.Manifold.cylinder(.6, h * .51, h * .51, 24) if kind != 'WD' else m3.Manifold.cylinder(.6, d * .75, d * .75, 24)); g = min(((min(ring.min_gap(s, 30) for s in man(j)), P[j][0]) for j in near), default=(99., '-'))
        if g[0] > 1. and kind != 'CP': o.append(('seat', g[0], g[1]))
        for j in near:
            for s in man(j):
                c = hd ^ s; v = c.volume()
                if kind == 'FN' and 'pipe' in P[j][0]: continue  # the pipe ends in its flare nut
                if v > (12 if kind != 'WD' else .2 * hd.volume()) and thick(c) > .6: o.append(('head', v, P[j][0]))
    if L > 4 and kind != 'CP':
        r = (d - 1.3 * float(re.search(r'× ([\d.]+)', i['thread']).group(1))) / 2 - .35 if '×' in (i.get('thread') or '') else d / 2 - .4; core = at(m3.Manifold.cylinder(L - .8, r, r, 16).translate((0, 0, .4)))
        for j in near:
            for s in man(j):
                c = core ^ s; v = c.volume()
                if v > 8 and thick(c) > .5: o.append(('hole', v, P[j][0]))
        if kind not in ('SH', 'BJ'):
            t = at(m3.Manifold.cylinder(L * .5, d / 2 + .8, d / 2 + .8, 16).translate((0, 0, L * .48))); g = min(((min(t.min_gap(s, 40) for s in man(j)), P[j][0]) for j in near), default=(99., '-')); o.append(('thread', g[0], g[1])) if g[0] > .9 else 0
    return k, o


def pieces(m, x, u):
    """extent of every piece of m along the bolt axis"""
    o = []
    for c in m.decompose():
        if c.volume() < 1.5: continue
        w = (np.asarray(c.to_mesh().vert_properties)[:, :3] - x) @ u; o.append((float(w.min()), float(w.max())))
    return o


def drill(a):
    """holes for one bolt -> [(part, body, start, direction, diameter, length, label)]"""
    k, nuts = a; b = B[k]; i = fasteners.info(b['spec']); kind = re.match('[A-Z]+', b['spec']).group(); F = b['at']; x, u = F[:3, 3], F[:3, 2]; L = float(i.get('length') or 0); q = re.search(r'\d+(\.\d+)?', i.get('thread') or ''); d = float(q.group()) if q else 3.; h = float(i.get('head') or 1.6 * d); o = []
    if kind in ('CP', 'WA'): return o
    p = float(re.search(r'× ([\d.]+)', i['thread']).group(1)) if '×' in (i.get('thread') or '') else 1.; lo, hi = np.minimum(x - u * d, x + u * L) - h, np.maximum(x - u * d, x + u * L) + h
    near = [j for j in range(len(P)) if (P[j][3] < hi).all() and (P[j][4] > lo).all() and not any(s in P[j][0] for s in SKIP)]; m = solid(b); at = lambda s: s.transform(F[:3, :4]); hd = at(m.trim_by_plane((0, 0, -1), .03)); hv = hd.volume(); hb = m.trim_by_plane((0, 0, -1), .03).bounding_box()
    if kind not in ('ST', 'WD') and hv > 0:
        for j in near:
            for nb, s in enumerate(man(j)):
                c = hd ^ s; v = c.volume()
                if 8 < v < (1.1 if P[j][0].startswith('gbx.case') else .75 if P[j][0].startswith(('gbx.bell', 'eng.psbracket', 'eng.camcap', 'eng.altarm')) else .45) * hv and thick(c) > .3: D_ = 2 * max(hb[3], -hb[0]) + 1.6; o.append((P[j][5], j, nb, x.tolist(), (-u).tolist(), round(D_, 2), round(-hb[2] + (30 if P[j][0].startswith('gbx.case') else 6), 2), 'spot face'))
    if L > 4:
        core = at(m3.Manifold.cylinder(L - .4, (d - 1.3 * p) / 2 - .3, (d - 1.3 * p) / 2 - .3, 16).translate((0, 0, .2))); wall = at(m3.Manifold.cylinder(L, d / 2 + 1.3, d / 2 + 1.3, 20) - m3.Manifold.cylinder(L + 2, d / 2 + .1, d / 2 + .1, 20).translate((0, 0, -1))); W = {}
        for j in near:
            for nb, s in enumerate(man(j)):
                for r in pieces(wall ^ s, x, u): W.setdefault((j, nb), []).append(r)
        A_ = [(r, j) for j, v in W.items() for r in v]
        if not A_: return o
        if kind == 'ST': n0 = np.mean(nuts) if nuts else 0.; tap = max(A_, key=lambda q: abs((q[0][0] + q[0][1]) / 2 - n0))[1]; tap = tap if nuts or True else None
        else: tap = None if nuts else max(A_, key=lambda q: q[0][1])[1]
        for j in near:
            for nb, s in enumerate(man(j)):
                c = core ^ s
                if c.volume() < 4 or thick(c) < .25: continue
                for s0, s1 in pieces(c, x, u):
                    t = (j, nb) == tap; D_ = d - p if t else d + (.5 if d < 5.5 else .7 if d < 9 else 1.); s0, s1 = max(s0 - 1.5, -.4 if kind != 'ST' else -2.), min(s1 + 1.5, L + (2.5 * p if t else 3.))
                    o.append((P[j][5], j, nb, (x + u * s0).tolist(), u.tolist(), round(D_, 2), round(s1 - s0, 2), (f'M{d:g}x{p:g} thread' if t else f'hole for M{d:g}') if 'M' in (i.get('thread') or '') else f'hole {D_:.1f}'))
    return o


def hold(a):
    """which parts a fastener belongs to -> ([under the head], [threaded into], [passed through]) as part numbers"""
    k, nuts = a; b = B[k]; i = fasteners.info(b['spec']); kind = re.match('[A-Z]+', b['spec']).group(); F = b['at']; x, u = F[:3, 3], F[:3, 2]; L = float(i.get('length') or 0); q = re.search(r'\d+(\.\d+)?', i.get('thread') or ''); d = float(q.group()) if q else 3.; h = float(i.get('head') or 1.6 * d)
    lo, hi = np.minimum(x - u * d, x + u * L) - h, np.maximum(x - u * d, x + u * L) + h; near = [j for j in range(len(P)) if (P[j][3] < hi).all() and (P[j][4] > lo).all()]; at = lambda s: s.transform(F[:3, :4]); seat = []; W = []
    if kind != 'ST': r = d * .75 if kind == 'WD' else h * .51; ring = at(m3.Manifold.cylinder(.6, r, r, 24)); g = sorted((min(ring.min_gap(s, 20) for s in man(j)), j) for j in near); seat = [j for v, j in g if v < .7] or [j for v, j in g[:1] if v < 6]
    if L > 4:
        wall = at(m3.Manifold.cylinder(L, d / 2 + 1.3, d / 2 + 1.3, 20) - m3.Manifold.cylinder(L + 2, d / 2 - .5, d / 2 - .5, 20).translate((0, 0, -1)))
        for j in near:
            r = [q for s in man(j) for q in pieces(wall ^ s, x, u)]
            if r: W.append((min(q[0] for q in r), max(q[1] for q in r), j))
    if not W: return seat, [], []
    if kind == 'ST': n0 = np.mean(nuts) if nuts else 0.; tap = max(W, key=lambda q: abs((q[0] + q[1]) / 2 - n0))[2]
    else: tap = None if nuts else max(W, key=lambda q: q[1])[2]
    return [j for j in seat if j != tap or len(seat) == 1], [] if tap is None else [tap], sorted({q[2] for q in W} - set(seat) - {tap})


def holds():
    """hold() for all bolts in the order of the model; stored in build/ until something changes"""
    prep(); f = asm.os.path.join(asm.B, 'holds.json'); import hashlib; g = hashlib.md5(open(__file__, 'rb').read())
    for p in P: g.update(p[0].encode() + b''.join(v.tobytes()[::97] for v, _ in p[1]) + p[2].tobytes())
    for b in B: g.update(b['spec'].encode() + b['at'].tobytes())
    g = g.hexdigest(); o = json.load(open(f)) if asm.os.path.exists(f) else {}
    if o.get('key') != g:
        nut = nuts_()
        with ProcessPoolExecutor(7) as ex: o = dict(key=g, h=list(ex.map(hold, [(k, nut(k)) for k in range(len(B))], chunksize=8)))
        json.dump(o, open(f, 'w'))
    return o['h']


def nuts_():
    X = np.array([b['at'][:3, 3] for b in B]); U = np.array([b['at'][:3, 2] for b in B]); LN = [float(fasteners.info(b['spec']).get('length') or 0) for b in B]; N = [k for k in range(len(B)) if re.match('(N|WD)', B[k]['spec'])]
    def nut(k):  # nuts and weld nuts on this shank
        w = X[N] - X[k]; s = w @ U[k]; r = np.linalg.norm(w - s[:, None] * U[k], axis=1); return [float(a) for a, b in zip(s, r) if -4 < a < LN[k] + 14 and b < 3]
    return nut


def write(ex, nut):
    R = {}; N = 0
    for r in ex.map(drill, [(k, nut(k)) for k in range(len(B))], chunksize=8):
        for g, j, nb, p, u, D_, L_, lab in r:
            I = np.linalg.inv(P[j][2]); q = (I[:3, :3] @ np.array(p) + I[:3, 3]).round(2).tolist(); w = (I[:3, :3] @ np.array(u)).round(4).tolist(); e = [nb, *q, *w, D_, L_, lab]; V = R.setdefault(g, [])
            if not any(z[0] == nb and z[-1] == lab and np.abs(np.array(z[1:7]) - np.array(e[1:7])).max() < .15 for z in V): V.append(e); N += 1
    json.dump({g: sorted(v, key=lambda z: (z[0], z[1], z[2], z[3])) for g, v in sorted(R.items())}, open(trim.DRILL, 'w'), separators=(',', ':')); print(N, 'holes and spot faces in', len(R), 'parts')


def pair(a):
    i, j = a; f = lambda b: solid(b).transform(b['at'][:3, :4]); c = f(B[i]) ^ f(B[j]); return i, j, c.volume(), thick(c)


if __name__ == '__main__':
    t0 = time.time(); DR_ = '--drill' in sys.argv; prep(not DR_); only = [a.lower() for a in sys.argv[1:] if a != '--drill']; K = [k for k in range(len(B)) if not only or any(a in B[k]['n'].lower() for a in only)]; X = np.array([b['at'][:3, 3] for b in B]); U = np.array([b['at'][:3, 2] for b in B]); LN = np.array([float(fasteners.info(b['spec']).get('length') or 0) for b in B])
    nut = nuts_()
    if DR_:
        with ProcessPoolExecutor(7) as ex: write(ex, nut)
        print(round(time.time() - t0, 1), 's'); sys.exit()
    from scipy.spatial import cKDTree
    PR = [(i, j) for i, j in cKDTree(X + U * LN[:, None] * .5).query_pairs(75) if (i in K or j in K)]
    with ProcessPoolExecutor(7) as ex: R = list(ex.map(one, K, chunksize=10)); Q = [r for r in ex.map(pair, PR, chunksize=80) if r[2] > 10 and r[3] > .5]
    S = {}
    for k, o in R:
        for w, v, p in o:
            if w == 'thread' and nut(k): continue
            S.setdefault((w, B[k]['n'], B[k]['spec']), []).append((v, p, X[k].round().astype(int).tolist()))
    unit = dict(seat='mm to', thread='mm to', head='mm³ in', hole='mm³ in')
    for w in ('seat', 'thread', 'head', 'hole'):
        L_ = sorted([(k, v) for k, v in S.items() if k[0] == w], key=lambda q: -max(a[0] for a in q[1])); print(f'{w}: {sum(len(v) for _, v in L_)}'); [print(f'  {k[1][:46]:46s} {k[2]:9s} x{len(v):<2d} {max(v)[0]:7.1f} {unit[w]} {", ".join(sorted({a[1] for a in v}))[:60]:60s} at {max(v)[2]}') for k, v in L_]
    print('double:', len(Q)); [print(f'  {B[i]["n"][:40]} / {B[j]["n"][:40]}  {v:.0f} mm³ at {X[i].round().astype(int).tolist()}') for i, j, v, _ in Q]; print(len(K), 'fasteners', round(time.time() - t0, 1), 's')
