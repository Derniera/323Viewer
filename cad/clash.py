"""collision check between all parts:  clash.py [min_volume_mm3]"""
import sys, time, numpy as np, manifold3d as m3, asm
from concurrent.futures import ProcessPoolExecutor
IGN = [('eng.', 'eng.valve'), ('gbx.gear', 'gbx.'), ('gbx.input', 'gbx.'), ('gbx.output', 'gbx.')]
P = []


def prep():
    D = asm.load(asm.MODS)
    for m, q in D.items():
        for p in q['parts']:
            F = p['at'][:3, :4]
            for v, t, mat, *_ in q['geo'][p['geo']]:
                w = v @ F[:, :3].T + F[:, 3]; P.append((p['id'], p['sys'], F, v, t, w.min(0), w.max(0), mat))


def man(i):
    _, _, F, v, t, *_ = P[i]; me = m3.Mesh(vert_properties=v, tri_verts=t); me.merge(); return m3.Manifold(me).transform(F)


def work(pairs):
    C = {}; o = []
    for i, j in pairs:
        for k in (i, j):
            if k not in C: C[k] = man(k)
        try:
            x = C[i] ^ C[j]; V = x.volume()
            if V > TH: b = x.bounding_box(); o.append((V, P[i][0], P[j][0], [round((b[a] + b[a + 3]) / 2) for a in range(3)], [round(b[a + 3] - b[a], 1) for a in range(3)]))
        except Exception as e: o.append((-1, P[i][0], P[j][0], str(e)[:40], ''))
    return o


TH = float(sys.argv[1]) if len(sys.argv) > 1 else 150.
if __name__ == '__main__':
    t0 = time.time(); prep(); lo = np.array([p[5] for p in P]); hi = np.array([p[6] for p in P]); n = len(P); pr = []
    for i in range(n):
        ov = np.minimum(hi[i], hi[i + 1:]) - np.maximum(lo[i], lo[i + 1:]); ok = np.where((ov > .6).all(1))[0] + i + 1
        pr += [(i, int(j)) for j in ok if P[i][0] != P[j][0]]
    pr.sort(); k = 6; ch = [pr[a::k * 4] for a in range(k * 4)]; print(len(P), 'bodies', len(pr), 'candidate pairs')
    with ProcessPoolExecutor(k) as ex: R = [x for r in ex.map(work, ch) for x in r]
    best = {}
    for r in R:
        key = tuple(sorted((r[1], r[2]))); 
        if key not in best or r[0] > best[key][0]: best[key] = r
    L = sorted(best.values(), key=lambda r: -r[0]); print(len(L), 'clashes >', TH, 'mm3 in', round(time.time() - t0, 1), 's')
    for r in L[:int(sys.argv[2]) if len(sys.argv) > 2 else 90]: print(f'{r[0]:9.0f}  {r[1]:22s} {r[2]:22s} at {r[3]} size {r[4]}')
