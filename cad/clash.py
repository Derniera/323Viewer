"""collision check between all parts:  clash.py [min_volume_mm3] [lines] [id-prefix,...] [--seat]
with prefixes: only pairs that contain such a part;  DEPTH=0.7 sets the smallest mean thickness of an overlap that is reported
--seat: small overlaps between parts that belong together are added to reference/seats.json (see trim.py), the others are listed as real errors"""
import sys, os, time, json, numpy as np, manifold3d as m3, asm, trim
from concurrent.futures import ProcessPoolExecutor
P = []; ENDS = {}; SOFT = ('.hose', '.pipe', '.wire', 'cable', '.lead', '.breather', '.vacuum', '.feed', '.accel', '.duct', 'heater', 'abswire', '.boot', '.line_', 'filler', 'evap')  # flexible or pre-bent lines may be fitted to parts of the engine and of the body


def prep():
    D = asm.load(asm.MODS)
    for q in D.values():
        for i, r in q['routes'].items(): F = np.array(r['F']); e = np.array([r['pts'][0], r['pts'][-1]]) @ F[:3, :3].T + F[:3, 3]; ENDS[i] = np.vstack([e, e * [1, -1, 1]])
    for m, q in D.items():
        for p in q['parts']:
            F = p['at'][:3, :4]
            for v, t, mat, *_ in q['geo'][p['geo']]:
                w = v @ F[:, :3].T + F[:, 3]; P.append((p['id'], p['mot'], F, v, t, w.min(0), w.max(0), mat))


def man(i):
    _, _, F, v, t, *_ = P[i]
    try: me = m3.Mesh(vert_properties=v, tri_verts=t); me.merge(); return m3.Manifold(me).transform(F)
    except Exception: pass
    return None


def work(pairs):
    C = {}; o = []
    for i, j in pairs:
        for k in (i, j):
            if k not in C:
                C[k] = man(k)
                if C[k] is None: o.append((-1, P[k][0], 'no closed body', [0, 0, 0], '', 0, k, k, 0, 0))
        if C[i] is None or C[j] is None: continue
        try:
            x = C[i] ^ C[j]; V = x.volume(); d = 2 * V / max(x.surface_area(), 1e-9)
            if V > TH and d > DEP: b = x.bounding_box(); o.append((V, P[i][0], P[j][0], [round((b[a] + b[a + 3]) / 2) for a in range(3)], [round(b[a + 3] - b[a], 1) for a in range(3)], round(d, 1), i, j, C[i].volume(), C[j].volume()))
        except Exception as e: o.append((-1, P[i][0], P[j][0], str(e)[:40], '', 0, i, j, 0, 0))
    return o


def rigid(i, j):
    """do the two bodies keep their position to each other?"""
    a, b = P[i][1] or 'body', P[j][1] or 'body'
    if a == b: return True
    return {a, b} <= {'eng', 'body'} and any(k in P[q][0] for q in (i, j) for k in SOFT)


def at_end(i, j, c):
    """hoses, pipes and cables may only touch other parts where they plug in"""
    for q in (i, j):
        e = ENDS.get(trim.base(P[q][0]))
        if e is not None and np.linalg.norm(e - np.array(c, float), axis=1).min() > 42: return False
    return True


arg = [a for a in sys.argv[1:] if not a.startswith('--')]; SEAT = '--seat' in sys.argv
TH = float(arg[0]) if arg else 150.; DEP = float(os.environ.get('DEPTH', '.15' if SEAT else '.7'))
if __name__ == '__main__':
    ONLY = tuple(arg[2].split(',')) if len(arg) > 2 else None; t0 = time.time(); prep(); lo = np.array([p[5] for p in P]); hi = np.array([p[6] for p in P]); n = len(P); pr = []
    for i in range(n):
        ov = np.minimum(hi[i], hi[i + 1:]) - np.maximum(lo[i], lo[i + 1:]); ok = np.where((ov > .2).all(1))[0] + i + 1
        pr += [(i, int(j)) for j in ok if P[i][0] != P[j][0] and (ONLY is None or P[i][0].startswith(ONLY) or P[j][0].startswith(ONLY))]
    pr.sort(key=lambda q: (-max(len(P[q[0]][4]), len(P[q[1]][4])), q[0] if len(P[q[0]][4]) >= len(P[q[1]][4]) else q[1])); n_ = 24; ch = [pr[a:a + n_] for a in range(0, len(pr), n_)]; print(n, 'bodies', len(pr), 'candidate pairs')
    with ProcessPoolExecutor(7) as ex: R = [x for r in ex.map(work, ch) for x in r]
    if SEAT:
        S = {(a, b): g for a, b, g in (json.load(open(trim.LIST)) if os.path.exists(trim.LIST) else [])}; keep = []; n0 = len(S); no = {(a, b) for a, b in trim.NEVER} | {(b, a) for a, b in trim.NEVER}
        for r in R:
            if r[0] < 0: keep.append(r); continue
            i, j = r[6], r[7]; a, b = trim.base(r[1]), trim.base(r[2]); ha, hb = trim.hard(r[1], [P[i][7]]), trim.hard(r[2], [P[j][7]]); cut_i = ha < hb if abs(ha - hb) > .05 else r[8] < r[9]
            va, vb, h = (r[8], r[9], ha) if cut_i else (r[9], r[8], hb); c1, c2 = (a, b) if cut_i else (b, a); ok = a != b and (a, b) not in no and rigid(i, j) and at_end(i, j, r[3])
            if ok and va > 60 and r[0] < (.35 if h < 2.5 else .07) * va and r[5] <= (3.2 if h < 2.5 else 2.2): S[(c1, c2)] = 0
            elif ok and r[5] <= 4.2 and r[0] < .03 * va: S[(c1, c2)] = 0
            elif ok and r[0] < .03 * vb and r[5] <= 4.2: S[(c2, c1)] = 0  # pin, stud or fitting in a casting: the hole is made to fit
            else: keep.append(r)
        S = {k: g for k, g in S.items() if (k[1], k[0]) not in S or k < (k[1], k[0])}; json.dump(sorted([a, b, g] for (a, b), g in S.items()), open(trim.LIST, 'w'), indent=0); print(len(S) - n0, 'new seats,', len(S), 'in total'); R = keep
    best = {}
    for r in R:
        key = tuple(sorted((r[1], r[2])))
        if key not in best or r[0] > best[key][0]: best[key] = r
    L = sorted(best.values(), key=lambda r: -r[0]); print(len(L), 'clashes >', TH, 'mm3 in', round(time.time() - t0, 1), 's')
    for r in L[:int(arg[1]) if len(arg) > 1 else 90]: print(f'{r[0]:8.0f} {r[5]:5.1f}  {r[1]:21s} {r[2]:21s} {r[3]} {r[4]}')
