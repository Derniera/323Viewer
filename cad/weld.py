"""weld nuts of the body: finds every bolt that ends in thin sheet metal and stores a nut behind the sheet -> reference/weldnuts.json
Run after changes to bolts or brackets:   weld.py          (asm.load adds the stored nuts to the model)"""
import os, sys, re, json, time, numpy as np, manifold3d as m3, asm, fasteners
from concurrent.futures import ProcessPoolExecutor
OUT = os.path.join(asm.H, '..', 'reference', 'weldnuts.json'); P, B, MC = [], [], {}


def prep():
    D = asm.load(asm.MODS, weld=False, drill=False)
    for q in D.values():
        for p in q['parts']: V = np.vstack([b[0] for b in q['geo'][p['geo']]]) @ p['at'][:3, :3].T + p['at'][:3, 3]; P.append((p['id'], [(b[0], b[1]) for b in q['geo'][p['geo']]], p['at'], V.min(0), V.max(0)))
        B.extend(q['bolts'])


def man(i):
    if i not in MC:
        MC[i] = []
        for v, t in P[i][1]: me = m3.Mesh(vert_properties=v, tri_verts=t); me.merge(); MC[i].append(m3.Manifold(me).transform(P[i][2][:3, :4]))
    return MC[i]


def layers(k, back=2.):
    """(from, to, part) of the material around the shank of bolt k, measured from its seat"""
    b = B[k]; i = fasteners.info(b['spec']); L = float(i.get('length') or 0); d = float(re.search(r'\d+(\.\d+)?', i['thread']).group()); F = b['at']; o = []; a, e = -back, L + 4.
    for j in range(len(P)):
        if (P[j][3] - L - 12 > F[:3, 3]).any() or (P[j][4] + L + 12 < F[:3, 3]).any(): continue
        T = []
        for m in man(j):
            for w in np.linspace(0, 2 * np.pi, 8, endpoint=False) + .13:
                p = F[:3, 3] + (F[:3, 0] * np.cos(w) + F[:3, 1] * np.sin(w)) * (d / 2 + 1.); H = sorted(a + (e - a) * x.distance for x in m.ray_cast(tuple(p + F[:3, 2] * a), tuple(p + F[:3, 2] * e)))
                if len(H) % 2: H.append(e)
                T += [(H[n], H[n + 1]) for n in range(0, len(H), 2)]
        T.sort(); G = []
        for t in T:
            if G and t[0] < G[-1][-1][1] + .8: G[-1].append(t)
            else: G.append([t])
        end = lambda v: float(max(v) if max(v) - np.median(v) < 9 else np.median(v)); o += [(float(np.median([t[0] for t in g])), end([t[1] for t in g]), P[j][0], len(g)) for g in G if len(g) >= 4]
    return sorted(o), L, d


def one(k):
    b = B[k]; s = b['spec']
    if not re.match(r'(FB|HB|SC)\d', s): return None
    o, L, d = layers(k); o = [q for q in o if q[1] > .3]
    if len(o) < 2: return None
    a, e, who, n = o[0]
    for q in o[1:]:
        if q[0] < e + 5.: a, e, who = (q[0], q[1], q[2]) if q[1] > e else (a, e, who)
    if e > L - .3 * d or e - a > .8 * d or not who.startswith(('bod.', 'shl.', 'xm.', 'rxm.', 'mnt.', 'farm.bracket', 'fuel.tank', 'cool.sealboard')): return None  # reaches its thread, or has none behind
    x = b['at'][:3, 3] + b['at'][:3, 2] * (e + .05); F = np.eye(4); F[:3, 0] = b['at'][:3, 0]; F[:3, 2] = -b['at'][:3, 2]; F[:3, 1] = np.cross(F[:3, 2], F[:3, 0]); F[:3, 3] = x; return k, f'WD{d:g}', F.round(4).tolist(), who


if __name__ == '__main__':
    t = time.time(); prep(); N = [b['at'][:3, 3] for b in B if b['spec'].startswith('N')]
    with ProcessPoolExecutor(7) as ex: R = [r for r in ex.map(one, range(len(B)), chunksize=12) if r]
    R = [r for r in R if not any(np.linalg.norm(np.array(r[2])[:3, 3] - n) < 9 for n in N)]
    json.dump([dict(spec=s, at=F, sys=B[k]['sys'], mot=B[k]['mot'], bolt=B[k]['n'], part=w) for k, s, F, w in R], open(OUT, 'w'), separators=(',', ':'))
    c = {}; [c.setdefault((B[k]['n'], s), []).append(w) for k, s, F, w in R]; print(len(R), 'weld nuts', round(time.time() - t, 1), 's'); [print(f'  {n[:44]:44s} {s:5s} x{len(w)}  behind {sorted(set(w))}') for (n, s), w in sorted(c.items())]
