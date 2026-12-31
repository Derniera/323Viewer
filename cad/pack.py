"""pack the built CAD modules for the browser viewer -> viewer/data/*.js (gzip + base64, works from file://)"""
import sys, os, json, gzip, base64, time, re, numpy as np, manifold3d as m3
from concurrent.futures import ProcessPoolExecutor
from numba import njit
import asm, layout as L
from dims import DIM
OUT = os.path.join(asm.H, '..', 'viewer', 'data'); RHO = dict(iron=7.2, steel=7.85, alu=2.7, rubber=1.2, plastic=1.1, paint=7.85, zinc=7.85, copper=8.9, brass=8.5, belt=1.2, gasket=2.2, ceramic=2.6, rust=7.85, pad=2.6, clutch=2.2, lead=11.3, paper=.6, foam=.05, body=7.85, glass=2.5, lens=1.19, mirror=2.5, plate=1.2)


@njit(cache=True)
def corner_normals(V, F, cosc):
    n = len(V); m = len(F); FN = np.zeros((m, 3)); AN = np.zeros((m, 3)); cnt = np.zeros(n + 1, np.int64)
    for i in range(m):
        a, b, c = V[F[i, 0]], V[F[i, 1]], V[F[i, 2]]; u = b - a; v = c - a; w = np.array([u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]); l = np.sqrt((w * w).sum())
        if l > 1e-12: FN[i] = w / l
        P = (a, b, c)
        for k in range(3):
            p, q, r = P[k], P[(k + 1) % 3], P[(k + 2) % 3]; x = q - p; y = r - p; d = np.sqrt((x * x).sum() * (y * y).sum()); AN[i, k] = np.arccos(max(-1., min(1., (x * y).sum() / d))) if d > 1e-12 else 0.
            cnt[F[i, k] + 1] += 1
    st = np.cumsum(cnt); pos = st[:-1].copy(); inc = np.zeros(3 * m, np.int64)
    for i in range(m):
        for k in range(3): v = F[i, k]; inc[pos[v]] = i * 3 + k; pos[v] += 1
    N = np.zeros((m, 3, 3))
    for i in range(m):
        for k in range(3):
            v = F[i, k]; s = np.zeros(3)
            for t in range(st[v], st[v + 1]):
                g = inc[t] // 3; c = inc[t] % 3
                if FN[g, 0] * FN[i, 0] + FN[g, 1] * FN[i, 1] + FN[g, 2] * FN[i, 2] > cosc: s += FN[g] * AN[g, c]
            l = np.sqrt((s * s).sum()); N[i, k] = s / l if l > 1e-9 else FN[i]
    return N


def transfer(v, f, v0, f0, c0):
    """corner normals of a trimmed panel, looked up on the panel before trimming"""
    from shellgeo import _closest; from scipy.spatial import cKDTree
    V0 = v0[f0].astype(float); n0 = np.cross(V0[:, 1] - V0[:, 0], V0[:, 2] - V0[:, 0]); n0 /= np.maximum(np.linalg.norm(n0, axis=1), 1e-12)[:, None]; P = v[f].astype(float); n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]); n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
    k = cKDTree(V0.mean(1)).query(P.mean(1), k=24)[1]; ok = (n0[k] * n[:, None]).sum(2) > .97; k = np.where(ok, k, k[np.arange(len(k)), ok.argmax(1)][:, None]); out = np.zeros((len(f), 3, 3))
    for a in range(3): Q, d, t, w = _closest(P[:, a] * .98 + P.mean(1) * .02, V0, k); good = ok.any(1) & (d < .2); out[good, a] = (c0[t[good]].astype(float) / 32767 * w[good][..., None]).sum(1)
    return out


def geom(job):
    """-> (pos bbox, quantised vertices u16x4 (4th: bend weight), normals i8x4 or i16x4 (4th: occlusion), index bytes, u32?, ntri, volume, vertices, fine normals?)"""
    v, f, mat, tree, big, mc, fine, flex = job; v = v.astype(np.float64); cn = None
    if fine:
        if fine[0] == 'cn': cn = fine[1].astype(float) / 32767
        elif fine[0] == 'raw': cn = transfer(v, f, *fine[1:])
    elif big and (tree is None and len(f) > 6000 or len(f) > 3000 and flex is not None and isinstance(flex[0], str)):
        me = m3.Mesh(vert_properties=v.astype(np.float32), tri_verts=f); me.merge(); m = m3.Manifold(me); d = np.linalg.norm(v.max(0) - v.min(0)); tol = min(.45, .0009 * d) if tree is None else .07
        for _ in range(5 if len(f) > 60000 else 3):
            q = m.simplify(tol)
            if q.num_tri() < TRIM(len(f)): m = q; break
            m = q; tol *= 1.45
        me = m.to_mesh(); v = np.asarray(me.vert_properties)[:, :3].astype(np.float64); f = np.asarray(me.tri_verts)
    if mc:
        k_ = machined(v, f, mc[0], mc[1]); f = f[k_] if len(mc) == 3 else f[~k_]
        if len(f) == 0: f = np.zeros((1, 3), np.int64) + [0, 1, 2]
    # weld
    lo, hi = v.min(0), v.max(0); ext = np.maximum(hi - lo, 1e-3); qv = np.round((v - lo) / ext * 65535).astype(np.int64); key, inv = np.unique(qv, axis=0, return_inverse=True); inv = inv.ravel(); f = inv[f]; g_ = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2]); f = f[g_]
    P = key / 65535 * ext + lo; N = corner_normals(P, f.astype(np.int64), np.cos(np.radians(46 if tree is None else 34)))
    if cn is not None:
        c_ = cn[g_]; l = np.linalg.norm(c_, axis=2); k_ = l > .5; c_ = c_ / np.maximum(l, 1e-6)[..., None]; x = P[f]; fn = np.cross(x[:, 1] - x[:, 0], x[:, 2] - x[:, 0]); fn /= np.maximum(np.linalg.norm(fn, axis=1), 1e-12)[:, None]; dt = lambda q: (q * fn[:, None]).sum(2)
        m_ = c_ * [1, -1, 1]; w_ = np.linalg.norm(np.cross(x[:, 1] - x[:, 0], x[:, 2] - x[:, 0]), axis=1)[:, None] * k_; c_ = m_ if (dt(m_) * w_).sum() > (dt(c_) * w_).sum() else c_; k_ &= dt(c_) > .5; N[k_] = c_[k_]  # right-hand panels are mirror images: their normals have to be mirrored too, decided for the whole panel
    q_ = 4095 if fine else 127; qn = np.clip(np.round(N.reshape(-1, 3) * q_), -q_, q_).astype(np.int64); vi = f.ravel(); c = np.c_[vi, qn]; B_ = 2 * q_ + 2; h = ((c[:, 0] * B_ + c[:, 1] + q_) * B_ + c[:, 2] + q_) * B_ + c[:, 3] + q_; _, first, idx = np.unique(h, return_index=True, return_inverse=True); idx = idx.ravel()
    # reorder vertices by first use (better cache behaviour and compression)
    o = np.full(len(first), -1, np.int64); u, fu = np.unique(idx, return_index=True); order = u[np.argsort(fu)]; o[order] = np.arange(len(order)); idx = o[idx]; first = first[order]
    vp = np.zeros((len(first), 4), np.uint16); vp[:, :3] = key[c[first, 0]]; vn = np.zeros((len(first), 4), np.int16 if fine else np.int8); vn[:, :3] = c[first, 1:] * (8 if fine else 1)
    if flex and not isinstance(flex[0], str): import poses; F, path, u01 = flex; w = P[c[first, 0]] @ F[:3, :3].T + F[:3, 3]; vp[:, 3] = np.round(np.clip(poses.path_weight(w, path, u01), 0, 1.25) / 1.25 * 65535)
    big32 = len(first) > 65535; ib = idx.astype(np.uint32 if big32 else np.uint16).tobytes(); x = P[f]; vol = float(np.einsum('ij,ij->i', x[:, 0], np.cross(x[:, 1], x[:, 2])).sum() / 6)
    return [*np.round(lo, 4).tolist(), *np.round(ext, 4).tolist()], vp.tobytes(), vn.tobytes(), ib, big32, len(f), vol, len(first), bool(fine)


def nrm(b, fine): return np.frombuffer(b, np.int16).reshape(-1, 4) / 32760. if fine else np.frombuffer(b, np.int8).reshape(-1, 4) / 127.


def version():
    """label in the viewer: the file VERSION; after its tag also the number of changes since, from git"""
    import subprocess; v = open(os.path.join(asm.H, '..', 'VERSION')).read().strip()
    try: d = subprocess.run(['git', 'describe', '--tags'], cwd=asm.H, capture_output=True, text=True, timeout=10).stdout.strip()
    except Exception: d = ''
    return d if d.startswith(v + '-') else v


AOS = {}


def aow(job):
    """occlusion of one body in the assembled car (0..127)"""
    k, F, seed = job; sc = AOS['vis'][1] if k in AOS['inner'] else AOS['sc']; P, N = AOS['pn'][k]; soft = k in AOS['fine']; w = P @ F[:3, :3].T + F[:3, 3]; n = N @ F[:3, :3].T; rng = np.random.default_rng(seed); o = np.zeros(len(w)); R_ = 64 if soft else 28; O = (w + n * .35).astype(np.float32); far = (w + n * 7.).astype(np.float32); o2 = np.zeros(len(w))
    for i in range(R_):
        d = rng.normal(size=w.shape); d /= np.linalg.norm(d, axis=1)[:, None]; d = n * 1.02 + d; d /= np.linalg.norm(d, axis=1)[:, None]; q = sc.run(O, d.astype(np.float32), output=1); t = q['tfar']; o += np.where(q['primID'] >= 0, np.clip(1 - t / 260., 0, 1) ** 1.2, 0)
        if soft: q = sc.run(far, d.astype(np.float32), output=1); o2 += np.where(q['primID'] >= 0, np.clip(1 - q['tfar'] / 260., 0, 1) ** 1.2, 0)
    if soft: o = np.minimum(o, o2)  # what lies directly on an outer panel (seals, mouldings) casts no wide shadow on it
    if soft: o = smooth_(o, P, N, AOS['tt'][k])
    return k, np.clip((1 - .92 * o / R_) * 127, 6, 127).astype(np.int8)


def smooth_(o, P, N, T_, n=5):
    """evens out the sampling noise on the large outer panels: average over neighbours that face the same way"""
    u, i = np.unique(np.round(P * 100).astype(np.int64), axis=0, return_inverse=True); i = i.ravel(); e = np.vstack([T_[:, [0, 1]], T_[:, [1, 2]], T_[:, [2, 0]]]); e = np.vstack([e, e[:, ::-1]])
    # copies of a vertex with nearly the same normal count as one
    s = np.argsort(i, kind='stable'); a, b = s[:-1], s[1:]; q = (i[a] == i[b]) & ((N[a] * N[b]).sum(1) > .9); e = np.vstack([e, np.c_[a[q], b[q]], np.c_[b[q], a[q]]])
    e = e[(N[e[:, 0]] * N[e[:, 1]]).sum(1) > .8]; w = 1 / (np.linalg.norm(P[e[:, 0]] - P[e[:, 1]], axis=1) + 2.); W = np.bincount(e[:, 0], w, len(o)); g = W > 0
    # the folded edge of a panel lies under seals and in gaps: it must not pull dark spikes into the visible face
    c = np.bincount(i); m = np.stack([np.bincount(i, N[:, k]) for k in range(3)], 1) / c[:, None]; edge = (np.linalg.norm(m, axis=1) < .97)[i]; q = w * ~edge[e[:, 1]]; Q = np.bincount(e[:, 0], q, len(o)); o = np.where(edge & (Q > 0), np.minimum(o, np.bincount(e[:, 0], q * o[e[:, 1]], len(o)) / np.maximum(Q, 1e-9)), o)
    for _ in range(n): m = np.bincount(e[:, 0], w * o[e[:, 1]], len(o)); o = np.where(g, .35 * o + .65 * m / np.maximum(W, 1e-9), o)
    return o


MACH = dict(iron_paint='iron_mach', iron_cast='steel', iron_raw='iron_mach', alu_cast='alu_mach', iron_exh='steel_dark', alu_cover='alu_mach')


def machined(v, f, planes, fs):
    """triangles lying on machined planes or in machined bores"""
    P = v[f]; n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]); n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]; o = np.zeros(len(f), bool)
    for a, off in planes or []: a = np.asarray(a, float); o |= (n @ a > .995) & (np.abs(P @ a - off) < .55).all(1)
    for q in fs:
        if not q[0] or q[7] < 4 or q[8] < 1: continue
        c, a, r = np.asarray(q[1:4], float), np.asarray(q[4:7], float), q[7] / 2; w = P - c; t = w @ a; d = np.linalg.norm(w - t[..., None] * a, axis=2); o |= (np.abs(d - r) < .12 + min(r * .02, .4)).all(1) & (t > -.7).all(1) & (t < q[8] + .7).all(1) & (np.abs(n @ a) < .2)
        o |= (d < r + .4).all(1) & (np.abs(n @ a) > .995) & ((np.abs(t) < .3).all(1) | (np.abs(t - q[8]) < .3).all(1))  # flat seats
    return o


def TRIM(n): return n * .45 if n > 40000 else n * .6


def feats(fs):
    """unique measurable cylinders"""
    o = {}; 
    for q in fs:
        d, l = q[7], q[8]
        if d < 2.2 or l < .8: continue
        p = np.round(q[1:4], 1); a = np.round(q[4:7], 3); k = (int(q[0]), *p, round(d, 1)); 
        if k in o and len(o[k][-1]) >= len(q[9]): continue
        o[k] = [int(q[0]), *[float(x) for x in np.round(q[1:4], 2)], *[float(x) for x in a], round(float(d), 2), round(float(l), 1), q[9]]
    r = sorted(o.values(), key=lambda q: -(len(q[-1]) > 0) * 1000 - q[7]); return r[:70]


CLEAR = ('plastic_clear', 'glass', 'lens')
ND = 96
def dirs():
    k = np.arange(ND) + .5; z = 1 - 2 * k / ND; a = k * np.pi * (3 - np.sqrt(5)); r = np.sqrt(1 - z * z); return np.c_[r * np.cos(a), r * np.sin(a), z]


def seen(job):
    """from which directions can a part be seen: one bit per direction, for four states (body closed, a panel open, outer body off, frame off too)"""
    n, bodies = job; X = [(AOS['pn'][k][0][AOS['tt'][k]] @ F[:3, :3].T + F[:3, 3]) for k, F in bodies]; T_ = np.vstack(X); c = np.cross(T_[:, 1] - T_[:, 0], T_[:, 2] - T_[:, 0]); a = np.linalg.norm(c, axis=1); fl = -1. if np.linalg.det(bodies[0][1][:3, :3]) < 0 else 1.
    m = int(np.clip(a.sum() / 2 / 70., 260, 2600)); rng = np.random.default_rng(n); i = rng.choice(len(T_), m, p=a / a.sum()); u, v = rng.random(m), rng.random(m); f = u + v > 1; u[f], v[f] = 1 - u[f], 1 - v[f]; P = T_[i, 0] + u[:, None] * (T_[i, 1] - T_[i, 0]) + v[:, None] * (T_[i, 2] - T_[i, 0]); N = fl * c[i] / np.maximum(a[i], 1e-12)[:, None]
    O = (P + N * .25).astype(np.float32); out = [0, 0, 0, 0]
    for b, d in enumerate(dirs()):
        q = np.where(N @ d > .03)[0]
        for s in (3, 2, 1, 0):  # each state has more in the way than the one before
            if not len(q): break
            h = AOS['vis'][s].run(O[q], np.tile(d.astype(np.float32), (len(q), 1)), output=1)['primID']; q = q[h < 0]
            if len(q): out[s] |= 1 << b
    return n, [f'{x:024x}' for x in out]


def main():
    t0 = time.time(); os.makedirs(OUT, exist_ok=True); D = asm.load(asm.MODS); import poses; jobs, meta, G = [], [], {}
    def fine(q, g, k):  # outer body panels carry the normals of the measured skin
        if not g.startswith('shl.'): return None
        c = q.get('cn', {}).get(g.split('~')[0]); c = c and c[k]
        if c is None: return ('own',)
        r = RAW[g.split('~')[0]][k]; return ('cn', c) if len(r[1]) == len(q['geo'][g][k][1]) and np.array_equal(r[0], q['geo'][g][k][0]) else ('raw', r[0], r[1], c)
    RAW = asm.load(['m_shell'], raw=True)['m_shell']['geo'] | asm.load(['m_shell2'], raw=True)['m_shell2']['geo']
    for m, q in D.items():
        for g, bs in q['geo'].items():
            G[(m, g)] = []
            mc = next((p['info'].get('mach') for p in q['parts'] if p['geo'] == g), None)
            p_ = next((p for p in q['parts'] if p['geo'] == g and p.get('flex')), None); fx = (p_['at'], poses.flex_path(D, p_), p_['flex']['u']) if p_ else ('pipe',) if any(p['id'].startswith(r) for p in q['parts'] if p['geo'] == g for r in q.get('routes', {})) else None
            for k_, (v, f, mat, fs, tree, vol) in enumerate(bs):
                G[(m, g)].append(len(jobs)); jobs.append((v, f, mat, tree, True, (mc, fs) if mat in MACH else None, fine(q, g, k_), fx)); meta.append((m, mat, fs))
                if mat in MACH: G[(m, g)].append(len(jobs)); jobs.append((v, f, MACH[mat], tree, True, (mc, fs, 1), None, fx)); meta.append((m, MACH[mat], []))
    import fasteners; specs = sorted({b['spec'] for q in D.values() for b in q['bolts']}); SP = {}
    for s in specs:
        SP[s] = []
        for S_, mat in fasteners.get(s)[0]: me = S_.m.to_mesh(); SP[s].append(len(jobs)); jobs.append((np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), mat, 1, False, None, None, None)); meta.append(('bolts', mat, []))
    print(len(jobs), 'bodies to pack', round(time.time() - t0, 1)); 
    with ProcessPoolExecutor(6) as ex: R = list(ex.map(geom, jobs, chunksize=4))
    from embreex import rtcore_scene as rs; from embreex.mesh_construction import TriangleMesh; sc = rs.EmbreeScene(); PN = []; TT = []
    for bb, vp, vn, ib, b32, nt, vol, nv, fi in R:
        lo, ex_ = np.array(bb[:3]), np.array(bb[3:]); P = np.frombuffer(vp, np.uint16).reshape(-1, 4)[:, :3] / 65535 * ex_ + lo; N = nrm(vn, fi)[:, :3]; PN.append((P, N)); TT.append(np.frombuffer(ib, np.uint32 if b32 else np.uint16).reshape(-1, 3))
    first = {}; W = []; VW = [[], [], [], []]; VJ = []; pn_ = 0; inner = set(); hing = {k for q in D.values() for p in q['parts'] for k in (p['info'].get('hinge') or {})}
    for m, q in D.items():
        for p in q['parts']:
            for k in G[(m, p['geo'])]:
                first.setdefault(k, p['at'])
                P = PN[k][0] @ p['at'][:3, :3].T + p['at'][:3, 3]; lay = 3 if not p['id'].startswith(('bod.', 'shl.')) else 2 if p['id'].startswith('bod.') else 0 if p['mot'] in hing else 1
                if lay == 3: W.append(P[TT[k]])
                if not meta[k][1].startswith(CLEAR): VW[lay].append(P[TT[k]])
                if p['id'].startswith('shl.') and p['mot'] not in hing: inner.add(k)
            VJ.append((pn_, [(k, p['at']) for k in G[(m, p['geo'])]])); pn_ += 1
        for b in q['bolts']:
            for k in SP[b['spec']]: first.setdefault(k, None); P = PN[k][0] @ b['at'][:3, :3].T + b['at'][:3, 3]; W.append(P[TT[k]])
    W = np.vstack(W).astype(np.float32); TriangleMesh(sc, W); AOS.update(sc=sc, pn=PN, tt=TT, vis=[], inner=inner, fine={k for k, r in enumerate(R) if r[8]});
    for s in range(4): sv = rs.EmbreeScene(); TriangleMesh(sv, np.vstack([x for l in range(s, 4) for x in VW[l]]).astype(np.float32)); sv.run(np.zeros((1, 3), np.float32), np.array([[0, 0, 1]], np.float32)); AOS['vis'].append(sv)
    sc.run(np.zeros((1, 3), np.float32), np.array([[0, 0, 1]], np.float32)); AO = {}
    import multiprocessing as mp; js = sorted([(k, F, k) for k, F in first.items() if F is not None], key=lambda j: -len(PN[j[0]][0]))
    with ProcessPoolExecutor(6, mp_context=mp.get_context('fork')) as ex:
        for k, a in ex.map(aow, js, chunksize=2): AO[k] = a
        SEEN = dict(ex.map(seen, sorted(VJ, key=lambda j: -sum(len(TT[k]) for k, _ in j[1])), chunksize=4))
    print('occlusion baked', round(time.time() - t0, 1)); R2 = []
    for k, r in enumerate(R): a = np.frombuffer(r[2], np.int16 if r[8] else np.int8).reshape(-1, 4).copy(); a[:, 3] = AO.get(k, 110); R2.append((*r[:2], a.tobytes(), *r[3:]))
    R = R2; mats = sorted({m[1] for m in meta}); geo = []; bins = {}
    for (m, mat, fs), (bb, vp, vn, ib, b32, nt, vol, nv, fi) in zip(meta, R):
        B = bins.setdefault(m, bytearray()); o = len(B); B += vp + vn + ib; B += b'\0' * (-len(B) % 4); geo.append([m, o, nv, nt * 3, int(b32), bb, mats.index(mat), round(vol, 1), feats(fs), int(fi)])
    parts = []
    for m, q in D.items():
        for p in q['parts']:
            I = dict(p['info']); mass = sum(abs(geo[k][7]) / 1000 * RHO.get(re.match(r'[a-z]+', mats[geo[k][6]]).group(), 4) for k in G[(m, p['geo'])]); I = {a: b for a, b in I.items() if b not in (None, '') and a not in ('mach', 'cyl')}; I = {a: ([b] if a == 'pg' and isinstance(b, int) else b) for a, b in I.items()}
            parts.append(dict(id=p['id'], n=' '.join(p['name'].split()), s=p['sys'], g=G[(m, p['geo'])], m=[round(float(x), 5) for x in np.asarray(p['at'])[:3].T.ravel()], mot=p['mot'] or 'body', kg=round(mass / 1000, 3), vs=SEEN[len(parts)], **({'flex': p['flex']['b']} if p.get('flex') else {}), **{a: b for a, b in I.items() if a != 'hinge'}))
    import bolts as chk; HOLD = iter(chk.holds()); bolts = []
    for m, q in D.items():
        for b in q['bolts']: bolts.append([specs.index(b['spec']), [round(float(x), 4) for x in np.asarray(b['at'])[:3].T.ravel()], b['tq'], b['sys'], b['mot'] or 'body', ' '.join((b['n'] or 'Bolt').split()), b['pg'], *next(HOLD)])
    import kinconst; KIN = kinconst.const(D)
    M = dict(dirs=np.round(dirs(), 4).ravel().tolist(), mats=mats, geo=geo, parts=parts, specs=[dict(k=s, g=SP[s], **fasteners.info(s)) for s in specs], bolts=bolts, kin=KIN, dims={k: list(v) for k, v in DIM.items()}, built=time.strftime('%Y-%m-%d'), ver=version())
    for f in os.listdir(OUT): os.remove(os.path.join(OUT, f)) if f.endswith('.js') and f != 'extras.js' else None
    tot = 0; names = []
    def w(n, raw):
        nonlocal tot; s = base64.b64encode(gzip.compress(raw, 9)).decode(); open(os.path.join(OUT, n + '.js'), 'w').write(f'MZ("{n}","{s}")\n'); tot += len(s)
    w('meta', json.dumps(M, separators=(',', ':'), ensure_ascii=False).encode())
    for m, B in bins.items(): w(m, bytes(B)); names.append([m, len(B)])
    open(os.path.join(OUT, 'index.js'), 'w').write('MZ_FILES=' + json.dumps(names) + '\n')
    tri_u = sum(g[3] // 3 for g in geo); tri_s = sum(sum(geo[k][3] // 3 for k in p['g']) for p in parts) + sum(sum(geo[k][3] // 3 for k in SP[specs[b[0]]]) for b in bolts)
    print('unique tris', tri_u, 'scene tris', tri_s, 'files MB', round(tot / 1e6, 1), 'parts', len(parts), 'bolts', len(bolts), 'materials', len(mats), 'time', round(time.time() - t0, 1)); print(mats)
    hv = sorted(((sum(geo[k][3] // 3 for k in p['g']), p['id']) for p in parts), reverse=True)[:16]; print(hv)


if __name__ == '__main__': main()
