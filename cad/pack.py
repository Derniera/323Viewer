"""pack the built CAD modules for the browser viewer -> viewer/data/*.js (gzip + base64, works from file://)"""
import sys, os, json, gzip, base64, time, re, numpy as np, manifold3d as m3
from concurrent.futures import ProcessPoolExecutor
from numba import njit
import asm, layout as L
from dims import DIM
OUT = os.path.join(asm.H, '..', 'viewer', 'data'); RHO = dict(iron=7.2, steel=7.85, alu=2.7, rubber=1.2, plastic=1.1, paint=7.85, zinc=7.85, copper=8.9, brass=8.5, belt=1.2, gasket=2.2, ceramic=2.6, rust=7.85, pad=2.6, clutch=2.2, lead=11.3, paper=.6, foam=.3)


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


def geom(job):
    """-> (pos bbox, quantised vertices u16x4, normals i8x4, index bytes, u32?, ntri, volume)"""
    v, f, mat, tree, big, mc = job; v = v.astype(np.float64)
    if big and tree is None and len(f) > 6000:
        me = m3.Mesh(vert_properties=v.astype(np.float32), tri_verts=f); me.merge(); m = m3.Manifold(me); d = np.linalg.norm(v.max(0) - v.min(0)); tol = min(.45, .0009 * d)
        for _ in range(3):
            q = m.simplify(tol)
            if q.num_tri() < TRIM(len(f)): m = q; break
            m = q; tol *= 1.45
        me = m.to_mesh(); v = np.asarray(me.vert_properties)[:, :3].astype(np.float64); f = np.asarray(me.tri_verts)
    vall = v; N0 = None
    if mc:
        k_ = machined(v, f, mc[0], mc[1]); f = f[k_] if len(mc) == 3 else f[~k_]
        if len(f) == 0: f = np.zeros((1, 3), np.int64) + [0, 1, 2]
    # weld
    lo, hi = v.min(0), v.max(0); ext = np.maximum(hi - lo, 1e-3); qv = np.round((v - lo) / ext * 65535).astype(np.int64); key, inv = np.unique(qv, axis=0, return_inverse=True); inv = inv.ravel(); f = inv[f]; f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    P = key / 65535 * ext + lo; N = corner_normals(P, f.astype(np.int64), np.cos(np.radians(46 if tree is None else 34)))
    qn = np.clip(np.round(N.reshape(-1, 3) * 127), -127, 127).astype(np.int64); vi = f.ravel(); c = np.c_[vi, qn]; h = c[:, 0] * (256 ** 3) + (c[:, 1] + 128) * 65536 + (c[:, 2] + 128) * 256 + c[:, 3] + 128; _, first, idx = np.unique(h, return_index=True, return_inverse=True); idx = idx.ravel()
    # reorder vertices by first use (better cache behaviour and compression)
    o = np.full(len(first), -1, np.int64); u, fu = np.unique(idx, return_index=True); order = u[np.argsort(fu)]; o[order] = np.arange(len(order)); idx = o[idx]; first = first[order]
    vp = np.zeros((len(first), 4), np.uint16); vp[:, :3] = key[c[first, 0]]; vn = np.zeros((len(first), 4), np.int8); vn[:, :3] = c[first, 1:]
    big32 = len(first) > 65535; ib = idx.astype(np.uint32 if big32 else np.uint16).tobytes(); x = P[f]; vol = float(np.einsum('ij,ij->i', x[:, 0], np.cross(x[:, 1], x[:, 2])).sum() / 6)
    return [*np.round(lo, 4).tolist(), *np.round(ext, 4).tolist()], vp.tobytes(), vn.tobytes(), ib, big32, len(f), vol, len(first)


AOS = {}


def aow(job):
    """occlusion of one body in the assembled car (0..127)"""
    k, F, seed = job; P, N = AOS['pn'][k]; w = P @ F[:3, :3].T + F[:3, 3]; n = N @ F[:3, :3].T; rng = np.random.default_rng(seed); o = np.zeros(len(w)); R_ = 28; O = (w + n * .35).astype(np.float32)
    for i in range(R_):
        d = rng.normal(size=w.shape); d /= np.linalg.norm(d, axis=1)[:, None]; d = n * 1.02 + d; d /= np.linalg.norm(d, axis=1)[:, None]; q = AOS['sc'].run(O, d.astype(np.float32), output=1); t = q['tfar']; o += np.where(q['primID'] >= 0, np.clip(1 - t / 260., 0, 1) ** 1.2, 0)
    return k, np.clip((1 - .92 * o / R_) * 127, 6, 127).astype(np.int8)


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


def main():
    t0 = time.time(); os.makedirs(OUT, exist_ok=True); D = asm.load(asm.MODS); jobs, meta, G = [], [], {}
    for m, q in D.items():
        for g, bs in q['geo'].items():
            G[(m, g)] = []
            mc = next((p['info'].get('mach') for p in q['parts'] if p['geo'] == g), None)
            for v, f, mat, fs, tree, vol in bs:
                G[(m, g)].append(len(jobs)); jobs.append((v, f, mat, tree, True, (mc, fs) if mat in MACH else None)); meta.append((m, mat, fs))
                if mat in MACH: G[(m, g)].append(len(jobs)); jobs.append((v, f, MACH[mat], tree, True, (mc, fs, 1))); meta.append((m, MACH[mat], []))
    import fasteners; specs = sorted({b['spec'] for q in D.values() for b in q['bolts']}); SP = {}
    for s in specs:
        SP[s] = []
        for S_, mat in fasteners.get(s)[0]: me = S_.m.to_mesh(); SP[s].append(len(jobs)); jobs.append((np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), mat, 1, False, None)); meta.append(('bolts', mat, []))
    print(len(jobs), 'bodies to pack', round(time.time() - t0, 1)); 
    with ProcessPoolExecutor(6) as ex: R = list(ex.map(geom, jobs, chunksize=4))
    from embreex import rtcore_scene as rs; from embreex.mesh_construction import TriangleMesh; sc = rs.EmbreeScene(); PN = []; TT = []
    for bb, vp, vn, ib, b32, nt, vol, nv in R:
        lo, ex_ = np.array(bb[:3]), np.array(bb[3:]); P = np.frombuffer(vp, np.uint16).reshape(-1, 4)[:, :3] / 65535 * ex_ + lo; N = np.frombuffer(vn, np.int8).reshape(-1, 4)[:, :3] / 127.; PN.append((P, N)); TT.append(np.frombuffer(ib, np.uint32 if b32 else np.uint16).reshape(-1, 3))
    first = {}; W = []
    for m, q in D.items():
        for p in q['parts']:
            for k in G[(m, p['geo'])]:
                first.setdefault(k, p['at'])
                if not p['id'].startswith('bod.'): P = PN[k][0] @ p['at'][:3, :3].T + p['at'][:3, 3]; W.append(P[TT[k]])
        for b in q['bolts']:
            for k in SP[b['spec']]: first.setdefault(k, None); P = PN[k][0] @ b['at'][:3, :3].T + b['at'][:3, 3]; W.append(P[TT[k]])
    W = np.vstack(W).astype(np.float32); TriangleMesh(sc, W); AOS.update(sc=sc, pn=PN); sc.run(np.zeros((1, 3), np.float32), np.array([[0, 0, 1]], np.float32)); AO = {}
    import multiprocessing as mp; js = sorted([(k, F, k) for k, F in first.items() if F is not None], key=lambda j: -len(PN[j[0]][0]))
    with ProcessPoolExecutor(6, mp_context=mp.get_context('fork')) as ex:
        for k, a in ex.map(aow, js, chunksize=2): AO[k] = a
    print('occlusion baked', round(time.time() - t0, 1)); R2 = []
    for k, r in enumerate(R): a = np.frombuffer(r[2], np.int8).reshape(-1, 4).copy(); a[:, 3] = AO.get(k, 110); R2.append((*r[:2], a.tobytes(), *r[3:]))
    R = R2; mats = sorted({m[1] for m in meta}); geo = []; bins = {}
    for (m, mat, fs), (bb, vp, vn, ib, b32, nt, vol, nv) in zip(meta, R):
        B = bins.setdefault(m, bytearray()); o = len(B); B += vp + vn + ib; B += b'\0' * (-len(B) % 4); geo.append([m, o, nv, nt * 3, int(b32), bb, mats.index(mat), round(vol, 1), feats(fs)])
    parts = []
    for m, q in D.items():
        for p in q['parts']:
            I = dict(p['info']); mass = sum(abs(geo[k][7]) / 1000 * RHO.get(re.match(r'[a-z]+', mats[geo[k][6]]).group(), 4) for k in G[(m, p['geo'])]); I = {a: b for a, b in I.items() if b not in (None, '') and a not in ('mach', 'cyl')}
            parts.append(dict(id=p['id'], n=' '.join(p['name'].split()), s=p['sys'], g=G[(m, p['geo'])], m=[round(float(x), 5) for x in np.asarray(p['at'])[:3].T.ravel()], mot=p['mot'] or 'body', kg=round(mass / 1000, 3), **I))
    bolts = []
    for m, q in D.items():
        for b in q['bolts']: bolts.append([specs.index(b['spec']), [round(float(x), 4) for x in np.asarray(b['at'])[:3].T.ravel()], b['tq'], b['sys'], b['mot'] or 'body', ' '.join((b['n'] or 'Bolt').split()), b['pg']])
    import m_bottom as mb, m_head as mh, m_timing as mt, m_gearbox as mg, m_front as mf, m_rear as mr
    lst = lambda a: [round(float(x), 4) for x in np.asarray(a, float).ravel()]
    xt = mt.solve(); SPR = {k: [p['info']['z0'], p['info']['H']] for m, g, k in (('m_front', 'fsus.spring', 'F'), ('m_rear', 'rsus.spring', 'R')) for p in D[m]['parts'] if p['geo'].startswith(g) and p['id'].endswith('.L')}; KIN = dict(spr=SPR, eng=lst(L.ENG), CY=lst(mb.CY), r=mb.r_, rod=mb.d.rod, CX=mh.CX, CZ=mh.CZ, VA=mh.VA, fire=mh.FIRE, wi=mh.EX[-1]['w'], we=mh.EX[1]['w'], Li=mh.EX[-1]['L'], Le=mh.EX[1]['L'], pki=mh.EX[-1]['pk'], pke=mh.EX[1]['pk'], tens=[xt, 170.], idl=lst(mt.ID), rT=mt.PR, rCrk=mt.Rcrk, alt=lst(mt.ALT), ps=lst(mt.PS), ac=lst(mt.AC), wp=lst(mt.WPC), D=[mt.DC1, mt.DC2, mt.DW, mt.DA, mt.DP, mt.DK_], OU=lst(mg.OU), DF=lst(mg.DF), RI=lst(mg.RI), GR={k: v[:2] for k, v in mg.GR.items()}, FD=mg.FD[:2],
        BJ=lst(L.BJ), TOP=lst(L.TOPM), FB=lst(L.FB), RB=lst(L.RB_), TIE=lst(L.TIE), RACK=[L.RACK_X, L.RACK_Y, L.RACK_Z], CVO=lst(L.CVO), SC=lst(mf.SC), diff=lst(L.DIFF), WB=L.WB, HT=L.HT, ground=L.GROUND, R_TOP=lst(L.R_TOP), R_SC=lst(mr.SC), LIF=lst(L.R_LI_F), LIR=lst(L.R_LI_R), LOF=lst(L.R_LO_F), LOR=lst(L.R_LO_R), TF=lst(L.R_TF), TR=lst(L.R_TR), M4=0)
    M = dict(mats=mats, geo=geo, parts=parts, specs=[dict(k=s, g=SP[s], **fasteners.info(s)) for s in specs], bolts=bolts, kin=KIN, dims={k: list(v) for k, v in DIM.items()}, built=time.strftime('%Y-%m-%d %H:%M'))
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
