"""assemble modules for preview:  asm.py out.png 'views' mod1 mod2 ...   (each module cached as pickle of meshes)"""
import sys, os, time, json, pickle, hashlib, importlib, numpy as np
from concurrent.futures import ProcessPoolExecutor
H = os.path.dirname(os.path.abspath(__file__)); B = os.path.join(H, '..', 'build'); os.makedirs(B, exist_ok=True)
DEP = dict(m_head=['m_bottom'], m_timing=['m_bottom', 'm_head'], m_intake=['m_bottom', 'm_head'], m_manifold=['m_bottom', 'm_head', 'm_intake'], m_gearbox=['m_bottom'], m_wire=['m_cooling', 'm_body'], m_shell2=['m_shell', 'm_body'])
ENG = ['m_bottom', 'm_head', 'm_timing', 'm_intake', 'm_manifold', 'm_gearbox']  # modules drawn in the engine frame
SKIN = ('m_shell', 'm_shell2', 'm_body', 'm_wire')  # these look at the measured outer skin
MODS = ENG + ['m_front', 'm_steer', 'm_rear', 'm_exhaust', 'm_cooling', 'm_body', 'm_misc', 'm_wire', 'm_shell', 'm_shell2']


def key(m):
    h = hashlib.md5()
    for f in ['core', 'dims', 'fasteners', 'layout', m] + (['shellgeo', 'bumper'] if m in SKIN else []) + DEP.get(m, []) + (ENG if m in ('m_exhaust', 'm_cooling', 'm_misc', 'm_wire', 'm_body', 'm_steer', 'm_front') else []):
        p = os.path.join(H, f + '.py')
        if os.path.exists(p): h.update(open(p, 'rb').read())
    h.update(open(os.path.join(H, '..', 'reference', 'bay', 'own', 'lines.json'), 'rb').read()) if m not in ('m_shell', 'm_rear', 'm_bottom', 'm_timing', 'm_manifold', 'm_gearbox') else None
    if m in SKIN: [h.update(open(os.path.join(H, '..', 'reference', 'body', f), 'rb').read()) for f in ('skin.npz', 'lines.json', 'details.json')]
    return h.hexdigest()[:12]


def rhash(ids):
    """fingerprint of the relaxed hose and cable paths a module uses"""
    f = os.path.join(H, '..', 'reference', 'routes.json'); R = json.load(open(f)) if os.path.exists(f) else {}; return hashlib.md5(json.dumps([R.get(i) for i in sorted(ids)]).encode()).hexdigest()[:12]


def mesh_of(s):
    """vertices, triangles and, for outer body panels, the exact surface normal of every triangle corner (int16)"""
    me = s.m.to_mesh(); vp = np.asarray(me.vert_properties); t = np.asarray(me.tri_verts).astype(np.int64)
    if vp.shape[1] < 6: return vp[:, :3].astype(np.float32), t.astype(np.uint32), None
    cn = np.round(np.clip(vp[t][:, :, 3:6], -1, 1) * 32767).astype(np.int16); i = np.arange(len(vp)); i[np.asarray(me.merge_from_vert, int)] = np.asarray(me.merge_to_vert, int); u, k = np.unique(i[t], return_inverse=True)
    return vp[u, :3].astype(np.float32), k.reshape(-1, 3).astype(np.uint32), cn


def run(m):
    f = os.path.join(B, m + '.pkl'); k = key(m)
    if os.path.exists(f):
        try:
            q = pickle.load(open(f, 'rb'))
            if 'cn' in q and q['key'] == k and q.get('rh') == rhash(q.get('routes', {})): return m, 0
        except Exception: pass
    t = time.time(); import core; core.REG.parts.clear(); core.REG.bolts.clear(); core.RREQ.clear(); M = importlib.import_module(m)
    import layout; F = layout.ENGINE if m in ENG else np.eye(4)
    with core.place(F): M.build()
    G = {}; P = []; CN = {}
    for p in core.REG.parts:
        if p['geo'] not in G or G[p['geo']][0] is not p['bodies'][0][0]:
            g = p['geo']
            if g in G: g = p['id']
            bs = []
            for s, mat in p['bodies']: v_, t_, c_ = mesh_of(s); bs.append((v_, t_, mat, s.f, s.t, s.m.volume())); CN.setdefault(g, []).append(c_)
            G[g] = (p['bodies'][0][0], bs); p['geo'] = g; CN[g] = CN[g][-len(bs):]
        P.append({a: b for a, b in p.items() if a != 'bodies'})
    pickle.dump(dict(key=k, geo={a: b[1] for a, b in G.items()}, dg={a: hashlib.md5(b''.join(x[0].tobytes() + x[1].tobytes() + x[2].encode() for x in b[1])).hexdigest()[:16] for a, b in G.items()}, cn={a: b for a, b in CN.items() if any(x is not None for x in b)}, parts=P, bolts=list(core.REG.bolts), routes=dict(core.RREQ), rh=rhash(core.RREQ)), open(f + str(os.getpid()), 'wb')); os.replace(f + str(os.getpid()), f); return m, round(time.time() - t, 1)


def weldnuts(D):
    """adds the weld nuts found by weld.py"""
    f = os.path.join(H, '..', 'reference', 'weldnuts.json')
    if 'm_misc' in D and os.path.exists(f): D['m_misc']['bolts'] = D['m_misc']['bolts'] + [dict(spec=w['spec'], at=np.array(w['at'], float), tq=None, sys=w['sys'], mot=w['mot'], n='Weld nut for ' + w['bolt'][0].lower() + w['bolt'][1:], pg=None) for w in json.load(open(f))]
    return D


def load(mods, raw=False, weld=True, drill=True):
    with ProcessPoolExecutor(4) as ex: r = list(ex.map(run, mods))
    print({a: b for a, b in r if b}); D = {m: pickle.load(open(os.path.join(B, m + '.pkl'), 'rb')) for m in mods}
    if raw or os.environ.get('NOSEATS'): return D
    import trim; D = trim.apply(D, drill); return weldnuts(D) if weld else D


def tris(D, filt=None, bolts=True):
    import preview, fasteners; T, C, I = [], [], []
    for m, q in D.items():
        for n, p in enumerate(q['parts']):
            if filt and not filt(p): continue
            for v, t, mat, *_ in q['geo'][p['geo']]:
                w = v @ p['at'][:3, :3].T + p['at'][:3, 3]; t = w[t] if np.linalg.det(p['at'][:3, :3]) > 0 else w[t[:, ::-1]]; T.append(t); C.append(np.tile(preview.color(mat), (len(t), 1)))
        if bolts:
            for b in q['bolts']:
                for s, mat in fasteners.get(b['spec'])[0]: me = s.m.to_mesh(); v = np.asarray(me.vert_properties)[:, :3] @ b['at'][:3, :3].T + b['at'][:3, 3]; T.append(v[np.asarray(me.tri_verts)]); C.append(np.tile(preview.color(mat), (len(T[-1]), 1)))
    return np.vstack(T).astype(np.float32), np.vstack(C)


if __name__ == '__main__':
    import preview; out = sys.argv[1]; views = eval(sys.argv[2]); mods = sys.argv[3:] or [m for m in MODS if os.path.exists(os.path.join(H, m + '.py'))]
    D = load(mods); hid = os.environ.get('HIDE', '').split(','); hid = [h for h in hid if h]; only = [h for h in os.environ.get('ONLY', '').split(',') if h]
    T, C = tris(D, lambda p: not any(p['id'].startswith(h) for h in hid) and (not only or any(p['id'].startswith(h) for h in only)), bolts=not os.environ.get('NOBOLT')); print('tris', len(T))
    cl = eval(os.environ['CLIP']) if os.environ.get('CLIP') else None; bx = eval(os.environ['BOX']) if os.environ.get('BOX') else None
    preview.render(T, C, None, views, size=eval(os.environ.get('SIZE', '(820,620)')), out=out, cols=int(os.environ.get('COLS', '2')), clip=cl, box=bx, ao=int(os.environ.get('AO', '6')))
