"""quick ray-traced contact sheets of a module (embree) for checking shapes"""
import numpy as np
from embreex import rtcore_scene as rs
from embreex.mesh_construction import TriangleMesh
from PIL import Image

COL = dict(paint_under=(.12, .12, .13), steel=(.62, .63, .65), alu=(.74, .75, .77), iron=(.16, .16, .17), rubber=(.1, .1, .1), plastic=(.13, .13, .14), paint=(.2, .2, .22), zinc=(.72, .68, .5), copper=(.75, .45, .3), brass=(.75, .62, .32), rust=(.42, .28, .2), gasket=(.35, .33, .3), white=(.85, .85, .82), red=(.6, .12, .1), blue=(.2, .3, .55), body=(.45, .5, .56), glass=(.6, .7, .75), belt=(.12, .12, .12), foam=(.2, .2, .21), mirror=(.5, .55, .6), lens_red=(.6, .05, .06), lens_orange=(.85, .45, .1), lens=(.75, .77, .78), plate=(.9, .9, .9))


def color(m):
    for k, v in COL.items():
        if m.startswith(k): return v
    return (.55, .55, .58)


def gather(parts, bolts=(), geo=None):
    T, C, I = [], [], []
    for n, p in enumerate(parts):
        for s, mat in p['bodies']:
            me = s.m.to_mesh(); v = np.asarray(me.vert_properties)[:, :3].astype(float); F = p['at']; v = v @ F[:3, :3].T + F[:3, 3]; t = v[np.asarray(me.tri_verts)]
            T.append(t); C.append(np.tile(color(mat), (len(t), 1))); I.append(np.full(len(t), n))
    if len(bolts):
        import fasteners
        for b in bolts:
            for s, mat in fasteners.get(b['spec'])[0]:
                me = s.m.to_mesh(); v = np.asarray(me.vert_properties)[:, :3].astype(float); F = b['at']; v = v @ F[:3, :3].T + F[:3, 3]; t = v[np.asarray(me.tri_verts)]; T.append(t); C.append(np.tile(color(mat), (len(t), 1))); I.append(np.full(len(t), -1))
    return np.vstack(T).astype(np.float32), np.vstack(C), np.concatenate(I)


def render(T, C, I, views, size=(640, 480), out='p.png', cols=3, ao=6, clip=None, box=None):
    """views: list of (azimuth, elevation[, zoom, (cx,cy,cz)]); azimuth 0 = from the front (+x), 90 from the left"""
    if clip is not None:
        n, off = np.asarray(clip[0], float), clip[1]
    sc = rs.EmbreeScene(); TriangleMesh(sc, T); N = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); N /= np.maximum(np.linalg.norm(N, axis=1), 1e-12)[:, None]
    lo, hi = T.reshape(-1, 3).min(0), T.reshape(-1, 3).max(0) if box is None else None
    if box is not None: lo, hi = np.asarray(box[0], float), np.asarray(box[1], float)
    rad = np.linalg.norm(hi - lo) / 2; W, H = size; ims = []; rng = np.random.default_rng(1)
    for v in views:
        az, el = np.radians(v[0]), np.radians(v[1]); zm = v[2] if len(v) > 2 else 1; c = np.asarray(v[3], float) if len(v) > 3 else (lo + hi) / 2
        d = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)]); r = np.cross([0, 0, 1], d); r = r / np.linalg.norm(r) if np.linalg.norm(r) > 1e-6 else np.array([0, 1., 0]); u = np.cross(d, r)
        cn = np.array([[a, b, e] for a in (lo[0], hi[0]) for b in (lo[1], hi[1]) for e in (lo[2], hi[2])]) - (lo + hi) / 2; s = max(np.abs(cn @ r).max() / W, np.abs(cn @ u).max() / H) * 2.06 / zm
        X, Y = np.meshgrid((np.arange(W) - W / 2 + .5) * s, -(np.arange(H) - H / 2 + .5) * s); O = c + d * rad * 3 + X.reshape(-1, 1) * r + Y.reshape(-1, 1) * u; D = np.tile(-d, (len(O), 1)); im = np.ones((W * H, 3)) * .93; cap = np.zeros(len(O), bool)
        if clip is not None:
            t = (off - O @ n) / (D @ n) if abs(-d @ n) > 1e-6 else np.zeros(len(O)); O = np.where((O @ n > off)[:, None], O + D * np.maximum(t, 0)[:, None], O)
        o32 = O.astype(np.float32); q = sc.run(o32, D.astype(np.float32), output=1); hit = q['primID'] >= 0; pid = q['primID'][hit]; P = O[hit] + D[hit] * q['tfar'][hit][:, None]; nn = N[pid]; fc = (nn * D[hit]).sum(1) < 0; nn = np.where(fc[:, None], nn, -nn)
        L1 = np.array([.35, .5, .8]) / np.linalg.norm([.35, .5, .8]); L1 = L1[0] * d + L1[1] * r + L1[2] * u; sh = .35 + .5 * np.maximum(nn @ L1, 0) + .25 * np.maximum(nn @ d, 0); base = C[pid].copy()
        spec = np.maximum((nn * ((L1 + d) / np.linalg.norm(L1 + d))).sum(1), 0) ** 40 * .35
        if ao:
            a = np.zeros(len(P));
            for _ in range(ao):
                w = rng.normal(size=P.shape); w /= np.linalg.norm(w, axis=1)[:, None]; w = nn + w * .98; w /= np.linalg.norm(w, axis=1)[:, None]
                k = sc.run((P + nn * .05).astype(np.float32), w.astype(np.float32), output=1, distance=None) if False else sc.run((P + nn * .05).astype(np.float32), w.astype(np.float32), output=1); t = k['tfar']; a += np.where((k['primID'] >= 0) & (t < rad * .5), 1 - t / (rad * .5), 0)
            sh *= 1 - .75 * (a / ao) ** .8
        col = base * sh[:, None] + spec[:, None]
        if clip is not None: col = np.where(fc[:, None], col, np.array([.85, .35, .2]) * (.6 + .4 * base))
        im[hit] = np.clip(col, 0, 1) ** (1 / 1.6); ims.append((im.reshape(H, W, 3) * 255).astype(np.uint8))
    while len(ims) % cols: ims.append(np.full((H, W, 3), 255, np.uint8))
    Image.fromarray(np.vstack([np.hstack(ims[i:i + cols]) for i in range(0, len(ims), cols)])).save(out, quality=88)


def show(parts, views, out, bolts=(), **k):
    T, C, I = gather(parts, bolts); render(T, C, I, views, out=out, **k); return len(T)
