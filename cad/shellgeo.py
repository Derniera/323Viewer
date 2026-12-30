"""Outer body panels cut from the measured skin (reference/body).  A panel is a closed sheet-metal solid: outer face on the skin,
folded edge (hem) along its border, inner face one sheet thickness below.  Vertex normals of the skin travel with the mesh."""
import json, os
from core import *
from scipy.spatial import Delaunay, cKDTree
D = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'reference', 'body'); DZ = 34.  # photographed cars sat about 30 mm lower than the catalogue height


@njit(cache=True)
def _closest(P, V, K):
    n = len(P); Q = np.zeros((n, 3)); W = np.zeros((n, 3)); D_ = np.full(n, 1e18); T_ = np.zeros(n, np.int64)
    for i in range(n):
        p = P[i]
        for t in K[i]:
            a, b, c = V[t, 0], V[t, 1], V[t, 2]; ab, ac, ap = b - a, c - a, p - a; d1, d2 = (ab * ap).sum(), (ac * ap).sum()
            if d1 <= 0 and d2 <= 0: u, v = 0., 0.
            else:
                bp = p - b; d3, d4 = (ab * bp).sum(), (ac * bp).sum(); cp = p - c; d5, d6 = (ab * cp).sum(), (ac * cp).sum(); vc = d1 * d4 - d3 * d2; vb = d5 * d2 - d1 * d6; va = d3 * d6 - d5 * d4
                if d3 >= 0 and d4 <= d3: u, v = 1., 0.
                elif vc <= 0 and d1 >= 0 and d3 <= 0: u, v = d1 / (d1 - d3), 0.
                elif d6 >= 0 and d5 <= d6: u, v = 0., 1.
                elif vb <= 0 and d2 >= 0 and d6 <= 0: u, v = 0., d2 / (d2 - d6)
                elif va <= 0 and d4 - d3 >= 0 and d5 - d6 >= 0: v = (d4 - d3) / ((d4 - d3) + (d5 - d6)); u = 1 - v
                else: s = 1 / (va + vb + vc); u, v = vb * s, vc * s
            q = a + ab * u + ac * v; d = ((p - q) ** 2).sum()
            if d < D_[i]: D_[i] = d; Q[i] = q; T_[i] = t; W[i, 0], W[i, 1], W[i, 2] = 1 - u - v, u, v
    return Q, np.sqrt(D_), T_, W


@njit(cache=True)
def inpoly(q, P):
    o = np.zeros(len(q), np.bool_); n = len(P)
    for i in range(len(q)):
        x, y = q[i]; c = False; j = n - 1
        for k in range(n):
            if (P[k, 1] > y) != (P[j, 1] > y) and x < (P[j, 0] - P[k, 0]) * (y - P[k, 1]) / (P[j, 1] - P[k, 1]) + P[k, 0]: c = not c
            j = k
        o[i] = c
    return o


@njit(cache=True)
def _greedy(X, R_, order, nfix):
    """variable radius dart throwing, first nfix points stay"""
    cell = 12.; lo = np.array([X[:, 0].min(), X[:, 1].min(), X[:, 2].min()]); d = np.empty(3, np.int64)
    for a in range(3): d[a] = int((X[:, a].max() - lo[a]) / cell) + 3
    head = np.full(d[0] * d[1] * d[2], -1, np.int64); nxt = np.full(len(X), -1, np.int64); keep = np.zeros(len(X), np.bool_)
    for i in order:
        r = R_[i]; m = int(r / cell) + 1; a, b, c = int((X[i, 0] - lo[0]) / cell) + 1, int((X[i, 1] - lo[1]) / cell) + 1, int((X[i, 2] - lo[2]) / cell) + 1; ok = True
        if i >= nfix:
            for p in range(max(0, a - m), min(d[0], a + m + 1)):
                for q in range(max(0, b - m), min(d[1], b + m + 1)):
                    for s in range(max(0, c - m), min(d[2], c + m + 1)):
                        k = head[(p * d[1] + q) * d[2] + s]
                        while k >= 0 and ok:
                            e = (X[k, 0] - X[i, 0]) ** 2 + (X[k, 1] - X[i, 1]) ** 2 + (X[k, 2] - X[i, 2]) ** 2; l = min(r, max(R_[k], .6 * r))
                            if e < l * l: ok = False
                            k = nxt[k]
        if ok: keep[i] = True; g = (a * d[1] + b) * d[2] + c; nxt[i] = head[g]; head[g] = i
    return keep


class Skin:
    def __init__(s):
        z = np.load(os.path.join(D, 'skin.npz')); s.X = z['X'].astype(float) + [0, 0, DZ]; s.F = z['F'].astype(np.int64); s.q = z['q'].astype(float); s.X[z['ctr'], 1] = 0; s.V = s.X[s.F]; s.kd = cKDTree(s.V.mean(1)); s.kq = cKDTree(s.q[s.F].mean(1)); a = np.cross(s.V[:, 1] - s.V[:, 0], s.V[:, 2] - s.V[:, 0]); s.fn = a / np.maximum(np.linalg.norm(a, axis=1), 1e-9)[:, None]
        s.L = {n: np.array(v['p'], float) + [0, 0, DZ] for n, v in json.load(open(os.path.join(D, 'lines.json'))).items()} | {n: np.array(v, float) + [0, 0, DZ] for n, v in json.load(open(os.path.join(D, 'details.json'))).items()}; s.L = {n: s.on(p) for n, p in s.L.items()}
        for p in s.L.values():  # lines that stop just short of the centre line end on it
            for e in (0, -1): p[e, 1] = 0. if abs(p[e, 1]) < 16 else p[e, 1]
        s.vn = s.normals(np.ones(len(s.F), bool)); e = np.sort(np.vstack([s.F[:, [0, 1]], s.F[:, [1, 2]], s.F[:, [2, 0]]]), 1); s.E = np.unique(e, axis=0); l = np.linalg.norm(s.X[s.E[:, 0]] - s.X[s.E[:, 1]], axis=1); k = np.linalg.norm(s.vn[s.E[:, 0]] - s.vn[s.E[:, 1]], axis=1) / l; s.curv = np.zeros(len(s.X)); [np.maximum.at(s.curv, s.E[:, i], k) for i in (0, 1)]
    def normals(s, use):
        """angle weighted vertex normals from the selected faces only (one-sided at creases)"""
        N = np.zeros_like(s.X); F = s.F[use]; X = s.X
        for k in range(3): u, v = X[F[:, (k + 1) % 3]] - X[F[:, k]], X[F[:, (k + 2) % 3]] - X[F[:, k]]; a = np.arccos(np.clip((u * v).sum(1) / (np.linalg.norm(u, axis=1) * np.linalg.norm(v, axis=1)), -1, 1)); np.add.at(N, F[:, k], s.fn[use] * a[:, None])
        c = np.abs(X[:, 1]) < 1e-6; N[c, 1] = 0; l = np.linalg.norm(N, axis=1); N[l > 0] /= l[l > 0][:, None]; return N
    def hit(s, P, k=24): return _closest(np.asarray(P, float), s.V, s.kd.query(P, k=k)[1])
    def on(s, P): return s.hit(P)[0]
    def plane(s, P): Q, d, t, w = s.hit(P); return (s.q[s.F[t]] * w[..., None]).sum(1)
    def cast(s, O, D):
        """rays against the left half skin -> points (nan where missed), normals"""
        from embreex import rtcore_scene as rs; from embreex.mesh_construction import TriangleMesh
        if not hasattr(s, 'sc'): s.sc = rs.EmbreeScene(); TriangleMesh(s.sc, s.V.astype(np.float32))
        O = np.atleast_2d(np.asarray(O, float)); D_ = np.broadcast_to(unit(D), O.shape); q = s.sc.run(O.astype(np.float32), D_.astype(np.float32), output=1); ok = q['primID'] >= 0; P = np.full(O.shape, np.nan); P[ok] = O[ok] + D_[ok] * q['tfar'][ok][:, None]; N = np.full(O.shape, np.nan); f = s.F[q['primID'][ok]]; u, v = q['u'][ok][:, None], q['v'][ok][:, None]; n = s.vn[f[:, 0]] * (1 - u - v) + s.vn[f[:, 1]] * u + s.vn[f[:, 2]] * v; N[ok] = n / np.linalg.norm(n, axis=1)[:, None]; return P, N
    def front(s, y, z): return s.cast(np.c_[np.full(np.size(z), 2500.), np.broadcast_to(y, np.shape(z)).ravel(), np.ravel(z)], (-1, 0, 0))[0]
    def rear(s, y, z): return s.cast(np.c_[np.full(np.size(z), -5500.), np.broadcast_to(y, np.shape(z)).ravel(), np.ravel(z)], (1, 0, 0))[0]
    def side(s, x, z): return s.cast(np.c_[np.broadcast_to(x, np.shape(z)).ravel(), np.full(np.size(z), 2500.), np.ravel(z)], (0, -1, 0))[0]
    def top(s, x, y): return s.cast(np.c_[np.ravel(x), np.broadcast_to(y, np.shape(x)).ravel(), np.full(np.size(x), 3000.)], (0, 0, -1))[0]
    def nor(s, P): Q, d, t, w = s.hit(P); n = (s.vn[s.F[t]] * w[..., None]).sum(1); return n / np.linalg.norm(n, axis=1)[:, None]
    def up(s, q, tris=None, k=12):
        """plane -> (point, face, weights)"""
        K = s.kq.query(q, k=k)[1]; A3 = np.concatenate([s.q, np.zeros((len(s.q), 1))], 1)[s.F]; _, _, t, w = _closest(np.c_[q, np.zeros(len(q))], A3, K); return (s.V[t] * w[..., None]).sum(1), t, w


SK = None
def skin():
    global SK
    if SK is None: SK = Skin()
    return SK


# ------------------------------------------------------------------ 3D polylines on the skin
def alen(P): return np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
def resample(P, h):
    d = alen(P); n = max(2, int(round(d[-1] / h)) + 1); u = np.linspace(0, d[-1], n); return np.stack([np.interp(u, d, P[:, i]) for i in range(P.shape[1])], 1)
def part_of(P, a=None, b=None):
    """piece of a line between the points nearest to a and b (points or fractions)"""
    P = resample(P, 2.); f = lambda v, d: d if v is None else int(v * (len(P) - 1)) if np.isscalar(v) else int(np.linalg.norm(P - np.asarray(v, float), axis=1).argmin()); i, j = f(a, 0), f(b, len(P) - 1); return P[i:j + 1] if i <= j else P[j:i + 1][::-1]
def chain(*L):
    """join lines end to end, turning each piece the right way round"""
    L = [np.asarray(p, float) for p in L]; o = L[0]
    if len(L) > 1:
        g = lambda a, b: np.linalg.norm(a - b)
        if min(g(o[0], L[1][0]), g(o[0], L[1][-1])) < min(g(o[-1], L[1][0]), g(o[-1], L[1][-1])): o = o[::-1]
        for p in L[1:]: p = p if g(o[-1], p[0]) <= g(o[-1], p[-1]) else p[::-1]; o = np.vstack([o, p])
    k = np.r_[True, np.linalg.norm(np.diff(o, axis=0), axis=1) > .05]; return o[k]
def soften(P, r, closed=True, ang=24, cmax=45.):
    """round the corners of a 3D polyline with radius r"""
    P = np.asarray(P, float); n = len(P); d = np.linalg.norm(np.roll(P, -1, 0) - P, axis=1); s = np.r_[0, np.cumsum(d)][:n]; Lt = d.sum() if closed else s[-1]; ev = lambda t: np.stack([np.interp(t % Lt if closed else t, np.r_[s, Lt] if closed else s, np.r_[P[:, i], P[0, i]] if closed else P[:, i]) for i in range(3)], -1)
    c = []
    for i in range(n):
        if not closed and (s[i] < 4 or s[i] > Lt - 4): continue
        a, b = ev(s[i] - 3.) - P[i], ev(s[i] + 3.) - P[i]; t = 180 - np.degrees(np.arccos(np.clip((a @ b) / (np.linalg.norm(a) * np.linalg.norm(b) + 1e-12), -1, 1)))
        if t > ang: c.append((s[i], t, min(r * tand(t / 2), cmax)))
    m = []
    for x in c:  # one corner per bend
        if m and abs(x[0] - m[-1][0]) < 1.2 * max(x[2], m[-1][2]) + 3: m[-1] = max(m[-1], x, key=lambda y: y[1])
        else: m.append(x)
    if closed and len(m) > 1 and m[0][0] + Lt - m[-1][0] < 1.2 * max(m[0][2], m[-1][2]) + 3: m.pop()
    if not closed: m = [(x, t, min(q, x * .95, (Lt - x) * .95)) for x, t, q in m]
    keep = np.ones(n, bool); add = []
    for x, _, q in m:
        e = np.abs(s - x); e = np.minimum(e, Lt - e) if closed else e; keep[e < q] = False; a, b, p = ev(x - q), ev(x + q), ev(x); k = 9; add += [((x - q + 2 * q * u) % Lt, (1 - u) ** 2 * a + 2 * u * (1 - u) * p + u * u * b) for u in np.linspace(0, 1, k)]
    if not add: return P
    t = np.r_[s[keep], [q[0] for q in add]]; X = np.vstack([P[keep]] + [q[1][None] for q in add]); return X[np.argsort(t)]
def clean(p, closed):
    """drop the loops an offset makes in tight corners (worked out in the unrolled plane)"""
    from shapely.geometry import Polygon
    K = skin(); q = K.plane(p); Q = q if closed else np.vstack([q, [[q[-1, 0], -5.], [q[0, 0], -5.]]]); g = Polygon(Q)
    if g.is_valid: return p
    g = g.buffer(0); g = max(g.geoms, key=lambda x: x.area) if g.geom_type == 'MultiPolygon' else g; e = np.array(g.exterior.coords)[:-1]
    if (area2(e) > 0) != (area2(Q) > 0): e = e[::-1]
    if not closed: i = int(np.linalg.norm(e - Q[-1], axis=1).argmin()); e = np.roll(e, -i, 0); e = e[(e[:, 1] > -4.9)]
    return K.up(e)[0]
def shift(P, g, N, closed=True):
    """parallel curve on the surface, g > 0 to the left of travel seen from outside"""
    e = np.roll(P, -1, 0) - P; e = e / np.maximum(np.linalg.norm(e, axis=1), 1e-9)[:, None]; m = np.cross(N, e); m /= np.maximum(np.linalg.norm(m, axis=1), 1e-9)[:, None]; a, b = np.roll(m, 1, 0), m.copy()
    if not closed: a[0] = b[0]; b[-1] = a[-1]
    k = (a + b) / np.maximum(1 + (a * b).sum(1), .6)[:, None]; return k * g


# ------------------------------------------------------------------ panels
def _spacing(P, h, closed):
    """thin out a border: h on straight runs, down to 2.5 mm in bends"""
    P = resample(np.vstack([P, P[:1]]) if closed else P, 1.5); T_ = np.gradient(P, axis=0); T_ /= np.linalg.norm(T_, axis=1)[:, None]; k = np.linalg.norm(np.gradient(T_, axis=0), axis=1) / 1.5; k = np.convolve(np.pad(k, 3, mode='edge'), np.ones(7) / 7, 'valid'); w = 1 / np.clip(np.sqrt(8 * .06 / np.maximum(k, 1e-6)), 2.5, h); c = np.r_[0, np.cumsum(.5 * (w[1:] + w[:-1]) * 1.5)]; n = max(3, int(round(c[-1])) + 1); u = np.interp(np.linspace(0, c[-1], n), c, np.arange(len(P))); Q = np.stack([np.interp(u, np.arange(len(P)), P[:, i]) for i in range(3)], 1); return Q[:-1] if closed else Q


def _even(P, closed, h=6.):
    """even point spacing that keeps the corners"""
    P = np.vstack([P, P[:1]]) if closed else P; d = alen(P); k = np.r_[True, np.diff(d) > 1e-6]; P, d = P[k], d[k]; e = np.diff(P, axis=0); e /= np.linalg.norm(e, axis=1)[:, None]; t = np.degrees(np.arccos(np.clip((e[1:] * e[:-1]).sum(1), -1, 1))); c = [0] + [i + 1 for i in np.where(t > 25)[0]] + [len(P) - 1]; o = []
    for a, b in zip(c[:-1], c[1:]): o.append(resample(P[a:b + 1], h)[:-1])
    if not closed: o.append(P[-1:])
    return np.vstack(o)


WIPER = dict(driver=(471., [(471, 30, -7), (400, 33, 3), (250, 45, 13), (60, 73, 15)], [(-160, 32), (60, 73), (285, 60)]), passenger=(15., [(15, 30, -7), (-70, 21, 0), (-190, 17, 5), (-330, 42, 12), (-486, 91, 15)], [(-655, 56), (-486, 91), (-292, 24)]))  # solved from three photos of the owner's (left-hand-drive) car: y of the shaft; arm: y, distance up the glass, height above it; blade: y, distance up the glass
def glass_at(y, u, h):
    """point on the windscreen: y, distance u above the edge of the bonnet gap, height h over the surface"""
    K = skin(); c = K.L['cowl']; c = c[np.argsort(c[:, 1])]; f = lambda i: np.interp(abs(y), c[:, 1], c[:, i]); X = K.on(np.array([[f(0) - u * .86, abs(y), f(2) + u * .5]])); return (X + K.nor(X) * h)[0] * (1, 1 if y >= 0 else -1, 1)
def wiper_shaft(who):
    """seat of the arm nut and direction of the shaft into the cowl tray"""
    y = WIPER[who][0]; a, b = glass_at(y, 30, 14), glass_at(y, 30, 0); return glass_at(y, 30, -2), (b - a) / np.linalg.norm(b - a)


def panel(loop, gap=2., hem=11., t=.8, holes=(), half=False, h=14., tol=.12, hmax=60., fold=1.1, r=6., hole_gap=0., hole_hem=6., hole_r=0., off=0., dents=(), flat=False):
    """sheet-metal solid between closed 3D border lines on the skin.
    half: the border is an open line whose ends lie on the centre line -> full mirrored panel (holes may be open the same way)
    gap: half panel gap; hem: depth of the folded edge; r: corner radius; off: moves the whole face outwards
    dents: [(closed or centre-open line, depth, wall width[, depth around it])] recesses pressed into the face; a deeper one inside another comes later in the list"""
    K = skin(); L = []; s3 = area2(K.q[K.F[0]]) > 0; nor0 = lambda P: K.vn[K.F[K.hit(P)[2]]].mean(1); isop = lambda p: half and abs(p[0][1]) < 3 and abs(p[-1][1]) < 3 and np.linalg.norm(np.asarray(p[0]) - p[-1]) > 12
    shut = lambda q, cl: q if cl else np.vstack([q, [[q[-1, 0], 0.], [q[0, 0], 0.]]])
    def prep(p, g, rad, sign, hh):
        cl = not isop(p); p = np.asarray(p, float).copy()
        if not cl: p[[0, -1], 1] = 0
        p = K.on(_even(p, cl))
        if g:  # cut back by the panel gap first, then round the corners of the panel itself
            q = shut(K.plane(p), cl); n = nor0(p); sg = 1 if (area2(q) > 0) == s3 else -1; m = shift(p, 1., n, cl) * sg * sign
            if not cl: m[[0, -1], 1] = 0
            p = clean(K.on(p + m * g), cl)
        p = soften(p, rad, cl) if rad else p; p = K.on(_spacing(p, hh, cl))
        if not cl: p[0, 1] = p[-1, 1] = 0.
        return p, cl, K.plane(p)
    holes = [q if isinstance(q, tuple) else (q, hole_hem, hole_r, hole_gap) for q in holes]; HH = [hem] + [q[1] for q in holes]
    L = [prep(loop, gap, r, 1, h)] + [prep(q[0], q[3] if len(q) > 3 else hole_gap, q[2] if len(q) > 2 else hole_r, -1, min(h, 7.)) for q in holes]
    P0 = [shut(l[2], l[1]) for l in L]; cen = K.q[K.F].mean(1); use = inpoly(cen, P0[0])
    for x in P0[1:]: use &= ~inpoly(cen, x)
    if not use.any(): raise ValueError('empty panel')
    vn = K.normals(use); tr = np.where(use)[0]; kt = cKDTree(K.V[tr].mean(1))
    def nor(P):
        k = min(16, len(tr)); _, _, i, w = _closest(np.asarray(P, float), K.V[tr], kt.query(P, k=k)[1].reshape(len(P), -1)); n = (vn[K.F[tr[i]]] * w[..., None]).sum(1); return n / np.maximum(np.linalg.norm(n, axis=1), 1e-9)[:, None]
    def orient(p, cl, qq, outer):
        if ((area2(shut(qq, cl)) > 0) == s3) != outer: p = p[::-1]
        n = nor(p); m = shift(p, 1., n, cl)
        if not cl: m[[0, -1], 1] = 0; n[[0, -1], 1] = 0; m[[0, -1]] /= np.linalg.norm(m[[0, -1]], axis=1)[:, None]; n[[0, -1]] /= np.linalg.norm(n[[0, -1]], axis=1)[:, None]
        return p, m, n, cl
    B = [(*orient(p, cl, qq, i == 0), HH[i]) for i, (p, cl, qq) in enumerate(L)]  # border points, inward direction, normal
    ring = lambda b, ins, dep: b[0] + b[1] * ins - b[2] * dep
    def lay(b, ins):
        e = K.on(ring(b, ins, 0.))
        if not b[3]: e[[0, -1], 1] = 0
        return e
    E = [lay(b, fold) for b in B]; nf = [len(e) for e in E]; DP = [np.zeros(n) for n in nf]; X = np.vstack(E)  # outer face: border moved in by the fold radius
    DE = []; flatN = [np.zeros(len(X), bool)]
    for line, dep, wall, *b0 in dents:
        b0 = b0[0] if b0 else 0.
        p, cl, qq = prep(line, 0., 5., 1, 9.); b = (*orient(p, cl, qq, True), 0.); poly = shut(K.plane(b[0]), cl)
        for ins, f in ((0., 0.), (.22 * wall, .1), (.78 * wall, .9), (wall, 1.)): e = lay(b, ins); DE.append(e); DP.append(np.full(len(e), b0 + f * (dep - b0))); flatN.append(np.ones(len(e), bool))
        DE[-1] = DE[-1]; DE.append(('poly', shut(K.plane(lay(b, wall)), cl), dep, poly))
    polys = [d for d in DE if isinstance(d, tuple)]; X = np.vstack([X] + [d for d in DE if not isinstance(d, tuple)]); nfix = len(X)
    qe = [K.plane(e) for e in E]; PQ = [shut(q, b[3]) for q, b in zip(qe, B)]; po = PQ[0]
    vi = np.unique(K.F[use]); vi = vi[inpoly(K.q[vi], po) | ((np.abs(K.X[vi, 1]) < 1e-6) & half)]
    for x in PQ[1:]: vi = vi[~inpoly(K.q[vi], x) & (np.abs(cKDTree(x[:-2] if len(x) > 4 else x).query(K.q[vi])[0]) > 4)]
    if half:  # centre points must lie between the ends of an open border
        c = np.abs(K.X[vi, 1]) < 1e-6; q = K.q[vi]; ins = inpoly(np.c_[q[:, 0], np.full(len(q), .4)], po)
        for x in PQ[1:]: ins &= ~inpoly(np.c_[q[:, 0], np.full(len(q), .4)], x)
        vi = vi[~c | ins]
    d = cKDTree(X).query(K.X[vi])[0]; vi = vi[d > 7.5]; d = d[d > 7.5]; Xc = K.X[vi]; Rc = np.clip(np.sqrt(8 * tol / np.maximum(K.curv[vi], 1e-6)), 7., hmax); Rc = np.minimum(Rc, 5. + .75 * d); kd = cKDTree(Xc)
    for _ in range(3): Rc = np.minimum(Rc, Rc[kd.query(Xc, k=min(8, len(Xc)))[1].reshape(len(Xc), -1)].min(1) * 1.35)  # grade the point spacing smoothly
    c = np.where(np.abs(Xc[:, 1]) < 1e-6)[0] if half else np.zeros(0, int); c = c[np.argsort(-K.q[vi][c, 0])]
    rng = np.random.default_rng(1); od = np.r_[np.arange(nfix), nfix + c, nfix + rng.permutation(np.setdiff1d(np.arange(len(vi)), c))].astype(np.int64); keep = _greedy(np.vstack([X, Xc]), np.r_[np.full(nfix, 5.), Rc], od, nfix); vi = vi[keep[nfix:]]
    P = np.vstack([X, K.X[vi]]); qp = np.vstack([K.plane(X), K.q[vi]]); zc = (np.abs(P[:, 1]) < 1e-6) & half; qp[zc, 1] = 0
    nb = sum(nf); W_ = []; s_ = 0
    for n, b in zip(nf, B): a = np.arange(n if b[3] else n - 1); W_.append(np.c_[s_ + a, s_ + (a + 1) % n]); s_ += n
    W_ = np.vstack(W_); alive = np.ones(len(P), bool)
    for _ in range(8):  # Delaunay; points that crowd a border edge are dropped
        ai = np.where(alive)[0]; T_ = ai[Delaunay(qp[ai]).simplices]; es = np.sort(np.vstack([T_[:, [0, 1]], T_[:, [1, 2]], T_[:, [2, 0]]]), 1); have = np.isin(np.sort(W_, 1) @ [10 ** 7, 1], es @ [10 ** 7, 1])
        if have.all(): break
        m = W_[~have]; c = (qp[m[:, 0]] + qp[m[:, 1]]) / 2; rr = np.linalg.norm(qp[m[:, 0]] - qp[m[:, 1]], axis=1) * .56 + .3; k = cKDTree(qp).query_ball_point(c, rr); k = np.unique(np.concatenate([np.asarray(x, int) for x in k] + [np.zeros(0, int)])).astype(int); k = k[(k >= nb) & alive[k]]
        if not len(k): break
        alive[k] = False
    c = qp[T_].mean(1); ok = inpoly(c, po)
    for x in PQ[1:]: ok &= ~inpoly(c, x)
    a = qp[T_]; ar = (a[:, 1, 0] - a[:, 0, 0]) * (a[:, 2, 1] - a[:, 0, 1]) - (a[:, 2, 0] - a[:, 0, 0]) * (a[:, 1, 1] - a[:, 0, 1]); ok &= np.abs(ar) > 1e-7; T_ = T_[ok]; ar = ar[ok]; T_[ar < 0] = T_[ar < 0][:, ::-1]
    if not s3: T_ = T_[:, ::-1]
    lk = _edges(nf, [b[3] for b in B], [len(d) for d in DE if not isinstance(d, tuple)]); _flip(P, T_, lk)
    N = nor(P)
    if half: c = np.abs(P[:, 1]) < 1e-6; N[c, 1] = 0; N /= np.maximum(np.linalg.norm(N, axis=1), 1e-9)[:, None]
    dep = np.concatenate(DP + [np.zeros(len(vi))]); Nout = N.copy(); fl = np.concatenate(flatN + [np.zeros(len(vi), bool)])
    for _, x, dd, x0 in polys: i = np.arange(nfix, len(P)); j = i[inpoly(qp[i], x)]; dep[j] = dd; k = i[inpoly(qp[i], x0)]; fl[k] = fl[k] | (dep[k] == 0)
    P = P + N * (off - dep[:, None]); Nout[fl] = 0; B = [(b[0] + b[2] * off, *b[1:]) for b in B]
    e = np.vstack([T_[:, [0, 1]], T_[:, [1, 2]], T_[:, [2, 0]]]); ks = set(map(tuple, e.tolist())); bd = {(a, b) for a, b in ks if (b, a) not in ks}; want = set(); s = 0
    for n, b in zip(nf, B): want |= {(s + i, s + (i + 1) % n) for i in range(n if b[3] else n - 1)}; s += n
    miss = want - bd; cen_ = {(a, b) for a, b in bd - want if half and abs(P[a, 1]) < 1e-6 and abs(P[b, 1]) < 1e-6}
    if (miss or (bd - want - cen_)) and os.environ.get('PDBG'):
        for a, b in list(miss)[:4]: j = cKDTree(qp).query(qp[[a, b]].mean(0), k=9)[1]; print('edge', a, b, 'both ways' if (b, a) in ks and (a, b) in ks else 'none' if (a, b) not in ks else '', 'nb', nb, [(int(i), np.round(qp[i], 1).tolist(), np.round(P[i], 1).tolist(), bool(alive[i])) for i in j])
    if miss or (bd - want - cen_): raise ValueError(f'panel border broken: missing {len(miss)} of {len(want)}, extra {len(bd - want - cen_)} at {[np.round(P[a]).tolist() for a, _ in list(miss)[:3]]}')
    base = len(P); V, NN, Fc = [P, P - N * t], [Nout, np.where(fl[:, None], 0, -N)], [T_, T_[:, ::-1] + base]; tot = 2 * base; s = 0; plate = lambda b: b[4] <= t + 1e-6  # glass and lenses: plain edge
    LV = [[(fold * .3, fold * .3), (0., fold), (0., t - fold), (fold * .3, t - fold * .3)] if plate(b) else [(fold * .3, fold * .3), (0., fold), (0., None), (t, None), (t, t + fold)] for b in B]  # (inset, depth)
    for b, n, lev in zip(B, nf, LV):
        idx = [np.arange(s, s + n)]
        for ins, dp in lev:
            R_ = ring(b, ins, b[4] if dp is None else dp)
            if not b[3]: R_[[0, -1], 1] = 0.
            V.append(R_); NN.append(np.zeros_like(R_)); idx.append(np.arange(tot, tot + n)); tot += n
        idx.append(np.arange(base + s, base + s + n)); i = np.arange(n if b[3] else n - 1); j = (i + 1) % n
        for u, w in zip(idx[:-1], idx[1:]): Fc += [np.c_[u[j], u[i], w[i]], np.c_[u[j], w[i], w[j]]]
        s += n
    V, NN, Fc = np.vstack(V), np.vstack(NN), np.vstack(Fc)
    if half:
        m = len(V); c = np.abs(V[:, 1]) < 1e-6; mp = np.where(c, np.arange(m), np.arange(m) + m); V, NN, Fc = np.vstack([V, V * [1, -1, 1]]), np.vstack([NN, NN * [1, -1, 1]]), np.vstack([Fc, mp[Fc[:, ::-1]]])
    u, inv = np.unique(Fc, return_inverse=True); V, NN, Fc = V[u], NN[u], inv.reshape(-1, 3); return solid(V, Fc, NN)


def _edges(nf, closed, extra=()):
    o = []; s = 0
    for n, c in zip(nf, closed): a = np.arange(n if c else n - 1); o.append(np.c_[s + a, s + (a + 1) % n]); s += n
    for n in extra: a = np.arange(n - 1); o.append(np.c_[s + a, s + a + 1]); s += n
    e = np.sort(np.vstack(o), 1); return np.sort(e[:, 0] * 10 ** 7 + e[:, 1])


@njit(cache=True)
def _flip(X, F, lock, it=8):
    """edge flips towards a 3D Delaunay mesh (the plane map is not isometric)"""
    m = len(F)
    for _ in range(it):
        keys = np.empty(3 * m, np.int64)
        for t in range(m):
            for k in range(3): a, b = F[t, k], F[t, (k + 1) % 3]; keys[t * 3 + k] = (a * 10 ** 7 + b) if a < b else (b * 10 ** 7 + a)
        o = np.argsort(keys); used = np.zeros(m, np.bool_); c = 0
        for q in range(3 * m - 1):
            i, j = o[q], o[q + 1]
            if keys[i] != keys[j]: continue
            s = np.searchsorted(lock, keys[i])
            if s < len(lock) and lock[s] == keys[i]: continue
            t1, k1, t2, k2 = i // 3, i % 3, j // 3, j % 3
            if used[t1] or used[t2]: continue
            a, b, p = F[t1, k1], F[t1, (k1 + 1) % 3], F[t1, (k1 + 2) % 3]; r = F[t2, (k2 + 2) % 3]; u, v = X[a] - X[p], X[b] - X[p]; w, z = X[a] - X[r], X[b] - X[r]
            c1 = (u * v).sum() / np.sqrt((u * u).sum() * (v * v).sum() + 1e-12); c2 = (w * z).sum() / np.sqrt((w * w).sum() * (z * z).sum() + 1e-12)
            if np.arccos(max(-1., min(1., c1))) + np.arccos(max(-1., min(1., c2))) > np.pi + 1e-3:
                n0 = np.cross(X[b] - X[a], X[p] - X[a]); n1, n2 = np.cross(X[r] - X[p], X[b] - X[p]), np.cross(X[a] - X[p], X[r] - X[p]); l0 = np.sqrt((n0 * n0).sum())
                if (n1 * n0).sum() <= .2 * l0 * np.sqrt((n1 * n1).sum()) or (n2 * n0).sum() <= .2 * l0 * np.sqrt((n2 * n2).sum()): continue
                F[t1] = np.array([p, r, b]); F[t2] = np.array([p, a, r]); used[t1] = used[t2] = True; c += 1
        if c == 0: break


def solid(V, F, N=None):
    """closed mesh with optional vertex normals -> S"""
    p = np.c_[V, N if N is not None else np.zeros_like(V)].astype(np.float32); me = m3.Mesh(vert_properties=p, tri_verts=np.asarray(F, np.uint32)); me.merge(); m = MF(me)
    if m.status() != m3.Error.NoError: raise ValueError(f'bad panel {m.status()} v{len(V)} f{len(F)}')
    return S(m)


# ------------------------------------------------------------------ lamps, seals, trim
def closed_rs(P, n):
    """closed 3D loop with n evenly spaced points"""
    P = np.vstack([P, P[:1]]); d = alen(P); u = np.linspace(0, d[-1], n, endpoint=False); return np.stack([np.interp(u, d, P[:, i]) for i in range(3)], 1)
def loft(Ls): return S(rings(Ls))
def cup(loop, depths, c, r, t=1.5, n=72, ins=4.):
    """bowl behind a lamp opening: loop -> circle radius r around c; depths = [(fraction towards the circle, fraction of the way back)]"""
    P = closed_rs(np.asarray(loop, float), n); m = P.mean(0); c = np.asarray(c, float); a = unit(c - m); F = frame(a, None, c); u = (P - m) @ F[:3, :2]; th = np.arctan2(u[:, 1], u[:, 0]); C = c + r * (np.cos(th)[:, None] * F[:3, 0] + np.sin(th)[:, None] * F[:3, 1]); e = P - m; e = e - (e @ a)[:, None] * a; e /= np.linalg.norm(e, axis=1)[:, None]
    def lay(o): L = [P - e * (ins - o) - a * 1.0 if False else P - e * (ins - o)]; L += [(P - e * (ins - o)) * (1 - f) * 1. + (C + e * o) * f + a * ((c - m) @ a) * 0 for f, _ in depths]; return L
    def mk_(o, ext_):
        L = []
        for f, g in [(0., 0.)] + list(depths): q = (P - e * (ins - o)) * (1 - f) + (C + e * o) * f; k = (q - m) @ a; L.append(q + a[None] * (((P - m) @ a) * (1 - g) + ((c - m) @ a) * g - k)[:, None])
        L[-1] = L[-1] + a * o
        if ext_: L = [L[0] - a * ext_] + L
        return loft(L)
    return mk_(t, 0) - mk_(0., 3.)
def seal(path, w, h, off=0., closed=False, r=1.2, half=False, side=0., step=9.):
    """rubber strip lying on the skin along a 3D line: w across, h high, centred off mm above the surface"""
    K = skin(); p = np.asarray(path, float); p = np.vstack([p, p[:1]]) if closed else p; p = resample(p, step); p = p[:-1] if closed else p; q = K.on(p); n = K.nor(q)
    if half: q = np.vstack([q, q[-2::-1] * [1, -1, 1]]) if abs(q[-1, 1]) < 1 else np.vstack([q[:0:-1] * [1, -1, 1], q]); n = np.vstack([n, n[-2::-1] * [1, -1, 1]]) if abs(q[-1, 1]) < 1 and False else K.nor(q * np.where(q[:, 1:2] < 0, [1, -1, 1], [1, 1, 1])) * np.where(q[:, 1:2] < 0, [1, -1, 1], [1, 1, 1])
    t = np.gradient(q, axis=0) if not closed else np.roll(q, -1, 0) - np.roll(q, 1, 0); t /= np.linalg.norm(t, axis=1)[:, None]; b = np.cross(n, t); b /= np.linalg.norm(b, axis=1)[:, None]; sec = rrect(w, h, r)[0]; L = [q[i] + sec[:, :1] * b[i] + sec[:, 1:] * n[i] + n[i] * off + b[i] * side for i in range(len(q))]; return S(rings(L, closed))


def plain(s, tol=.02):
    """the same solid without the surface normals of the skin panels, so that it can be stored as one closed mesh"""
    me = s.m.to_mesh(); v = np.asarray(me.vert_properties)[:, :3]; i = np.arange(len(v)); a, b = np.asarray(me.merge_from_vert, int), np.asarray(me.merge_to_vert, int); i[a] = b; t = i[np.asarray(me.tri_verts)]; u, k = np.unique(t, return_inverse=True)
    return S(MF(m3.Mesh(vert_properties=v[u].astype(np.float32), tri_verts=k.reshape(-1, 3).astype(np.uint32))).simplify(tol))


def under_skin(off=4., zb=-420.):
    """solid of everything inside the outer skin, kept off mm away from it (used to trim the body structure)"""
    K = skin(); X = K.X - K.vn * off; c = np.abs(K.X[:, 1]) < 1e-6; X[c, 1] = 0; F = K.F; e = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]); ks = set(map(tuple, e.tolist())); bd = {a: b for a, b in ks if (b, a) not in ks and not (c[a] and c[b])}
    m = len(X); mp = np.where(c, np.arange(m), np.arange(m) + m); V = np.vstack([X, X * [1, -1, 1]]); Fc = [F, mp[F[:, ::-1]]]; nx = dict(bd); nx.update({int(mp[b]): int(mp[a]) for a, b in bd.items()}); s = next(iter(nx)); L = [s]
    while nx[L[-1]] != s: L.append(nx[L[-1]])
    L = np.array(L); n = len(L); low = V[L].copy(); low[:, 2] = zb; base = len(V); V = np.vstack([V, low]); i = np.arange(n); j = (i + 1) % n; Fc += [np.c_[L[j], L[i], base + i], np.c_[L[j], base + i, base + j]]
    t = capidx([low[:, :2]]); w = np.array([area2(low[x][:, :2]) for x in t]); t = np.where((w > 0)[:, None], t[:, ::-1], t); Fc.append(t + base); q = MF(m3.Mesh(vert_properties=V.astype(np.float32), tri_verts=np.vstack(Fc).astype(np.uint32)))
    if q.status() != m3.Error.NoError: raise ValueError(f'under_skin {q.status()}')
    q = q if q.volume() > 0 else MF(m3.Mesh(vert_properties=V.astype(np.float32), tri_verts=np.vstack(Fc)[:, ::-1].astype(np.uint32))); return S(q.simplify(.8))
