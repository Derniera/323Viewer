"""Geometry core for the Mazda 323 BA model.  Units: mm.

S     solid = exact mesh CSG (manifold) + optional recipe tree that step.py replays in OpenCascade (STEP export)
Cast  signed-distance-field modelling for castings / forgings / pressings (soft blends, wall offsets)
"""
import math
import numpy as np
import manifold3d as m3
import mapbox_earcut as earcut
from numba import njit, prange

MF, CS = m3.Manifold, m3.CrossSection
pi = math.pi
AX = dict(x=(1, 0, 0), y=(0, 1, 0), z=(0, 0, 1))
AX.update({'-' + k: tuple(-c for c in v) for k, v in list(AX.items())})
TOL = 0.05


def A(*a): return np.array(a if len(a) > 1 else a[0], float)
def unit(v): v = np.asarray(v, float); return v / np.linalg.norm(v)
def ax(a): return unit(AX[a]) if isinstance(a, str) else unit(a)
def cosd(a): return math.cos(math.radians(a))
def sind(a): return math.sin(math.radians(a))
def tand(a): return math.tan(math.radians(a))


def frame(z='z', x=None, p=(0, 0, 0)):
    """4x4 whose local z runs along z; local x as close to x as possible."""
    z = ax(z)
    if x is None:
        x = (1, 0, 0) if abs(z[0]) < .9 else (0, 1, 0)
        if abs(z[0]) >= .9 or abs(z[1]) >= .9: x = (0, 0, 1) if abs(z[2]) < .5 else (1, 0, 0)
    x = ax(x); x = unit(x - z * (x @ z)); F = np.eye(4)
    F[:3, 0], F[:3, 1], F[:3, 2], F[:3, 3] = x, np.cross(z, x), z, p
    return F


def T(x=0, y=0, z=0): F = np.eye(4); F[:3, 3] = (x, y, z) if np.isscalar(x) else x; return F


def R(a, deg, about=(0, 0, 0)):
    k = ax(a); t = math.radians(deg); K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    F = np.eye(4); F[:3, :3] = np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K
    about = np.asarray(about, float); F[:3, 3] = about - F[:3, :3] @ about
    return F


def mirror(a='y'): F = np.eye(4); k = ax(a); F[:3, :3] -= 2 * np.outer(k, k); return F


def nseg(r, tol=TOL):
    r = max(abs(r), .05)
    return int(max(12, 4 * math.ceil(math.pi / math.acos(max(-1, 1 - min(tol, r) / r)) / 4)))


# ------------------------------------------------------------------ 2D profiles
def prof(pts, tol=TOL):
    """pts: (x,y) or (x,y,r) corner radius.  -> polyline Nx2, list of exact edges"""
    P = [A(p[0], p[1]) for p in pts]; n = len(P); out = []; ends = []
    for i, p in enumerate(pts):
        r = p[2] if len(p) > 2 else 0
        a, b = P[i - 1] - P[i], P[(i + 1) % n] - P[i]
        la, lb = np.hypot(*a), np.hypot(*b)
        if r <= 0 or la < 1e-9 or lb < 1e-9: out.append(P[i]); ends.append((P[i], None, P[i])); continue
        a, b = a / la, b / lb; c = np.clip(a @ b, -1, 1); ang = math.acos(c)
        if ang > math.pi - 1e-3 or ang < 1e-3: out.append(P[i]); ends.append((P[i], None, P[i])); continue
        t = min(r / math.tan(ang / 2), .499 * la if len(pts[i - 1]) > 2 else .999 * la, .499 * lb if len(pts[(i + 1) % n]) > 2 else .999 * lb)
        r = t * math.tan(ang / 2)
        p1, p2 = P[i] + a * t, P[i] + b * t; o = P[i] + unit(a + b) * r / math.sin(ang / 2)
        sw = math.pi - ang; k = max(2, math.ceil(sw / (2 * math.pi) * nseg(r, tol))); u, v = p1 - o, p2 - o
        for j in range(k + 1):
            f = j / k; out.append(o + (math.sin((1 - f) * sw) * u + math.sin(f * sw) * v) / math.sin(sw))
        ends.append((p1, o + unit(u + v) * r, p2))
    e = []
    for i in range(n):
        p1, mid, p2 = ends[i]
        if mid is not None: e.append(('A', p1, mid, p2))
        q = ends[(i + 1) % n][0]
        if np.hypot(*(q - p2)) > 1e-7: e.append(('L', p2, q))
    out = np.array(out); keep = np.hypot(*(out - np.roll(out, 1, 0)).T) > 1e-7
    return out[keep], e


def circ(d, x=0, y=0, n=None):
    n = n or nseg(d / 2); t = np.arange(n) * 2 * pi / n
    return np.c_[x + d / 2 * np.cos(t), y + d / 2 * np.sin(t)]


def area2(p): x, y = p.T; return .5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def loops(shape):
    """normalise a 2D shape -> list of (polyline, edges|None), outer first"""
    if isinstance(shape, CS): return [(np.asarray(p, float), None) for p in shape.to_polygons()]
    if isinstance(shape, np.ndarray): return [(shape, None)]
    if isinstance(shape, tuple) and len(shape) == 2 and isinstance(shape[1], list) and shape[1] and isinstance(shape[1][0], tuple) and shape[1][0][0] in ('A', 'L', 'C'): return [shape]
    if np.isscalar(shape[0][0]): return [prof(shape)]
    r = []
    for s in shape: r += loops(s)
    return r


def disc(d, x=0, y=0): return (circ(d, x, y), [('C', A(x, y), d / 2)])


def slot(L, w, x=0, y=0, ang=0):
    """obround, L = overall length"""
    a = (L - w) / 2; c, s = cosd(ang), sind(ang); q = [(-a - w / 2, -w / 2, w / 2), (a + w / 2, -w / 2, w / 2), (a + w / 2, w / 2, w / 2), (-a - w / 2, w / 2, w / 2)]
    return prof([(x + c * u - s * v, y + s * u + c * v, r) for u, v, r in q])


def rrect(w, h, r=0, x=0, y=0): return prof([(x - w / 2, y - h / 2, r), (x + w / 2, y - h / 2, r), (x + w / 2, y + h / 2, r), (x - w / 2, y + h / 2, r)])


def region(*pos, neg=()):
    """2D boolean union(pos) - union(neg) -> CrossSection"""
    g = lambda s: [s] if isinstance(s, np.ndarray) else [s[0]] if isinstance(s, tuple) and isinstance(s[0], np.ndarray) else [q for q, _ in loops(s)]
    f = lambda L: CS.batch_boolean([CS([p if area2(p) > 0 else p[::-1]]) for s in L for p in g(s)], m3.OpType.Add)
    c = f(pos)
    return c - f(neg) if neg else c


# ------------------------------------------------------------------ mesh assembly helpers
def mk(v, f):
    v = np.asarray(v, np.float32); f = np.asarray(f, np.uint32)
    me = m3.Mesh(vert_properties=v, tri_verts=f); me.merge(); m = MF(me)
    if m.status() != m3.Error.NoError: raise ValueError(f'bad mesh {m.status()} v{len(v)} f{len(f)}')
    return m if m.volume() >= 0 else MF(m3.Mesh(vert_properties=v, tri_verts=f[:, ::-1].copy()))


def capidx(ls):
    """triangulate loops (outer first, holes after) -> index triples into the concatenated loops"""
    v = np.vstack(ls).astype(np.float64); e = np.cumsum([len(l) for l in ls]).astype(np.uint32)
    return earcut.triangulate_float64(v, e).reshape(-1, 3)


def rings(L, closed=False, cap=True):
    """skin a list of equally sized 3D loops (any simple, also concave, section)"""
    L = [np.asarray(l, float) for l in L]; n = len(L[0]); k = len(L)
    newell = lambda l: np.cross(l, np.roll(l, -1, 0)).sum(0); m = [0, 1] if len(L) > 1 else [0, 0]
    if newell(L[0]) @ (L[1].mean(0) - L[0].mean(0)) < 0: L = [l[::-1] for l in L]
    v = np.vstack(L); f = []; i = np.arange(n); j = (i + 1) % n
    for a in range(k if closed else k - 1):
        b = (a + 1) % k; f += [np.c_[a * n + i, a * n + j, b * n + j], np.c_[a * n + i, b * n + j, b * n + i]]
    if not closed and cap:
        for a, flip in ((0, True), (k - 1, False)):
            l = L[a]; F = frame(unit(newell(l - l.mean(0))), None, l.mean(0)); q = (l - F[:3, 3]) @ F[:3, :2]; t = capidx([q]); w = np.array([area2(q[x]) for x in t])
            t = np.where((w > 0)[:, None], t, t[:, ::-1]); f.append((t[:, ::-1] if flip else t) + a * n)
    return mk(v, np.vstack(f))


# ------------------------------------------------------------------ solids
class S:
    """m: manifold; t: recipe tree or None; f: measurable round features [hole?, x,y,z, ax,ay,az, d, len, label]"""
    __slots__ = ('m', 't', 'f')
    def __init__(s, m, t=None, f=()): s.m, s.t, s.f = m, t, list(f)
    def __add__(a, b): return S(a.m + b.m, ('u', a.t, b.t) if a.t and b.t else None, a.f + b.f)
    def __sub__(a, b):
        bs = [x for x in (b if isinstance(b, (list, tuple)) else [b]) if x is not None]
        if not bs: return a
        return S(MF.batch_boolean([a.m] + [x.m for x in bs], m3.OpType.Subtract), ('d', a.t, [x.t for x in bs]) if a.t and all(x.t for x in bs) else None,
                 a.f + [[1] + q[1:] for x in bs for q in x.f])
    def __and__(a, b): return S(a.m ^ b.m, ('i', a.t, b.t) if a.t and b.t else None, a.f + b.f)
    def xf(s, F):
        F = np.asarray(F, float); f = []
        for q in s.f:
            p = F[:3, :3] @ q[1:4] + F[:3, 3]; d = F[:3, :3] @ q[4:7]; f.append([q[0], *p, *d, *q[7:]])
        return S(s.m.transform(F[:3, :4]), ('x', F, s.t) if s.t else None, f)
    def at(s, x=0, y=0, z=0): return s.xf(T(x, y, z))
    def rot(s, a, deg, about=(0, 0, 0)): return s.xf(R(a, deg, about))
    def mir(s, a='y'): return s.xf(mirror(a))
    def cut(s, n, off):
        """keep the half space n.x <= off"""
        return S(s.m.trim_by_plane(tuple(-ax(n)), -off), ('h', ax(n), off, s.t) if s.t else None, s.f)
    def bb(s): return np.array(s.m.bounding_box()).reshape(2, 3)
    def __repr__(s): return f'S({s.m.num_tri()}t {np.round(s.bb().ravel(), 1).tolist()} {s.m.status()})'


def main_part(s, f=.05):
    """drops loose crumbs left by cuts: pieces smaller than f times the largest one"""
    C = s.m.decompose(); v = max(c.volume() for c in C); K = [c for c in C if c.volume() > f * v]; return s if len(K) == len(C) else S(MF.batch_boolean(K, m3.OpType.Add), None, s.f)


def U(*a):
    L = [x for y in a for x in (y if isinstance(y, (list, tuple)) else [y]) if x is not None]
    return S(MF.batch_boolean([x.m for x in L], m3.OpType.Add), ('U', [x.t for x in L]) if all(x.t for x in L) else None, [q for x in L for q in x.f])


def rev(pts, p=(0, 0, 0), a='z', ang=360, lab='', log=True, x=None):
    """revolve profile (r,z[,fillet]) about axis a through p; r>=0"""
    P, e = prof(pts); rm = P[:, 0].max(); n = nseg(rm)
    if area2(P) < 0: P = P[::-1]
    m = MF.revolve(CS([P]), n, ang); f = []
    if log:
        ccw = area2(np.array([q[:2] for q in pts], float)) > 0
        for i in range(len(pts)):
            q, w = pts[i - 1], pts[i]
            if abs(q[0] - w[0]) < 1e-6 and q[0] > .7 and abs(q[1] - w[1]) > .7:
                hole = (w[1] < q[1]) == ccw; f.append([int(hole), 0, 0, min(q[1], w[1]), 0, 0, 1, 2 * q[0], abs(q[1] - w[1]), lab])
    return S(m, ('r', e, ang), f).xf(frame(a, x, p))


def cyl(d, h, p=(0, 0, 0), a='z', d2=None, c=0, r=0, lab='', log=True):
    """cylinder/cone from p along a; c chamfer or r fillet on both rims"""
    R1, R2 = d / 2, (d if d2 is None else d2) / 2
    if c: q = [(0, 0), (R1 - c, 0), (R1, c), (R2, h - c), (R2 - c, h), (0, h)]
    elif r: q = [(0, 0), (R1, 0, r), (R2, h, r), (0, h)]
    else: q = [(0, 0), (R1, 0), (R2, h), (0, h)]
    if R2 < 1e-6: q = [(0, 0), (R1, 0), (0, h)]
    if R1 < 1e-6: q = [(0, 0), (R2, h), (0, h)]
    return rev(q, p, a, lab=lab, log=log)


def tub(D, d, h, p=(0, 0, 0), a='z', c=0, lab=''):
    q = [(d / 2, 0), (D / 2 - c, 0), (D / 2, c), (D / 2, h - c), (D / 2 - c, h), (d / 2, h)] if c else [(d / 2, 0), (D / 2, 0), (D / 2, h), (d / 2, h)]
    return rev(q, p, a, lab=lab)


def sph(d, p=(0, 0, 0)): return S(MF.sphere(d / 2, nseg(d / 2)).translate(tuple(p)), ('s', d / 2, A(p)))


def tor(D, d, p=(0, 0, 0), a='z', n=None):
    """ring: mean diameter D, wire d"""
    k = max(10, nseg(d / 2) if n is None else n); t = np.arange(k) * 2 * pi / k
    return S(MF.revolve(CS([np.c_[D / 2 + d / 2 * np.cos(t), d / 2 * np.sin(t)]]), nseg(D / 2)), ('t', D / 2, d / 2)).xf(frame(a, None, p))


def ext(shape, h, p=(0, 0, 0), a='z', x=None, c=0, sc=None, tw=0, lab='', mid=False):
    """extrude a 2D shape along a from p.  c = edge chamfer top+bottom (use -c for top only)"""
    ls = loops(shape); z0 = -h / 2 if mid else 0; f = []
    for q, e in ls[0:]:
        if e and len(e) == 1 and e[0][0] == 'C': f.append([int(q is not ls[0][0]), *e[0][1], z0, 0, 0, 1, 2 * e[0][2], h, lab])
    if sc is not None or tw or (len(ls) > 1 and c == 0) or isinstance(shape, CS) and c == 0:
        o = [q if (area2(q) > 0) == (i == 0) else q[::-1] for i, (q, e) in enumerate(ls)] if not isinstance(shape, CS) else None
        cs = shape if isinstance(shape, CS) else CS(o, m3.FillRule.EvenOdd) if hasattr(m3, 'FillRule') else CS([o[0]]) - (CS.batch_boolean([CS([q[::-1]]) for q in o[1:]], m3.OpType.Add) if len(o) > 1 else CS())
        m = MF.extrude(cs, h, int(abs(tw) / 4) + (1 if tw else 0), tw, (sc, sc) if np.isscalar(sc) else sc or (1., 1.)).translate((0, 0, z0))
    else:
        top = abs(c); bot = c if c > 0 else 0; o = [q if (area2(q) > 0) == (i == 0) else q[::-1] for i, (q, e) in enumerate(ls)]
        lev = ([(z0, bot), (z0 + bot, 0)] if bot else [(z0, 0)]) + ([(z0 + h - top, 0), (z0 + h, top)] if top else [(z0 + h, 0)])
        V, Fc, b = [], [], 0
        for zz, ins in lev:
            for q in o: V.append(np.c_[inset(q, ins) if ins else q, np.full(len(q), zz)])
        N = sum(map(len, o)); tr = capidx([inset(q, bot) if bot else q for q in o]); w = np.array([area2(np.vstack(o)[t]) for t in tr])
        tr = np.where((w > 0)[:, None], tr, tr[:, ::-1]); Fc.append(tr[:, ::-1])
        for k in range(len(lev) - 1):
            s = 0
            for q in o:
                n = len(q); i = np.arange(n); j = (i + 1) % n; u, v = k * N + s, (k + 1) * N + s
                Fc += [np.c_[u + i, u + j, v + j], np.c_[u + i, v + j, v + i]]; s += n
        Fc.append(tr + (len(lev) - 1) * N); m = mk(np.vstack(V), np.vstack(Fc))
    es = [e if e else [('P', q)] for q, e in ls]
    return S(m, ('e', es, h, z0, c) if sc is None and not tw else None, f).xf(frame(a, x, p))


def inset(q, c):
    """move a closed polyline inwards (to the left of travel) by c with mitred corners"""
    a = q - np.roll(q, 1, 0); b = np.roll(q, -1, 0) - q; n = lambda e: np.c_[-e[:, 1], e[:, 0]] / np.maximum(np.hypot(*e.T), 1e-12)[:, None]
    na, nb = n(a), n(b); s = na + nb; k = np.maximum((s * na).sum(1), .5)
    return q + s / k[:, None] * c


def box(sx, sy, sz, p=(0, 0, 0), r=0, c=0, a='z', x=None, cen=True):
    """box centred on p (cen) or standing on p; r = rounded vertical edges, c = edge chamfer"""
    s = ext([(-sx / 2, -sy / 2, r), (sx / 2, -sy / 2, r), (sx / 2, sy / 2, r), (-sx / 2, sy / 2, r)] if r else [(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)], sz, c=c)
    return s.xf(frame(a, x, p) @ T(0, 0, -sz / 2 if cen else 0))


def hexa(af, h, p=(0, 0, 0), a='z', c=.8, x=None):
    """hex prism with the usual turned chamfer"""
    R1 = af / math.sqrt(3); t = np.arange(6) * pi / 3 + pi / 6
    s = ext(np.c_[R1 * np.cos(t), R1 * np.sin(t)], h)
    if c: s = s & rev([(0, 0), (R1 + .1, 0), (R1 + .1, h - c), (af / 2 * .94, h), (0, h)], log=False)
    return s.xf(frame(a, x, p))


# ------------------------------------------------------------------ paths and sweeps
def fillet_path(pts, Rb):
    """3D polyline with bend radius -> dense points"""
    P = [np.asarray(p[:3], float) for p in pts]; out = [P[0]]
    for i in range(1, len(P) - 1):
        r = pts[i][3] if len(pts[i]) > 3 else Rb
        a, b = P[i - 1] - P[i], P[i + 1] - P[i]; la, lb = np.linalg.norm(a), np.linalg.norm(b); a, b = a / la, b / lb
        c = np.clip(a @ b, -1, 1); an = math.acos(c)
        if r <= 0 or an > math.pi - .01: out.append(P[i]); continue
        t = min(r / math.tan(an / 2), .48 * la, .48 * lb); r = t * math.tan(an / 2); o = P[i] + unit(a + b) * r / math.sin(an / 2)
        u, v = P[i] + a * t - o, P[i] + b * t - o; sw = math.pi - an; k = max(2, int(math.degrees(sw) / 9))
        out += [o + (math.sin((1 - j / k) * sw) * u + math.sin(j / k * sw) * v) / math.sin(sw) for j in range(k + 1)]
    out.append(P[-1]); out = np.array(out)
    return out[np.r_[True, np.linalg.norm(np.diff(out, axis=0), axis=1) > 1e-6]]


def spline(pts, n=12):
    """centripetal-ish Catmull-Rom through pts"""
    P = np.array([p[:3] for p in pts], float); P = np.vstack([2 * P[0] - P[1], P, 2 * P[-1] - P[-2]]); o = []
    for i in range(1, len(P) - 2):
        a, b, c, d = P[i - 1:i + 3]
        for t in np.linspace(0, 1, n, endpoint=False): o.append(.5 * ((2 * b) + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (3 * b - a - 3 * c + d) * t ** 3))
    o.append(P[-2]); return np.array(o)


def thin(P, tol, lmax):
    """keeps only the points of a dense smooth path that its shape needs (chord error below tol, steps below lmax)"""
    P = np.asarray(P, float); keep = np.zeros(len(P), bool); keep[[0, 1, -2, -1]] = True; st = [(1, len(P) - 2)]
    while st:
        a, b = st.pop()
        if b - a < 2: continue
        d = P[b] - P[a]; l = np.linalg.norm(d); q = P[a + 1:b] - P[a]; e = np.linalg.norm(q - (q @ d)[:, None] * d / max(l * l, 1e-12), axis=1) if l > 1e-9 else np.linalg.norm(q, axis=1); k = int(e.argmax()) + a + 1
        if e.max() > tol or l > lmax: k = k if e.max() > tol else (a + b) // 2; keep[k] = True; st += [(a, k), (k, b)]
    return P[keep]


def frames(P, up=None, closed=False):
    """parallel transport frames: tangents, normals, binormals"""
    n = len(P); t = np.gradient(P, axis=0) if not closed else np.roll(P, -1, 0) - np.roll(P, 1, 0)
    if not closed: t[0], t[-1] = P[1] - P[0], P[-1] - P[-2]
    t /= np.linalg.norm(t, axis=1)[:, None]
    if up is None: up = (0, 0, 1) if abs(t[0][2]) < .8 else (1, 0, 0)
    u = unit(np.asarray(up, float) - t[0] * (np.asarray(up, float) @ t[0])); N = [u]
    for i in range(1, n):
        v = N[-1] - t[i] * (N[-1] @ t[i]); N.append(unit(v))
    N = np.array(N); return t, N, np.cross(t, N)


def sweep(sec, path, up=None, closed=False, scale=None, twist=None):
    """sweep closed 2D section (x->normal, y->binormal) along dense path"""
    P = np.asarray(path, float); t, N, B = frames(P, up, closed); L = []
    for i in range(len(P)):
        s = np.asarray(sec, float) * (scale[i] if scale is not None else 1)
        if twist is not None: c, d = math.cos(twist[i]), math.sin(twist[i]); s = s @ np.array([[c, d], [-d, c]])
        L.append(P[i] + s[:, :1] * N[i] + s[:, 1:] * B[i])
    return S(rings(L, closed))


def pipe(pts, d, di=0, Rb=None, sp=False, n=None, up=None, log=True, dd=None):
    """round bar / tube along points with bend radius Rb (or spline); di = inner diameter"""
    P = (thin(np.array([p[:3] for p in pts], float) if len(pts) > 60 else spline(pts), max(.03, d * .004), 3. * d) if sp and dd is None else spline(pts) if sp else fillet_path(pts, Rb if Rb is not None else 1.5 * d))
    k = n or max(10, nseg(d / 2, .08)); s = sweep(circ(d, n=k), P, up, scale=dd)
    if di:
        Q = P.copy(); Q[0] -= unit(P[1] - P[0]) * .5; Q[-1] += unit(P[-1] - P[-2]) * .5; s = s - sweep(circ(di, n=k), Q, up, scale=dd)
    s.t = ('p', [tuple(map(float, q)) for q in pts], d, di, Rb if Rb is not None else 1.5 * d) if not sp and dd is None else None
    if log:
        for a, b in ((P[0], P[1]), (P[-1], P[-2])): s.f.append([0, *a, *unit(b - a), d, 1, 'pipe']);
        if di: s.f.append([1, *P[0], *unit(P[1] - P[0]), di, 1, 'pipe bore'])
    return s


def helix(r, pitch, turns, z0=0, n=40, ph=0):
    t = np.linspace(0, turns, int(turns * n) + 1); return np.c_[r * np.cos(2 * pi * t + ph), r * np.sin(2 * pi * t + ph), z0 + pitch * t]


def spring(d, D, H, coils, dead=1.0, n=30, k=10, taper=None, left=False):
    """compression spring standing on z=0; D mean diameter, H height, coils total incl. dead coils per end, ends ground"""
    t = np.linspace(0, coils, int(coils * n) + 1); act = coils - 2 * dead; p = (H - 2 * d * dead - 0) / act if act > 0 else d
    e = .35; w = 1 / (1 + np.exp(-(t - dead) / (e / 4))) * 1 / (1 + np.exp((t - coils + dead) / (e / 4))); dz = d * 1.0 + (p - d) * w
    z = np.r_[0, np.cumsum(.5 * (dz[1:] + dz[:-1]) * np.diff(t))]; z = z * (H - .0) / z[-1]
    r = D / 2 * (np.ones_like(t) if taper is None else np.interp(t / coils, *zip(*taper))); s = -1 if left else 1
    q = np.c_[r * np.cos(2 * pi * t), s * r * np.sin(2 * pi * t), z]
    w = sweep(circ(d, n=k), q, up=(1, 0, 0)).cut('z', H - d * .15).cut('-z', -d * .15); w.f.append([0, 0, 0, 0, 0, 0, 1, D + d, H, 'spring outside dia']); return w.at(0, 0, 0)


# ------------------------------------------------------------------ gears
def involute(z, m, x=0, al=20, ha=1.0, hf=1.25, n=5, back=0):
    """transverse tooth polygon, module m"""
    r = z * m / 2; rb = r * cosd(al); ra = r + (ha + x) * m; rf = r - (hf - x) * m; s = pi / (2 * z) + 2 * x * tand(al) / z - back / (2 * r); inv = lambda a: math.tan(a) - a
    a0 = inv(math.radians(al)); P = []
    rr = np.linspace(max(rb, rf + .15 * m), ra, n); th = [s + a0 - inv(math.acos(min(1, rb / q))) for q in rr]
    for i in range(z):
        c = 2 * pi * i / z; side = [(q, -t) for q, t in zip(rr, th)] + [(q, t) for q, t in zip(rr[::-1], th[::-1])]
        g = pi / z; P += [(rf, -g + (g - th[0]) * .35)] + side + [(rf, g - (g - th[0]) * .35)]
        P[-len(side) - 2:] = [(q * math.cos(c + t), q * math.sin(c + t)) for q, t in P[-len(side) - 2:]]
    return np.array(P)


def gear(z, mn, b, beta=0, p=(0, 0, 0), a='z', x=0, al=20, hand=1, c=None, ph=0, n=4, ha=1.0):
    """helical spur gear blank (no bore); mn normal module, beta helix deg, ph phase deg"""
    mt = mn / cosd(beta); q = involute(z, mt, x, math.degrees(math.atan(tand(al) / cosd(beta))), ha * cosd(beta), 1.25 * cosd(beta), n); tw = hand * math.degrees(2 * b * tand(beta) / (z * mt))
    s = MF.extrude(CS([q]).rotate(ph - tw / 2), b, max(1, int(abs(tw) / 3) + 1) if beta else 0, tw); ra = z * mt / 2 + mn * (ha + x); c = mn * .35 if c is None else c
    k = S(s) & S(MF.revolve(CS([A((0, 0), (ra - c, 0), (ra + .01, c), (ra + .01, b - c), (ra - c, b), (0, b))]), nseg(ra))); k.f = [[0, 0, 0, 0, 0, 0, 1, 2 * ra, b, f'gear {z}T tip dia'], [0, 0, 0, 0, 0, 0, 1, z * mt, b, f'gear {z}T pitch dia']]
    return k.xf(frame(a, None, p))


def spline_teeth(z, D, d, b, p=(0, 0, 0), a='z'):
    """external spline shaft (parallel-sided look) as extrusion"""
    P = []
    for i in range(z):
        c = 2 * pi * i / z; h = pi / z
        for f, q in ((-.62, d), (-.34, D), (.34, D), (.62, d)): P.append((q / 2 * math.cos(c + f * h), q / 2 * math.sin(c + f * h)))
    s = ext(np.array(P), b); s.f = [[0, 0, 0, 0, 0, 0, 1, D, b, f'spline {z}T']]; return s.xf(frame(a, None, p))


def belt(path, w, t, p=(0, 0, 0), a='y'):
    """flat closed belt from an ordered 2D point loop (outer face) of thickness t"""
    q = np.asarray(path); return ext([np.asarray(q), inset(q if area2(q) > 0 else q[::-1], t)], w, p, a)


def tangent_loop(pul, seg=3.0):
    """belt path around pulleys [(x,y,r,side)] listed ccw; side +1 inside the loop, -1 back side"""
    n = len(pul); tp = []
    for i in range(n):
        (x1, y1, r1, s1), (x2, y2, r2, s2) = pul[i], pul[(i + 1) % n]; d = A(x2 - x1, y2 - y1); L = np.hypot(*d); u = d / L; nrm = A(u[1], -u[0])
        k = (s1 * r1 - s2 * r2) / L; q = math.sqrt(max(0, 1 - k * k)); v = u * k + nrm * q
        tp.append((A(x1, y1) + v * r1 * s1, A(x2, y2) + v * r2 * s2))
    out = []
    for i in range(n):
        x, y, r, s = pul[i]; a, b = tp[i - 1][1], tp[i][0]; c = A(x, y); t0, t1 = math.atan2(*(a - c)[::-1]), math.atan2(*(b - c)[::-1]); dt = (t1 - t0) * s % (2 * pi) * s
        k = max(1, int(abs(dt) * r / seg)); out += [c + r * A(math.cos(t0 + dt * j / k), math.sin(t0 + dt * j / k)) for j in range(k + 1)]
        k = int(np.hypot(*(tp[i][1] - tp[i][0])) / 12); out += [tp[i][0] + (tp[i][1] - tp[i][0]) * j / (k + 1) for j in range(1, k + 1)]
    return np.array(out)


# ------------------------------------------------------------------ sheet metal
def sheet(line, w, t, Rb=None, p=(0, 0, 0), a='y', x=None, mid=True):
    """bent strip: 2D centreline polyline (local x,y), width w along a, thickness t, bend radius Rb"""
    P = fillet_path([(q[0], q[1], 0) + tuple(q[2:3]) for q in line], Rb if Rb is not None else 1.5 * t)[:, :2]
    d = np.gradient(P, axis=0); n = np.c_[-d[:, 1], d[:, 0]] / np.hypot(*d.T)[:, None]
    k = np.ones(len(P)); q = np.vstack([P + n * t / 2, (P - n * t / 2)[::-1]])
    return ext(q if area2(q) > 0 else q[::-1], w, a=a, x=x, mid=mid, p=p)


# ------------------------------------------------------------------ signed distance fields
@njit(fastmath=True, inline='always')
def _smin(a, b, k):
    if k <= 0: return a if a < b else b
    h = k - abs(a - b)
    if h <= 0: return a if a < b else b
    return (a if a < b else b) - h * h / (4 * k)


@njit(parallel=True, fastmath=True, cache=True)
def _comb(D, ox, oy, oz, h, i0, i1, j0, j1, k0, k1, op, kk, code, prm, poly):
    """op 0 union 1 subtract 2 intersect; code selects the primitive; prm: 3x4 world->local (12) + sizes"""
    n = len(poly)
    for i in prange(i0, i1):
        x = ox + i * h
        for j in range(j0, j1):
            y = oy + j * h
            for k in range(k0, k1):
                z = oz + k * h
                u = prm[0] * x + prm[1] * y + prm[2] * z + prm[3]; v = prm[4] * x + prm[5] * y + prm[6] * z + prm[7]; w = prm[8] * x + prm[9] * y + prm[10] * z + prm[11]
                if code == 0:  # rounded box half sizes 12..14, r 15
                    r = prm[15]; a = abs(u) - prm[12] + r; b = abs(v) - prm[13] + r; c = abs(w) - prm[14] + r
                    a1 = max(a, 0.); b1 = max(b, 0.); c1 = max(c, 0.); d = math.sqrt(a1 * a1 + b1 * b1 + c1 * c1) + min(max(a, max(b, c)), 0.) - r
                elif code == 1:  # (cone-)capsule along local z, length 12, radii 13,14
                    L = prm[12]; t = w / L; t = 0. if t < 0 else (1. if t > 1 else t); q = w - t * L
                    d = math.sqrt(u * u + v * v + q * q) - (prm[13] + t * (prm[14] - prm[13]))
                elif code == 2:  # cylinder/cone along local z 0..12, r1 13, r2 14, edge round 15
                    L = prm[12]; r = prm[15]; t = w / L; t = 0. if t < 0 else (1. if t > 1 else t); a = math.sqrt(u * u + v * v) - (prm[13] + t * (prm[14] - prm[13])) + r
                    b = abs(w - L / 2) - L / 2 + r; a1 = max(a, 0.); b1 = max(b, 0.); d = math.sqrt(a1 * a1 + b1 * b1) + min(max(a, b), 0.) - r
                elif code == 3 or code == 4:  # extruded polygon (u,v) thickness w 0..12, edge round 13, draft 14 ; 4 = revolved polygon (r,w)
                    if code == 3: px = u; py = v
                    else: px = math.sqrt(u * u + v * v); py = w
                    dd = 1e18; s = 1.; jn = n - 1
                    for q in range(n):
                        ex = poly[jn, 0] - poly[q, 0]; ey = poly[jn, 1] - poly[q, 1]; wx = px - poly[q, 0]; wy = py - poly[q, 1]
                        t = (wx * ex + wy * ey) / (ex * ex + ey * ey + 1e-12); t = 0. if t < 0 else (1. if t > 1 else t); bx = wx - ex * t; by = wy - ey * t; e2 = bx * bx + by * by
                        if e2 < dd: dd = e2
                        c1 = py >= poly[q, 1]; c2 = py < poly[jn, 1]; c3 = ex * wy > ey * wx
                        if (c1 and c2 and c3) or ((not c1) and (not c2) and (not c3)): s = -s
                        jn = q
                    d = s * math.sqrt(dd)
                    if code == 3:
                        L = prm[12]; r = prm[13]; a = d + r + prm[14] * w; b = abs(w - L / 2) - L / 2 + r; a1 = max(a, 0.); b1 = max(b, 0.); d = math.sqrt(a1 * a1 + b1 * b1) + min(max(a, b), 0.) - r
                    else: d = d - prm[13]
                elif code == 5:  # ellipsoid 12..14
                    a = u / prm[12]; b = v / prm[13]; c = w / prm[14]; k0_ = math.sqrt(a * a + b * b + c * c); a /= prm[12]; b /= prm[13]; c /= prm[14]; k1_ = math.sqrt(a * a + b * b + c * c) + 1e-9; d = k0_ * (k0_ - 1) / k1_
                elif code == 6:  # torus R 12 r 13
                    a = math.sqrt(u * u + v * v) - prm[12]; d = math.sqrt(a * a + w * w) - prm[13]
                elif code == 7:  # half space local z<=0
                    d = w
                else:  # 8 polyline tube, poly rows x y z r ; prm 12 = flatten factor along local w
                    d = 1e18
                    for q in range(n - 1):
                        ax_ = poly[q, 0]; ay = poly[q, 1]; az = poly[q, 2]; ex = poly[q + 1, 0] - ax_; ey = poly[q + 1, 1] - ay; ez = poly[q + 1, 2] - az
                        t = ((u - ax_) * ex + (v - ay) * ey + (w - az) * ez) / (ex * ex + ey * ey + ez * ez + 1e-12); t = 0. if t < 0 else (1. if t > 1 else t)
                        a = u - ax_ - t * ex; b = v - ay - t * ey; c = w - az - t * ez; e2 = math.sqrt(a * a + b * b + c * c) - (poly[q, 3] + t * (poly[q + 1, 3] - poly[q, 3]))
                        if e2 < d: d = e2
                o = D[i, j, k]
                if op == 0: D[i, j, k] = _smin(o, d, kk)
                elif op == 1: D[i, j, k] = -_smin(-o, d, kk)
                else: D[i, j, k] = -_smin(-o, -d, kk)


class Cast:
    """voxel SDF; every method takes k = blend radius; sub=True cuts"""
    def __init__(s, lo, hi, h=1.5, pad=4):
        s.h = h; s.o = np.asarray(lo, float) - pad * h; n = np.ceil((np.asarray(hi, float) + pad * h - s.o) / h).astype(int) + 1
        s.D = np.full(n, 60., np.float32); s.f = []
    def _go(s, code, F, sz, bb, k, sub, poly=np.zeros((1, 4)), op=None):
        W = np.linalg.inv(F) if F is not None else np.eye(4); prm = np.zeros(20); prm[:12] = W[:3, :4].ravel(); prm[12:12 + len(sz)] = sz
        if bb is None: i0, i1 = np.zeros(3, int), np.array(s.D.shape)
        else:
            C = np.array([[bb[a][0], bb[b][1], bb[c][2]] for a in (0, 1) for b in (0, 1) for c in (0, 1)], float); F0 = F if F is not None else np.eye(4); C = C @ F0[:3, :3].T + F0[:3, 3]
            m = max(k, 14 if not sub else 4) + 2 * s.h; i0 = np.maximum(np.floor((C.min(0) - m - s.o) / s.h).astype(int), 0); i1 = np.minimum(np.ceil((C.max(0) + m - s.o) / s.h).astype(int) + 1, s.D.shape)
        if (i1 > i0).all(): _comb(s.D, *s.o, s.h, i0[0], i1[0], i0[1], i1[1], i0[2], i1[2], op if op is not None else int(sub), float(k), code, prm, np.asarray(poly, float))
        return s
    def box(s, sx, sy, sz, p=(0, 0, 0), r=2, k=0, sub=False, a='z', x=None):
        q = A(sx, sy, sz) / 2; return s._go(0, frame(a, x, p), [*q, min(r, *q)], (-q, q), k, sub)
    def cap(s, p, q, d, d2=None, k=0, sub=False):
        p, q = A(p), A(q); L = np.linalg.norm(q - p); r1, r2 = d / 2, (d if d2 is None else d2) / 2; m = max(r1, r2)
        return s._go(1, frame(q - p, None, p), [L, r1, r2], ((-m, -m, -m), (m, m, L + m)), k, sub)
    def cyl(s, d, h, p=(0, 0, 0), a='z', d2=None, r=1, k=0, sub=False):
        r1, r2 = d / 2, (d if d2 is None else d2) / 2; m = max(r1, r2); return s._go(2, frame(a, None, p), [h, r1, r2, min(r, h / 2.01, r1, r2)], ((-m, -m, 0), (m, m, h)), k, sub)
    def ext(s, shape, h, p=(0, 0, 0), a='z', x=None, r=1, k=0, sub=False, draft=0):
        q = loops(shape)[0][0]; return s._go(3, frame(a, x, p), [h, r, tand(draft)], ((*q.min(0), 0), (*q.max(0), h)), k, sub, np.c_[q, q * 0])
    def rev(s, pts, p=(0, 0, 0), a='z', k=0, sub=False, r=0):
        q = prof(pts)[0]; m = q[:, 0].max(); return s._go(4, frame(a, None, p), [0, r], ((-m, -m, q[:, 1].min()), (m, m, q[:, 1].max())), k, sub, np.c_[q, q * 0])
    def ell(s, sx, sy, sz, p=(0, 0, 0), k=0, sub=False, a='z', x=None): q = A(sx, sy, sz) / 2; return s._go(5, frame(a, x, p), q, (-q, q), k, sub)
    def tor(s, D, d, p=(0, 0, 0), a='z', k=0, sub=False): m = D / 2 + d / 2; return s._go(6, frame(a, None, p), [D / 2, d / 2], ((-m, -m, -d / 2), (m, m, d / 2)), k, sub)
    def pipe(s, pts, d, k=0, sub=False, Rb=None, sp=False, flat=None, dd=None):
        """round tube; dd = list of diameters per input point; flat=(axis, factor) squeezes the section along axis"""
        P = spline(pts) if sp else fillet_path(pts, Rb if Rb is not None else 1.2 * d)
        if dd is None: rr = np.full(len(P), d / 2)
        else:
            c = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]; idx = [int(np.argmin(np.linalg.norm(P - np.array(q[:3], float), axis=1))) for q in pts]; rr = np.interp(c, c[idx], np.array(dd) / 2)
        F = None
        if flat: a_, f = flat; F = np.eye(4); k_ = ax(a_); F[:3, :3] += (f - 1) * np.outer(k_, k_); W = np.linalg.inv(F); P = P @ W[:3, :3].T
        m = rr.max(); return s._go(8, F, [], (P.min(0) - m, P.max(0) + m), k, sub, np.c_[P, rr])
    def plane(s, n, off, k=0):
        """keep n.x <= off"""
        n = ax(n); return s._go(7, frame(n, None, n * off), [], None, k, False, op=2)
    def join(s, o, k=0): s.D = _join(s.D, o.D, float(k)); return s
    def cutby(s, o, k=0): s.D = -_join(-s.D, o.D, float(k)); return s
    def copy(s): c = object.__new__(Cast); c.h, c.o, c.D, c.f = s.h, s.o, s.D.copy(), list(s.f); return c
    def mesh(s, iso=0., tol=None, smooth=0):
        from skimage.measure import marching_cubes
        D = s.D
        if smooth:
            from scipy.ndimage import gaussian_filter; D = gaussian_filter(D, smooth)
        D = np.pad(np.minimum(D, 60), 1, constant_values=60.); v, f, _, _ = marching_cubes(D, iso, method='lorensen', allow_degenerate=False); v = (v - 1) * s.h + s.o
        m = mk(v, f[:, ::-1] if False else f); tol = tol if tol is not None else s.h * .06
        return S(m.simplify(tol) if tol else m)
    def shell(s, t, **k):
        """hollow body of wall t (inner surface is the exact offset)"""
        return s.mesh(**k) - s.mesh(iso=-t, **k)


@njit(parallel=True, fastmath=True, cache=True)
def _join(a, b, k):
    o = np.empty_like(a); A_, B_, O_ = a.ravel(), b.ravel(), o.ravel()
    for i in prange(A_.size): O_[i] = _smin(A_[i], B_[i], k)
    return o


# ------------------------------------------------------------------ parts registry
class Reg:
    def __init__(s): s.parts, s.bolts, s.defs = [], [], {}


REG = Reg()
PRE = [np.eye(4)]  # placement stack (sub-assembly frame -> vehicle)


ROUTES, RREQ = {}, {}


def route(id, pts, D, a=2, b=2, frm=None, to=None, pin=False):
    """path of a hose, pipe or cable.  The first guess is replaced by the relaxed path from reference/routes.json (made by route.py, which moves
    the middle of the path away from all solid parts).  a, b: number of points at either end that stay fixed.  pin: keep
    the given points as they are (completely measured lines); the others still make way for it."""
    import json, os, sys
    P = [[round(float(v), 2) for v in p] for p in pts]; a, b = (len(P), 1) if pin else (a, b); RREQ[id] = dict(pts=P, D=D, a=a, b=b, F=PRE[-1].copy()); own = getattr(sys.modules.get('layout'), 'OWNP', None)
    if own: q = np.array(P) @ PRE[-1][:3, :3].T + PRE[-1][:3, 3]; o = np.array(own); RREQ[id]['own'] = [int(np.abs(o - v).max(1).min() < .4) for v in q]  # points measured on photos: the router holds on to them
    if not ROUTES:
        f = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'reference', 'routes.json'); ROUTES.update(json.load(open(f)) if os.path.exists(f) else {}); ROUTES.setdefault('', 0)
    r = ROUTES.get(id); return [tuple(p) for p in r['path']] if r and r['pts'] == P and not pin else [tuple(p) for p in P]


class place:
    """with place(F): parts/bolts registered inside are moved by F"""
    def __init__(s, F, mot=None): s.F = F
    def __enter__(s): PRE.append(PRE[-1] @ s.F)
    def __exit__(s, *a): PRE.pop()


def part(id, name, bodies, sys, mat='steel', at=None, mot=None, lr=False, flex=None, **info):
    """bodies: S or [(S,mat),...]; at: placement or list; lr: also create the mirrored right-hand twin ({s} in id/mot/name -> L/R)
    flex=(motion, path[, (u0, u1[, 'lin'])]): soft part, path without the `at` placement; it follows mot at the start of the path and the given motion at its end"""
    if isinstance(bodies, S): bodies = [(bodies, mat)]
    bodies = [(b[0], b[1]) if isinstance(b, tuple) else (b, mat) for b in bodies]
    ats = [np.eye(4)] if at is None else at if isinstance(at, list) else [at]
    for k, F in enumerate(ats):
        for s in ('L', 'R') if lr else ('',):
            G = PRE[-1] @ F
            if s == 'R': G = mirror('y') @ G
            fm = lambda q: q.replace('{s}', s).replace('{S}', {'L': 'left', 'R': 'right', '': ''}[s]).replace('{i}', str(k + 1)) if isinstance(q, str) else q
            REG.parts.append(dict(id=fm(id) + (f'.{s}' if lr and '{s}' not in id else '') + (f'.{k + 1}' if len(ats) > 1 and '{i}' not in id else ''), name=fm(name), geo=id, bodies=bodies, sys=fm(sys), at=G, mot=fm(mot) if not isinstance(mot, (list, tuple)) else fm(mot[k]), info={a: fm(b) for a, b in info.items()}))
            if flex: REG.parts[-1]['flex'] = dict(b=fm(flex[0]), path=[((mirror('y') if s == 'R' else np.eye(4)) @ PRE[-1] @ A(*p, 1))[:3].tolist() for p in flex[1]], u=flex[2] if len(flex) > 2 else (.06, .94))
    return bodies[0][0]


def bolt(spec, p, d, tq=None, sys='', mot=None, lr=False, n='', pg=None, **kw):
    """spec see fasteners.py; p = seat (under head), d = direction in which it is pushed in"""
    P = np.atleast_2d(np.asarray(p, float))
    for i, q in enumerate(P):
        for s in ('L', 'R') if lr else ('',):
            F = PRE[-1] @ frame(d, kw.get('x'), q)
            if s == 'R': F = mirror('y') @ F; F[:3, 1] *= -1
            fm = lambda q: q.replace('{s}', s).replace('{S}', {'L': 'left', 'R': 'right', '': ''}[s]) if isinstance(q, str) else q
            REG.bolts.append(dict(spec=spec, at=F, tq=tq, sys=fm(sys), mot=fm(mot), n=fm(n), pg=pg))
