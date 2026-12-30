"""Front bumper cover of the 323 BA sedan (1994-96 front) as one moulded part, measured on the owner's car.
Eight photos of that car and six of another one were solved together (reference/body/README.md), every edge was traced in up to eleven views and solved in 3D
(about +-3 mm on edges, +-5 mm on free surfaces).  The cover is a section swept along the plan curve of the face; pocket, lower grille opening and
indicator recess are smooth cuts in a distance field, so all edges get the radii seen in the photos.
Vehicle frame, z up, mm.  rho: distance in front of (+) or behind (-) the face line, s: length along it from the centre line."""
from core import *
from scipy.interpolate import PchipInterpolator, make_smoothing_spline
T_ = 3.0  # wall of the cover
# ---- measured: face line in plan (x at y), from the centre to the wheel arch
FACE = np.array([(793, 0), (791.3, 100), (786.2, 202), (777.3, 304), (771.2, 355), (763.4, 410.6), (758, 442), (752.2, 466.3), (746.6, 487.5), (740.8, 507.8), (734.8, 529), (728.8, 549.3), (723, 567.5), (715.8, 587.7), (707.1, 608.9), (698.5, 627.1), (688, 647.3), (676.9, 667.5), (667, 685.7), (660, 698), (612, 736.5), (560, 772.9), (520, 796.4), (480, 810.7), (440, 819.7), (400, 826.3), (360, 832.3), (320, 836.5), (280, 839), (240, 840.5), (180, 842)], float)
# ---- measured: level of the lower face and of the lip in front view (y: x)
LFACE = np.array([(0, 791.4), (101.5, 784.8), (203, 773.7), (304, 759.2), (383.3, 748.4), (438, 736.9), (476.5, 727.5), (516, 719.1), (535.2, 713.1), (557.5, 705.7), (587.8, 694.3), (621, 680.3), (648.4, 669)], float)
LIP = np.array([(0, 790), (101.5, 783), (203, 772.2), (304, 757), (337, 752.4), (383.5, 748.2), (438.2, 736.5), (476.7, 727.3), (517.2, 715.5), (557.6, 700.7), (593, 685.4), (624.3, 670.3), (658.6, 651.5)], float)
LSIDE = [(712, -12.2), (745, -10), (790, -8.2), (850, -6.4), (924, -4.7), (1040, -2.2), (1225, -1.2)]  # s, depth of the lower face behind the face on the side of the car
PSIDE = [(712, -24.6), (745, -23), (790, -20.5), (850, -17.5), (924, -14.6), (1040, -10.5), (1225, -6)]  # the same for the lip
TOPZ, FACE1, FACE2, STEP, RIDGE, LOW = 289.4, 242.4, 173.4, 139.8, 16., -34.8
GY, GZ = 382.9, 159.     # lower grille opening: half width, top
IND = (399.5, 705.5, 176.3, 244.2, 25.)  # indicator: y from-to, z from-to, corner radius
POCK = dict(top=139.5, out=692.5)   # fog lamp pocket: top edge, outer side
WALL = np.array([(765.6, 344.9), (759.1, 375.3), (753.1, 395.6), (747.1, 410.8), (740.6, 426), (732.8, 443.2), (722.7, 462.4), (710.6, 481.6), (696.8, 500.8), (683.5, 516.9), (671.3, 529), (652, 547.1), (621.4, 573.3), (519.6, 647.7)], float)  # its inner wall in plan: leaves the face without an edge and runs back to the lamp
NOTCH = (-596.3, -418.1, -21.5)   # cut-out for the towing eye in the lower edge, right side only: y from-to, height
LENS = dict(c=(651.5, 605.6, 82.), yaw=13., w=153., h=90.)     # fog lamp glass


def _curve():
    P = np.vstack([FACE[:0:-1] * [1, -1], FACE]); d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]; d -= d[len(d) // 2]; w = np.ones(len(P)); w[len(P) // 2] = 3
    sx, sy = make_smoothing_spline(d, P[:, 0], w, lam=9e3), make_smoothing_spline(d, P[:, 1], w, lam=9e3); u = np.arange(0, d[-1] + .1, 2.); C = np.c_[sx(u), sy(u)]; C[0, 1] = 0; return np.r_[0, np.cumsum(np.linalg.norm(np.diff(C, axis=0), axis=1))], C
SS, CC = _curve(); WLS = np.c_[make_smoothing_spline(np.arange(len(WALL)), WALL[:, 0], lam=.05)(np.linspace(0, len(WALL) - 1, 120)), make_smoothing_spline(np.arange(len(WALL)), WALL[:, 1], lam=.05)(np.linspace(0, len(WALL) - 1, 120))]
_t = np.gradient(CC, axis=0); _t /= np.linalg.norm(_t, axis=1)[:, None]; NN = np.c_[_t[:, 1], -_t[:, 0]]  # outward


@njit(cache=True)
def near(x, y, C, N, S):
    """length along the face line and signed distance from it"""
    b, k = 1e18, 0
    for i in range(0, len(C), 4):
        d = (C[i, 0] - x) ** 2 + (C[i, 1] - y) ** 2
        if d < b: b, k = d, i
    lo, hi = max(0, k - 5), min(len(C) - 1, k + 5); b = 1e18; s = 0.; r = 0.
    for i in range(lo, hi):
        ex, ey = C[i + 1, 0] - C[i, 0], C[i + 1, 1] - C[i, 1]; l = ex * ex + ey * ey; t = max(0., min(1., ((x - C[i, 0]) * ex + (y - C[i, 1]) * ey) / l)); d = (x - C[i, 0] - t * ex) ** 2 + (y - C[i, 1] - t * ey) ** 2
        if d < b: b = d; s = S[i] + t * (S[i + 1] - S[i]); k = i
    for _ in range(4):  # foot point on the smooth curve (cubic pieces), so that reflections show no steps
        while k > 0 and s < S[k]: k -= 1
        while k < len(C) - 2 and s > S[k + 1]: k += 1
        h = S[k + 1] - S[k]; t = (s - S[k]) / h; t2, t3 = t * t, t * t * t; a0, a1, a2, a3 = 2 * t3 - 3 * t2 + 1, t3 - 2 * t2 + t, -2 * t3 + 3 * t2, t3 - t2; b0, b1, b2, b3 = 6 * t2 - 6 * t, 3 * t2 - 4 * t + 1, -6 * t2 + 6 * t, 3 * t2 - 2 * t; c0, c1, c2, c3 = 12 * t - 6, 6 * t - 4, -12 * t + 6, 6 * t - 2
        tx0, ty0, tx1, ty1 = -N[k, 1], N[k, 0], -N[k + 1, 1], N[k + 1, 0]  # unit tangents
        px = a0 * C[k, 0] + a2 * C[k + 1, 0] + h * (a1 * tx0 + a3 * tx1); py = a0 * C[k, 1] + a2 * C[k + 1, 1] + h * (a1 * ty0 + a3 * ty1)
        vx = (b0 * C[k, 0] + b2 * C[k + 1, 0]) / h + b1 * tx0 + b3 * tx1; vy = (b0 * C[k, 1] + b2 * C[k + 1, 1]) / h + b1 * ty0 + b3 * ty1
        wx = ((c0 * C[k, 0] + c2 * C[k + 1, 0]) / h + c1 * tx0 + c3 * tx1) / h; wy = ((c0 * C[k, 1] + c2 * C[k + 1, 1]) / h + c1 * ty0 + c3 * ty1) / h
        g = (x - px) * vx + (y - py) * vy; dg = -(vx * vx + vy * vy) + (x - px) * wx + (y - py) * wy
        r = ((x - px) * vy - (y - py) * vx) / np.sqrt(vx * vx + vy * vy)
        if dg > -.1: break
        s = min(S[-1], max(S[0], s - g / dg))
    return s, r


def srho(P): return np.array([near(float(p[0]), abs(float(p[1])), CC, NN, SS) for p in np.atleast_2d(P)])
def at(s, rho, z=0.):
    """(s, rho, z) -> vehicle frame"""
    s = np.asarray(s, float); return np.stack([np.interp(s, SS, CC[:, 0]) + np.interp(s, SS, NN[:, 0]) * rho, np.interp(s, SS, CC[:, 1]) + np.interp(s, SS, NN[:, 1]) * rho, np.broadcast_to(z, s.shape)], -1)
def s_of(y): return float(np.interp(y, CC[:, 1], SS))


def _lampzone(s):
    """1 below the headlamps, 0 elsewhere: there the upper flange is level and deeper and hides the engine bay behind the gap"""
    f = lambda a, b: (lambda t: t * t * (3 - 2 * t))(min(1., max(0., (s - a) / (b - a)))); return f(415., 465.) - f(745., 800.)


def features(top, arch):
    """positions of the section corners along s;  top: gap line to the lamps and fenders, arch: wheel arch edge"""
    t = srho(top); o = np.argsort(t[:, 0]); t, z = t[o], np.asarray(top)[o, 2]; k = np.r_[True, np.diff(t[:, 0]) > .5]; t, z = t[k], z[k]
    lf, lp = srho(LFACE[:, ::-1]), srho(LIP[:, ::-1]); e = SS[-1]; sm = lambda a, b: PchipInterpolator(a, b, extrapolate=True)
    d, q = np.r_[-t[:0:-1, 0], t[:, 0]], lambda v: np.r_[v[:0:-1], v]; rT, zt = make_smoothing_spline(d, q(t[:, 1]), lam=3e4), make_smoothing_spline(d, q(z), lam=3e4); zT = lambda s: zt(s) - 2.6
    even = lambda L, side: (lambda x, v: make_smoothing_spline(np.r_[-x[:0:-1], x], np.r_[v[:0:-1], v], lam=2e4))(np.r_[L[:, 0], [q[0] for q in side]], np.r_[L[:, 1], [q[1] for q in side]])
    zl = sm([0, s_of(608), s_of(648), s_of(698), s_of(742), s_of(778), s_of(806), s_of(822), e], [LOW, LOW, LOW + 2, LOW + 9, LOW + 21, LOW + 36, LOW + 48, LOW + 56, LOW + 62]); return rT, zT, even(lf, LSIDE), even(lp, PSIDE), zl


@njit(parallel=True, cache=True)
def _sdf2(P, r0, z0, h, nr, nz):
    o = np.empty((nr, nz), np.float32); n = len(P)
    for i in prange(nr):
        for j in range(nz):
            x, y = r0 + i * h, z0 + j * h; b = 1e18; c = False; q = n - 1
            for k in range(n):
                ax_, ay = P[q]; bx, by = P[k]; ex, ey = bx - ax_, by - ay; l = ex * ex + ey * ey; t = 0. if l < 1e-12 else max(0., min(1., ((x - ax_) * ex + (y - ay) * ey) / l)); d = (x - ax_ - t * ex) ** 2 + (y - ay - t * ey) ** 2
                if d < b: b = d
                if (by > y) != (ay > y) and x < (ax_ - bx) * (y - by) / (ay - by) + bx: c = not c
                q = k
            o[i, j] = -np.sqrt(b) if c else np.sqrt(b)
    return o


R0, Z0, HP, NR, NZ = -140., -90., 1.5, 128, 270  # grid of the section fields
def section(s, F):
    """closed outline (rho, z) of the cover at s, filled towards the car"""
    rT, zT, lf, lp, zl = F; rt, zt = float(rT(s)), float(zT(s)); a, b = float(lf(s)), float(lp(s)); zb = float(zl(s)); f1 = min(FACE1, zt - 24.); th = np.linspace(0, pi / 2, 17)
    # shoulder: from the top edge forwards and round into the face
    n = 2.15; sh = np.c_[rt + (0. - rt) * np.sin(th) ** (2 / n), f1 + (zt - f1) * np.cos(th) ** (2 / n)]; k = np.clip((s - s_of(690)) / 260, 0, 1); st = STEP + 6 * k; rg = RIDGE + (zb - LOW) * .55
    P = [(-138., zt - 34. + 32. * _lampzone(s), 0), (rt - 2.5, zt - .8, 0)] + [(x, y, 0) for x, y in sh[1:-1]] + [(0., f1, 60), (-2.2, FACE2 - 3, 13), (a, st, 13), (b, rg, 60)]
    m = 14; bt = [(b - 24. * (1 - math.cos(t)) , rg - (rg - zb) * math.sin(t), 0) for t in np.linspace(0, pi / 2, m)][1:]; P += bt + [(-138., zb + 3., 0)]
    return prof(P[::-1])[0]


@njit(cache=True)
def _cub(t): return ((-.5 * t + 1.) * t - .5) * t, (1.5 * t - 2.5) * t * t + 1., ((-1.5 * t + 2.) * t + .5) * t, (.5 * t - .5) * t * t
@njit(cache=True)
def _tri(D, a, b, c):
    """cubic interpolation in all three directions: linear steps would show in the reflections of small radii"""
    i, j, k = int(a), int(b), int(c); i = max(0, min(D.shape[0] - 2, i)); j = max(1, min(D.shape[1] - 3, j)); k = max(1, min(D.shape[2] - 3, k)); u, v, w = _cub(a - i), _cub(b - j), _cub(c - k); o = 0.
    for m in range(4):
        q = i + m - 1; q = -q if q < 0 else min(D.shape[0] - 1, q); e = 0.
        for n in range(4): e += v[n] * (w[0] * D[q, j + n - 1, k - 1] + w[1] * D[q, j + n - 1, k] + w[2] * D[q, j + n - 1, k + 1] + w[3] * D[q, j + n - 1, k + 2])
        o += u[m] * e
    return o


@njit(cache=True)
def _smax(a, b, k):
    if k <= 0: return max(a, b)
    h = max(k - abs(a - b), 0.) / k; return max(a, b) + h * h * h * k / 6.
@njit(cache=True)
def _rr(x, y, hx, hy, r):
    ax_, ay = abs(x) - hx + r, abs(y) - hy + r; return np.sqrt(max(ax_, 0.) ** 2 + max(ay, 0.) ** 2) + min(max(ax_, ay), 0.) - r
@njit(cache=True)
def _poly(x, y, P):
    b = 1e18; c = False; n = len(P); q = n - 1
    for k in range(n):
        ax_, ay = P[q, 0], P[q, 1]; bx, by = P[k, 0], P[k, 1]; ex, ey = bx - ax_, by - ay; l = ex * ex + ey * ey; t = 0. if l < 1e-12 else max(0., min(1., ((x - ax_) * ex + (y - ay) * ey) / l)); d = (x - ax_ - t * ex) ** 2 + (y - ay - t * ey) ** 2
        if d < b: b = d
        if (by > y) != (ay > y) and x < (ax_ - bx) * (y - by) / (ay - by) + bx: c = not c
        q = k
    return -np.sqrt(b) if c else np.sqrt(b)


@njit(cache=True)
def _wall(x, y, W):
    """signed distance from the wall curve, negative in front of it"""
    b = 1e18; sg = 1.
    for k in range(len(W) - 1):
        ex, ey = W[k + 1, 0] - W[k, 0], W[k + 1, 1] - W[k, 1]; l = ex * ex + ey * ey; t = max(0., min(1., ((x - W[k, 0]) * ex + (y - W[k, 1]) * ey) / l)); dx, dy = x - W[k, 0] - t * ex, y - W[k, 1] - t * ey; d = dx * dx + dy * dy
        if d < b: b = d; sg = -1. if dx * ey - dy * ex > 0 else 1.
    return sg * np.sqrt(b)


@njit(cache=True)
def _field(x, y, z, s, rho, B, ds, G, AP, RG, WL, mode):
    """distance field of the cover (negative inside).  G: constants, RG: ridge offset per section.  mode 0: all, 1: without cuts, 2: depth limit of the walls"""
    ya = abs(y); f = _tri(B, s / ds, (rho - R0) / HP, (z - Z0) / HP)
    if mode == 1: return f
    # fog lamp pocket
    i = min(len(RG) - 2., s / ds); j = int(i); t = i - j; m0, m1 = (RG[j + 1] - RG[max(0, j - 1)]) / 2, (RG[min(len(RG) - 1, j + 2)] - RG[j]) / 2; rr = (2 * t ** 3 - 3 * t * t + 1) * RG[j] + (t ** 3 - 2 * t * t + t) * m0 + (3 * t * t - 2 * t ** 3) * RG[j + 1] + (t ** 3 - t * t) * m1; led = (G[0] + max(0., rr - rho) * .42 - z) * .92; zc = (G[1] + G[0] - 2.) / 2; fr = _rr(ya - G[2] + 200., z - zc, 200., (G[1] - G[0] + 2.) / 2, 31.); wall = _wall(x, ya, WL)
    v = _smax(_smax(fr, led, 9.), wall, 12.); lx = (x - G[9]) * G[12] + (ya - G[10]) * G[13]; lu = -(x - G[9]) * G[13] + (ya - G[10]) * G[12]; v = max(v, -(lx + 5.)); duct = max(_rr(lu - 2.75, z - G[11] + 2., G[14] / 2 + 8.75, G[15] / 2 + 11., 22.), lx - 2.); v = -_smax(-v, -duct, 7.)  # opening for the lamp, edge rounded
    g = _rr(ya, z + 400., G[16], G[17] + 400., 27.)
    n = _rr(s - G[18], z - G[19], G[20], G[21], G[22]); a = _poly(x, z, AP) if ya > 600 else 60.
    if mode == 2:  # how far the walls of the cuts and the flanges reach back
        lim = -92.
        if z > G[23] - 14: lim = max(lim, G[24])
        if n < 9: lim = max(lim, -19.)
        if g < 7: lim = max(lim, -52.)  # walls of the lower opening
        if a < 9: lim = max(lim, -19.)
        if v < 9 and g > 3: lim = max(lim, rho - (lx + 27.) if lx < 40 else lim)
        return lim - rho
    f = _smax(f, -v, 7.5); f = _smax(f, -g, 6.); f = _smax(f, -n, 4.); f = _smax(f, -a, 3.5)
    if y < 0: f = _smax(f, -_rr(y - G[5], z - G[6] + 60., G[3], 60., 13.), 4.)
    return f


@njit(parallel=True, cache=True)
def _fill(X, Y, Z, C, N, S, B, ds, G, AP, RG, WL, TP, mode):
    o = np.empty((len(X), len(Y), len(Z)), np.float32)
    for i in prange(len(X)):
        g = G.copy()
        for j in range(len(Y)):
            s, r = near(X[i], abs(Y[j]), C, N, S); q = min(len(RG) - 2., s / ds); a = int(q); g[23] = TP[a, 0] * (1 - q + a) + TP[a + 1, 0] * (q - a); g[24] = TP[a, 1] * (1 - q + a) + TP[a + 1, 1] * (q - a)
            for k in range(len(Z)): o[i, j, k] = _field(X[i], Y[j], Z[k], s, r, B, ds, g, AP, RG, WL, mode)
    return o


class Bumper:
    def __init__(s, top, arch):
        s.F = features(top, arch); s.ds = 6.; st = np.arange(0, SS[-1] + s.ds, s.ds); st = st[st <= SS[-1]]; s.st = st
        s.B = np.stack([_sdf2(section(u, s.F), R0, Z0, HP, NR, NZ) for u in st]); s.RG = np.array([float(s.F[3](u)) for u in st]) + 1.5; s.TP = np.array([(float(s.F[1](u)), float(s.F[0](u)) - 17. - 40. * _lampzone(u)) for u in st])
        c = LENS['c']; yw = math.radians(LENS['yaw']); s0, s1 = s_of(IND[0]), s_of(IND[1])
        s.G = np.array([RIDGE, POCK['top'], POCK['out'], (NOTCH[1] - NOTCH[0]) / 2, 0, (NOTCH[0] + NOTCH[1]) / 2, NOTCH[2], 0, 0, c[0], c[1], c[2], math.cos(yw), math.sin(yw), LENS['w'], LENS['h'], GY, GZ, (s0 + s1) / 2, (IND[2] + IND[3]) / 2, (s1 - s0) / 2, (IND[3] - IND[2]) / 2, IND[4], 0, 0], float)
        a = np.asarray(arch, float); a = a[np.argsort(-a[:, 0])]; s.AP = np.vstack([a[:, [0, 2]], [(a[-1][0] - 60, a[-1][2]), (a[-1][0] - 60, -300), (a[0][0], -300)]])
    def field(s, P, mode=0):
        P = np.atleast_2d(np.asarray(P, float)); o = np.empty(len(P))
        for i, (x, y, z) in enumerate(P):
            u, r = near(x, abs(y), CC, NN, SS); g = s.G.copy(); g[23] = np.interp(u, s.st, s.TP[:, 0]); g[24] = np.interp(u, s.st, s.TP[:, 1]); o[i] = _field(x, y, z, u, r, s.B, s.ds, g, s.AP, s.RG, WLS, mode)
        return o
    def grid(s, h, lo, hi, mode):
        ny = int(math.ceil(hi[1] / h)); X, Z = [np.arange(lo[i], hi[i] + h, h) for i in (0, 2)]; Y = np.arange(0, ny + 1) * h; f = lambda y, z: _fill(X, y, z, CC, NN, SS, s.B, s.ds, s.G, s.AP, s.RG, WLS, s.TP, mode)
        D = f(Y, Z); D = np.concatenate([D[:, :0:-1], D], 1); Yf = np.arange(-ny, ny + 1) * h
        if mode == 0: j = np.where((Yf > NOTCH[0] - 25) & (Yf < NOTCH[1] + 25))[0]; k = np.where(Z < NOTCH[2] + 25)[0]; D[:, j[0]:j[-1] + 1, k[0]:k[-1] + 1] = f(Yf[j], Z[k])
        return [X, Yf, Z], D
    def mesh(s, D, ax_, iso=0.):
        from skimage.measure import marching_cubes
        D = np.pad(np.minimum(D, 60), 1, constant_values=60.); v, f, _, _ = marching_cubes(D, iso, method='lorensen', allow_degenerate=False); return mk((v - 1) * [a[1] - a[0] for a in ax_] + [a[0] for a in ax_], f)
    def normals(s, P, h=1.7, mode=0): return _grad(np.asarray(P, float), h, CC, NN, SS, s.B, s.ds, s.G, s.AP, s.RG, WLS, s.TP, mode)
    def build(s, h=2.1, tol=.14, extra=(), edge=11.):
        """the cover: outer shape minus the same shape one wall further in, walls cut to length"""
        lo, hi = (244., -858., -54.), (806., 858., 326.); ax_, D = s.grid(h, lo, hi, 0); o = s.mesh(D, ax_); i = s.mesh(D, ax_, -T_); ax2, L = s.grid(h * 1.4, (234., -868., -64.), (816., 868., 336.), 2); lim = s.mesh(L, ax2); m = (o - i) ^ lim
        for c in extra: m = m - c.m
        m = max(m.decompose(), key=lambda q: q.volume()).simplify(tol).refine_to_length(edge); return s.finish(m)  # no long thin triangles: they would show as streaks in the shading
    def finish(s, m):
        """vertex normals of the exact surface for the visible side and the back"""
        me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].astype(float); V, F = _split(V, np.asarray(me.tri_verts).astype(np.int64), np.abs(s.normals(V)[:, 3]) < .35); d = s.normals(V); f0, N = d[:, 3], d[:, :3]
        N = s.normals(V - N * np.where(np.abs(f0) < .35, f0, np.where(np.abs(f0 + T_) < .45, f0 + T_, 0))[:, None])[:, :3]  # taken at the nearest point of the exact surface
        fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); fn /= np.maximum(np.linalg.norm(fn, axis=1), 1e-9)[:, None]; dt = (N[F] * fn[:, None]).sum(2); out = (np.abs(f0[F]) < .35).all(1) & (dt > .55).all(1); inn = (np.abs(f0[F] + T_) < .45).all(1) & (dt < -.55).all(1)
        n = len(V); k = np.where(out, 0, np.where(inn, 1, 2)); Fc = (F + n * k[:, None]).ravel(); u, inv = np.unique(Fc, return_inverse=True); w = u % n; first = np.full(n, -1); first[w[::-1]] = np.arange(len(u))[::-1]; to = first[w]; dup = to != np.arange(len(u))
        P = np.c_[np.vstack([V, V, V])[u], np.vstack([N, -N, N * 0])[u]].astype(np.float32); q = MF(m3.Mesh(vert_properties=P, tri_verts=inv.reshape(-1, 3).astype(np.uint32), merge_from_vert=np.where(dup)[0].astype(np.uint32), merge_to_vert=to[dup].astype(np.uint32)))
        if q.status() != m3.Error.NoError: raise ValueError(f'bumper {q.status()}')
        return S(q)


def _split(V, F, vis, l=5.5, n=2):
    """halves the longer edges of the visible side in and around the fog lamp pocket, where a coarse mesh would tear the reflections"""
    for _ in range(n):
        E = np.sort(np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1); e, i = np.unique(E, axis=0, return_inverse=True); i = i.ravel().reshape(3, -1).T; m = (V[e[:, 0]] + V[e[:, 1]]) / 2; y = np.abs(m[:, 1])
        k = (np.linalg.norm(V[e[:, 0]] - V[e[:, 1]], axis=1) > l) & vis[e].all(1) & (y > 480) & (y < 718) & (m[:, 2] > -2) & (m[:, 2] < 144); vis = np.r_[vis, np.ones(k.sum(), bool)]; nw = np.full(len(e), -1); nw[k] = len(V) + np.arange(k.sum()); V = np.vstack([V, m[k]]); a, b, c = F.T; ab, bc, ca = nw[i].T; o = []
        def put(q, *t): o.extend(np.c_[tuple(x[q] for x in T)] for T in t)
        for A, B, C, x, y_, z in ((a, b, c, ab, bc, ca), (b, c, a, bc, ca, ab), (c, a, b, ca, ab, bc)):
            put((x >= 0) & (y_ < 0) & (z < 0), (A, x, C), (x, B, C)); put((x >= 0) & (y_ >= 0) & (z < 0), (A, x, C), (x, B, y_), (x, y_, C))
        put((ab < 0) & (bc < 0) & (ca < 0), (a, b, c)); put((ab >= 0) & (bc >= 0) & (ca >= 0), (a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca)); F = np.vstack(o)
    return V, F


@njit(parallel=True, cache=True)
def _grad(P, h, C, N, S, B, ds, G, AP, RG, WL, TP, mode):
    o = np.zeros((len(P), 4))
    for i in prange(len(P)):
        g = G.copy(); q = np.zeros(7)
        for m in range(7):
            x, y, z = P[i, 0], P[i, 1], P[i, 2]
            if m > 0:
                e = h if m % 2 else -h
                if m < 3: x += e
                elif m < 5: y += e
                else: z += e
            s, r = near(x, abs(y), C, N, S); u = min(len(RG) - 2., s / ds); a = int(u); g[23] = TP[a, 0] * (1 - u + a) + TP[a + 1, 0] * (u - a); g[24] = TP[a, 1] * (1 - u + a) + TP[a + 1, 1] * (u - a); q[m] = _field(x, y, z, s, r, B, ds, g, AP, RG, WL, mode)
        n = np.array([q[1] - q[2], q[3] - q[4], q[5] - q[6]]); l = np.sqrt((n * n).sum()); o[i, :3] = n / max(l, 1e-9); o[i, 3] = q[0]
    return o


BMP = None
def bumper():
    """the measured cover, built once"""
    global BMP
    if BMP is None:
        from shellgeo import skin
        L = skin().L; t = L['bump_top']; BMP = Bumper(t, L['arch_f'])
    return BMP
