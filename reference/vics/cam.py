"""Cameras of photos of real BP 1.8 engines with the VICS intake (323 BA), solved from points known in the engine frame
(head cover bolts from the gasket, spark plug axes, block faces).   Engine frame: x front (exhaust side), y gearbox end, z up, crank axis = 0."""
import numpy as np; from scipy.optimize import least_squares; from scipy.spatial.transform import Rotation as Ro
TZ = 341.6; ZB = TZ + 19.5  # top of the cover bolt heads on the outer rails
def look(pos, at, up=(0, 0, 1)):
    z = np.array(at, float) - pos; z /= np.linalg.norm(z); x = np.cross(z, up); x /= np.linalg.norm(x); return Ro.from_matrix(np.stack([x, np.cross(z, x), z])).as_rotvec(), pos
class Cam:
    def __init__(s, wh, p): s.w, s.h = wh; s.p = np.array(p, float)  # rotvec, centre, log f, k1
    def proj(s, X):
        X = np.atleast_2d(np.asarray(X, float)); q = (X - s.p[3:6]) @ Ro.from_rotvec(s.p[:3]).as_matrix().T; a = q[:, :2] / q[:, 2:3]; r = (a ** 2).sum(1, keepdims=True); return a * (1 + s.p[7] * r) * np.exp(s.p[6]) + [s.w / 2, s.h / 2]
    def ray(s, u, v):
        a = (np.array([u, v], float) - [s.w / 2, s.h / 2]) / np.exp(s.p[6]); q = a.copy()
        for _ in range(8): q = a / (1 + s.p[7] * (q @ q))
        d = Ro.from_rotvec(s.p[:3]).as_matrix().T @ np.r_[q, 1.]; return s.p[3:6], d / np.linalg.norm(d)
    def at(s, u, v, x=None, y=None, z=None):
        o, d = s.ray(u, v); k, q = (0, x) if x is not None else (1, y) if y is not None else (2, z); return o + d * (q - o[k]) / d[k]
def meet(c1, p1, c2, p2):
    """closest point of two rays and their distance"""
    o1, d1 = c1.ray(*p1); o2, d2 = c2.ray(*p2); n = np.cross(d1, d2); A = np.stack([d1, -d2, n], 1); t = np.linalg.solve(A, o2 - o1); return o1 + d1 * t[0] + n * t[2] / 2, abs(t[2]) * np.linalg.norm(n)
def solve(wh, obs, start, f0, sf=.25, sz=6., loss='soft_l1', free=()):
    """obs: [(x, y, z, u, v, sigma_px[, sigma_z])]"""
    O = np.array([list(o[:6]) + [o[6] if len(o) > 6 else 0.] for o in obs], float); n = len(O)
    def res(p):
        c = Cam(wh, p[:8]); X = O[:, :3].copy(); X[:, 2] += p[8:]; r = (c.proj(X) - O[:, 3:5]) / O[:, 5:6]; return np.r_[r.ravel(), (p[6] - np.log(f0)) / sf, p[7] / .06, p[8:] / np.maximum(O[:, 6], .3)]
    best = None
    for s in start:
        r, c = look(*s); q = least_squares(res, np.r_[r, c, np.log(f0), 0., np.zeros(n)], loss=loss, max_nfev=400); best = q if best is None or q.cost < best.cost else best
    c = Cam(wh, best.x[:8]); X = O[:, :3].copy(); X[:, 2] += best.x[8:]; return c, np.hypot(*(c.proj(X) - O[:, 3:5]).T), best.x[8:]
