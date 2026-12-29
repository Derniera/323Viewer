"""Camera of an engine bay photo of a 323 BA *sedan* (BP 1.8, LHD, A/C), solved only from the sedan body lines measured in reference/body.
Image points (1600 x 900 px) lie on named body lines; residual = distance in px to the projected line."""
import os; os.environ.setdefault('OPENBLAS_NUM_THREADS', '2')
import json, sys, numpy as np; from scipy.optimize import least_squares; from scipy.spatial.transform import Rotation as Ro
H = os.path.dirname(os.path.abspath(__file__)); LN = json.load(open(os.path.join(H, '..', 'body', 'lines.json')))
W, HH = 1600, 900
def line(n, s): P = np.array(LN[n]['p'], float) + [0, 0, 38]; return P * [1, s, 1]
# edges read from 4-7x enlargements
a6 = lambda *q: [(x / 6, 590 + y / 6) for x, y in q]; b4 = lambda *q: [(1175 + x / 4, 570 + y / 4) for x, y in q]; c7 = lambda *q: [(x / 7, y / 7) for x, y in q]; d4 = lambda *q: [(1400 + x / 4, y / 4) for x, y in q]
OBS = [('lamp_low', -1, a6((0, 245), (200, 345), (400, 435), (600, 515), (800, 575), (1000, 630), (1200, 682), (1290, 60), (1330, 220), (1400, 420))), ('lamp_low', 1, b4((400, 585), (600, 530), (800, 470), (1000, 405), (1200, 325), (1300, 265), (240, 150), (200, 240), (150, 390))),
       ('bump_top', -1, a6((0, 355), (200, 455), (400, 550), (600, 625), (800, 690), (1000, 745), (1200, 795), (1400, 850), (1600, 900))), ('bump_top', 1, b4((200, 712), (400, 650), (600, 590), (800, 520), (1000, 440), (1200, 355), (1350, 280), (1440, 215))),
       ('lamp_split', 1, b4((1415, 0), (1390, 110), (1350, 200), (1325, 262))),
       ('hood_gap', 1, d4((10, 20), (90, 200), (190, 420), (270, 620), (350, 850), (420, 1070), (480, 1280), (530, 1480), (565, 1680))), ('hood_gap', -1, c7((745, 0), (600, 230), (470, 450), (340, 690), (200, 960), (80, 1200), (0, 1390)))]
def proj(c, P):
    q = P @ Ro.from_rotvec(c[:3]).as_matrix().T + c[3:6]; a = q[:, :2] / q[:, 2:3]; r2 = (a ** 2).sum(1, keepdims=True); return a * (1 + c[7] * r2) * np.exp(c[6]) + [W / 2, HH / 2]
def dseg(p, Q):
    a, b = Q[:-1], Q[1:]; d = b - a; t = np.clip(((p - a) * d).sum(1) / np.maximum((d * d).sum(1), 1e-9), 0, 1); e = p - (a + d * t[:, None]); i = np.argmin((e ** 2).sum(1)); return e[i]
def look(pos, at, f): z = np.array(at, float) - pos; z /= np.linalg.norm(z); x = np.cross(z, [0, 0, 1]); x /= np.linalg.norm(x); y = np.cross(z, x); R = np.stack([x, y, z]); return np.r_[Ro.from_matrix(R).as_rotvec(), -R @ np.array(pos, float), np.log(f), 0.]
FP = [1300., .35]; STW = 1.; LS = {(n, s): line(n, s) for n, s, _ in OBS}
def res(c, w=None, det=False):
    r = [];
    for i, (n, s, q) in enumerate(OBS):
        Q = proj(c, LS[n, s]); r += [dseg(np.array(p), Q) for p in q]
    r = np.array(r) / 2.5
    if det: return np.hypot(*r.T) * 2.5
    st = proj(c, np.array([[-15.5, -552., 551], [-15.5, 552., 551]])) - [[268.3, 31.7], [1252.7, 55]]  # strut rod ends: suspension geometry of the sedan manual
    if w is not None: r = r * w[:, None]
    return np.r_[r.ravel(), (st / 5.).ravel() * STW, c[7] / .04, (c[6] - np.log(FP[0])) / FP[1]]
def solve(w=None, c0=None):
    best = None
    for p in ([(1750, 0, 1100), (2000, 60, 1300)] if c0 is None else [None]): s = least_squares(res, look(p, (250, 0, 200), 1300) if p else c0, kwargs=dict(w=w), loss='soft_l1', max_nfev=150); best = s if best is None or s.cost < best.cost else best
    return best.x
def centre(c): R = Ro.from_rotvec(c[:3]).as_matrix(); return -R.T @ c[3:6]
def ray(c, u, v):
    a = (np.array([u, v], float) - [W / 2, HH / 2]) / np.exp(c[6]); q = a.copy()
    for _ in range(8): q = a / (1 + c[7] * (q @ q))
    R = Ro.from_rotvec(c[:3]).as_matrix(); d = R.T @ np.r_[q, 1.]; return centre(c), d / np.linalg.norm(d)
def at(c, u, v, x=None, y=None, z=None): C, d = ray(c, u, v); k, q = (0, x) if x is not None else (1, y) if y is not None else (2, z); return C + d * (q - C[k]) / d[k]
if __name__ == '__main__':
    c = solve(); e = res(c, det=True); k = 0; print('camera at', np.round(centre(c)).tolist(), 'f', round(float(np.exp(c[6]))), 'k1', round(float(c[7]), 3), 'median', round(float(np.median(e)), 1), 'px')
    for n, s, q in OBS: print(f'  {n:10s} {s:+d}', np.round(e[k:k + len(q)], 1).tolist()); k += len(q)
    rng = np.random.default_rng(0); N = sum(len(q) for *_, q in OBS); B = [solve(rng.integers(0, 2, N) * 1. + .15, c) for _ in range(12)]; np.save(os.path.join(H, 'sedancam.npy'), np.vstack([c, *B]))
    for n, p, z in (('right strut rod nut', (268.3, 31.7), 538), ('left strut rod nut', (1252.7, 55), 538)): q = [at(b, *p, z=z) for b in B]; print(n, 'at z', z, np.round(at(c, *p, z=z)).tolist(), '+-', np.round(np.std(q, 0), 1).tolist())
