"""Front of the measured skin, corrected with eight photos of the modelled car (v2.2).
   own_front.py lines   moves the skin smoothly so that three lines lie where the photos show them: gap above the bumper, edge of the upper grille, lower edge of the
                        headlamp (each solved in 3D from 5-11 views; they also fit the photos of the first car, which were not used for this)
   own_front.py bumper  puts the skin below the gap line onto the shape of cad/bumper.py and stores the outline of the indicator
Run both once after tools/rescale.py.   ../../../.venv/bin/python own_front.py lines && ../../../.venv/bin/python own_front.py bumper"""
import sys, os, json, numpy as np
H = os.path.dirname(os.path.abspath(__file__)); D = os.path.join(H, '..'); sys.path.insert(0, os.path.join(H, '..', '..', '..', 'cad'))
from shellgeo import skin, DZ
# photo frame: x forward from the front axle, y left, z up from the wheel centres of the photographed car (CAD z = z + DZ)
TOP = [(753.9, 0, 258), (753.5, 36.8, 258.1), (752, 82.8, 258.5), (749.6, 128.8, 259), (746.3, 174.7, 259.6), (743.2, 211.4, 260), (738.6, 257.2, 260.2), (733, 302.9, 260.3), (725.9, 348.4, 260.4), (718.1, 384.4, 260.6), (706, 428.8, 261.2), (693.8, 473.2, 261.7), (681.4, 517.5, 262.2), (670.2, 552.6, 262.6), (654.5, 595.9, 263), (637.3, 638.6, 263.3), (617.4, 680.1, 263.3), (597.5, 711.1, 263.3), (564.7, 743.2, 263.1), (525.5, 767.2, 262.9), (485.6, 790.4, 264.8), (453, 806.9, 267.6), (409.2, 820.8, 270.8), (364.2, 830.2, 273), (318.5, 835.7, 273.4), (272.6, 837.8, 270.8)]
GRILLE = [(741.7, 0, 278.3), (741.7, 17.4, 278.2), (741.4, 40.6, 277.8), (740, 63.8, 277.8), (739, 81.1, 278), (738, 104.3, 278.4), (737.1, 127.5, 279), (736.2, 144.9, 279.4), (734.2, 168, 279.9), (731.5, 191, 280.3), (729.2, 208.3, 280.8), (726.4, 231.3, 282.2), (723.2, 254.1, 284.9), (719.3, 270.8, 288.3), (712.7, 290.6, 297.3), (706.3, 305.3, 313.6), (698.2, 312.8, 326.7), (685.2, 321.2, 344), (673.5, 328.2, 363.4), (668.5, 331.5, 372.5)]
LAMP = [(701.7, 411.2, 281.1), (696.8, 442.2, 280.5), (688.2, 482.3, 281.6), (677.5, 522.1, 282.5), (664.8, 561.5, 283), (650.6, 600.5, 283.5), (636.1, 637, 284.1), (620.1, 670.9, 284.3), (599.1, 704.6, 283.5), (562.4, 745.2, 286.6)]


def arc(P): return np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
def resample(P, n): P = np.asarray(P, float); s = arc(P); return np.stack([np.interp(np.linspace(0, s[-1], n), s, P[:, i]) for i in range(3)], 1)
def load(): return dict(np.load(os.path.join(D, 'skin.npz'))), json.load(open(os.path.join(D, 'lines.json'))), json.load(open(os.path.join(D, 'details.json')))
def store(z, j, t): np.savez_compressed(os.path.join(D, 'skin.npz'), **z); json.dump(j, open(os.path.join(D, 'lines.json'), 'w')); json.dump(t, open(os.path.join(D, 'details.json'), 'w'))


def lines():
    from scipy.interpolate import RBFInterpolator; from scipy.spatial import cKDTree
    z, j, t = load(); K = skin(); X = K.X; up = np.array([0, 0, DZ]); L = {k: np.array(v['p'], float) + up for k, v in j.items()}; new = {k: np.array(v, float) + up for k, v in dict(bump_top=TOP, grille_low=GRILLE, lamp_low=LAMP).items()}; A, B = [], []
    def pair(old, nw, n): old = K.on(old); A.append(resample(old, n)); B.append(resample(nw, n))
    o = L['bump_top']; pair(o if o[0, 1] < 5 else o[::-1], new['bump_top'], 60); o = L['grille_low']; pair(o if abs(o[0, 1]) < 5 else o[::-1], new['grille_low'], 40)
    o = K.on(L['lamp_low']); n = new['lamp_low']; low = (o[:, 2] < 340) & (o[:, 1] > n[0, 1]) & (o[:, 1] < n[-1, 1]); q = o[low]; q = q[np.argsort(q[:, 1])]; A.append(q); B.append(np.stack([np.interp(q[:, 1], n[:, 1], n[:, i]) for i in range(3)], 1))
    print('largest move at the lines (mm): gap', np.abs(B[0] - A[0]).max(0).round(1), 'grille', np.abs(B[1] - A[1]).max(0).round(1), 'lamp', np.abs(B[2] - A[2]).max(0).round(1))
    fix = np.vstack([K.on(L[k])[::3] for k in ('hood_front', 'hood_gap', 'arch_f', 'lamp_split')] + [o[(o[:, 2] > 345) | (o[:, 1] > n[-1, 1] + 45)][::3]]); mv = np.vstack(A); kd = cKDTree(mv); fix = fix[kd.query(fix)[0] > 24]; far = X[(kd.query(X)[0] > 95) & (X[:, 0] > -200)][::9]; far = far[far[:, 2] > 330]
    P = np.vstack(A + [fix, far]); V = np.vstack([b - a for a, b in zip(A, B)] + [0 * fix, 0 * far]); _, u = np.unique(np.round(P / 2.5), axis=0, return_index=True); P, V = P[u], V[u]; m = P[:, 1] > 3; P, V = np.vstack([P, P[m] * [1, -1, 1]]), np.vstack([V, V[m] * [1, -1, 1]])
    f = RBFInterpolator(P, V, kernel='linear', smoothing=2., neighbors=90); i = np.where((X[:, 0] > 150) & (kd.query(X)[0] < 260))[0]; d = f(X[i]); w = np.clip((X[i, 0] - 150) / 60, 0, 1) * np.clip((260 - kd.query(X[i])[0]) / 120, 0, 1); d *= (w * w * (3 - 2 * w))[:, None]; c = np.abs(X[i, 1]) < 1e-6; d[c, 1] = 0
    Y = X.copy(); Y[i] += d; print('vertices moved', len(i), 'largest', np.abs(d).max(0).round(1)); z['X'] = (Y - up).astype(z['X'].dtype)
    j['bump_top']['p'] = resample(TOP, 120).round(2).tolist(); j['grille_low']['p'] = resample(GRILLE, 80).round(2).tolist(); p = np.array(j['lamp_low']['p'], float); g = np.zeros(len(p)); q = K.on(p + up)
    dl = f(q); lo = (q[:, 2] < 345); p2 = q + dl * lo[:, None]; j['lamp_low']['p'] = (p2 - up).round(2).tolist()
    for k in ('seam_a', 'seam_b'):
        if k in t: q = K.on(np.array(t[k], float) + up); t[k] = (q + f(q) - up).round(1).tolist()
    store(z, j, t)


def bumper():
    import bumper as bm
    z, j, t = load(); B = bm.bumper(); K = skin(); X = K.X.copy(); sr = bm.srho(X); s, rho = sr[:, 0], sr[:, 1]; a = K.L['arch_f']; a = a[np.argsort(a[:, 2])]; low = a[(a[:, 0] > 150)]; xa = np.interp(X[:, 2], low[:, 2], low[:, 0])
    top = np.array([float(B.F[1](u)) for u in s]) + 2.6; m = (X[:, 0] > 180) & (X[:, 2] < top - 1.) & (X[:, 0] > xa + 1.) & (rho > -110); w = np.clip((top - X[:, 2] - 1.) / 11., 0, 1); w = w * w * (3 - 2 * w); P = X[m].copy()
    for _ in range(25): g = B.normals(P, mode=1); P = P - g[:, :3] * np.clip(g[:, 3:4], -12, 12) * .9
    c = np.abs(X[m][:, 1]) < 1e-6; P[c, 1] = 0; Y = X.copy(); Y[m] = X[m] + (P - X[m]) * w[m][:, None]; d = np.linalg.norm(Y - X, axis=1); print('vertices', m.sum(), 'moved up to', round(d.max(), 1), 'mm, median', round(float(np.median(d[m])), 1), 'left over', np.round(np.abs(B.normals(P, mode=1)[:, 3]).max(), 2))
    z['X'] = (Y - [0, 0, DZ]).astype(z['X'].dtype); s0, s1 = bm.s_of(bm.IND[0]), bm.s_of(bm.IND[1]); r = bm.IND[4]; q = bm.rrect(s1 - s0, bm.IND[3] - bm.IND[2], r, (s0 + s1) / 2, (bm.IND[2] + bm.IND[3]) / 2)[0]; e = np.vstack([q, q[:1]]); d = np.r_[0, np.cumsum(np.hypot(*np.diff(e, axis=0).T))]; u = np.linspace(0, d[-1], 90, endpoint=False); e = np.c_[np.interp(u, d, e[:, 0]), np.interp(u, d, e[:, 1])]; I = bm.at(e[:, 0], 0., e[:, 1])
    for _ in range(12): g = B.normals(I, mode=1); I = I - np.c_[g[:, :2] * g[:, 3:4], 0 * g[:, 3]]
    j['indicator']['p'] = np.round(I - [0, 0, DZ], 2).tolist(); print('indicator', np.round(I[::15]).astype(int).tolist())
    for n in ('fog', 'lgr_side', 'fb_face', 'fb_step', 'fb_step2'): j.pop(n, None)
    for n in ('low_top', 'low_side', 'low_bot', 'bar1', 'bar2', 'fog_hole', 'plate_f'): t.pop(n, None)
    store(z, j, t)


if __name__ == '__main__': dict(lines=lines, bumper=bumper)[sys.argv[1]]()
