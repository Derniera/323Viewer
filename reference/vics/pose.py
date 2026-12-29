"""Position of the BP 1.8 engine in the BA body, from a photo that shows cam cover and right strut tower (strut removed):
camera known in the engine frame -> rays to the strut opening and its three holes -> lean and position of the engine."""
import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from cam import *; sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'cad')); import layout as L
c = Cam((1000, 563), np.load(sys.argv[1])); TM = np.array(L.TOPM, float) * [1, -1, 1]
RIM = [(10, 24), (20, 18), (30, 14.5), (40, 12.3), (50, 11), (60, 10.6), (70, 11), (80, 12.6), (90, 17), (97, 23), (101, 30), (100, 37), (95.5, 43), (88, 49), (80, 54), (70, 59), (60, 63), (50, 65.8), (40, 67), (30, 67.4), (20, 66), (10, 63), (2, 59)]; HOL = [(22, 12), (111.5, 17), (24, 84.3)]
def ry(a): s, k = np.sin(a), np.cos(a); return np.array([[k, 0, -s], [0, 1, 0], [s, 0, k]])  # engine -> car: leans back by a
def res(p, det=False):
    a, t, Rh, r, ph, dz = p[0], p[1:4], p[4], p[5], p[6], p[7]; Q = ry(a).T; e = []; w = np.linspace(0, 2 * np.pi, 181)
    ce = TM + [0, 0, -6 + dz]; ring = c.proj((np.stack([ce[0] + Rh * np.cos(w), ce[1] + Rh * np.sin(w), np.full(181, ce[2])], 1) - t) @ Q.T)
    for q in RIM: d = np.hypot(*(ring - q).T); e.append(d.min() / 1.2)
    h = np.array([[ce[0] + r * np.cos(ph + k * 2 * np.pi / 3), ce[1] + r * np.sin(ph + k * 2 * np.pi / 3), ce[2]] for k in range(3)]); H = c.proj((h - t) @ Q.T); m = np.array(HOL); D = np.hypot(*(H[:, None] - m[None]).transpose(2, 0, 1)); o = D.argmin(0)
    if det: return e, D.min(0), o
    return np.r_[e, D.min(0) / 1.2, dz / 5., (r - R0) / 15., (Rh - 48) / 20., (p[2] - Y0) / SY]
Y0 = float(sys.argv[2]) if len(sys.argv) > 2 else -137.; SY = float(sys.argv[3]) if len(sys.argv) > 3 else 6.; R0 = 62.
best = None
for ph in np.radians(np.arange(0, 120, 15)):
    for a in (-15, -5, 5, 15):
        q = least_squares(res, [np.radians(a), 168, -137, 72, 48, 62, ph, 0], x_scale=[.05, 10, 10, 10, 5, 5, .2, 3], loss='soft_l1'); best = q if best is None or q.cost < best.cost else best
p = best.x; e, d, o = res(p, True); print('lean %.1f deg, crank axis x %.0f y %.0f z %.0f, opening d %.0f, holes on r %.0f at %.0f deg, plane dz %.1f' % (np.degrees(p[0]), *p[1:4], 2 * p[4], p[5], np.degrees(p[6]) % 120, p[7]), 'cost', round(best.cost, 2)); print('rim px', np.round(np.array(e) * 1.2, 1).tolist(), 'holes px', d.round(1), o, 'strut top (left)', L.TOPM)
J = best.jac; cov = np.linalg.pinv(J.T @ J); print('+-', (np.sqrt(np.diag(cov))[:7] * [57.3, 1, 1, 1, 1, 1, 57.3]).round(1), '(lean, x, y, z, Rh, r, angle)')
print('front lean of the engine = %.1f deg' % -np.degrees(p[0]))
