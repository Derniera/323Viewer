"""Position of the BP 1.8 VICS engine in the 323 BA body from one photo of the whole engine bay (both strut towers visible).
Camera and engine pose are solved together: engine points from the head cover gasket / spark plugs / VICS chamber, body points = strut towers (suspension geometry)."""
import sys, os; os.environ.setdefault('OPENBLAS_NUM_THREADS', '3'); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from cam import *; sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'cad')); import layout as L
E = [(112, -201, 358, 151, 216, 2, 6), (112, -67.5, 361, 234, 217, 1, 3), (112, 52.4, 361, 301, 218, 1, 3), (112, 160, 361, 366, 218, 1.5, 3), (-114.6, -53.4, 361, 243, 128, 1.5, 3), (-114.6, 68, 361, 305, 128, 1.5, 3), (-114.6, 169.5, 361, 361, 128, 1.5, 3),
     (0, -138.75, 385, 194.5, 165.5, 1.5, 12), (0, -46.25, 385, 244, 165.5, 1.5, 12), (0, 46.25, 385, 293.5, 165.5, 1.5, 12), (0, 138.75, 385, 342, 169, 1.5, 12), (71, -157, 432, 178, 182, 2, 8), (-235, 161, 397, 357, 64, 3, 10), (-277, -10, 400, 262, 68, 4, 12)]
T_ = np.array(L.TOPM, float); O = np.array(E, float); B = np.array([[T_[0], -T_[1], T_[2], 81.5, 70.5], [T_[0], T_[1], T_[2], 608, 70.5]])
def ry(a): s, k = np.sin(a), np.cos(a); return np.array([[k, 0, s], [0, 1, 0], [-s, 0, k]])  # as layout.ENGINE: positive = top leans to the front
def res(p, lean=None, full=False):
    c = Cam((700, 388), p[:8]); a, t = p[8], p[9:12]; X = O[:, :3].copy(); X[:, 2] += p[12:]; V = X @ ry(a).T + t; r = (c.proj(V) - O[:, 3:5]) / O[:, 5:6]; b = (c.proj(B[:, :3]) - B[:, 3:5]) / 1.5
    if full: return np.hypot(*(r * O[:, 5:6]).T), np.hypot(*(b * 1.5).T), c
    e = [(p[6] - np.log(640)) / .3, p[7] / .03, *(p[12:] / O[:, 6]), (t[1] + 137) / 15, c.p[3] * 0]
    if lean is not None: e.append((a - np.radians(lean)) * 2000)
    return np.r_[r.ravel(), b.ravel(), e]
def run(lean):
    best = None
    for s in ((1400, 0, 1300), (1700, 0, 1500), (1300, 0, 1800)):
        r, c = look(np.array(s, float), (100, 0, 350)); q = least_squares(res, np.r_[r, c, np.log(640), 0., np.radians(10 if lean is None else lean), 168, -137, 72, np.zeros(len(O))], args=(lean,), loss='soft_l1', x_scale=np.r_[.05, .05, .05, 50, 50, 50, .1, .02, .05, 10, 10, 10, np.full(len(O), 5.)], max_nfev=300); best = q if best is None or q.cost < best.cost else best
    return best
if __name__ == '__main__':
    for lean in (None, 6, 8, 10, 12, 14, 16):
        q = run(lean); p = q.x; e, b, c = res(p, full=True); D = ry(p[8]) @ np.array([-181.5, 215, -62]) + p[9:12]
        print('lean', lean, '-> %.1f' % np.degrees(p[8]), 'cost %.1f' % q.cost, 'crank x %.0f y %.0f z %.0f' % tuple(p[9:12]), 'camera', p[3:6].round(), 'f %.0f k1 %.3f' % (np.exp(p[6]), p[7]), 'px', e.round(1), 'towers', b.round(1))
        if lean in (None, 10): np.save(sys.argv[1] + f'/cam8_{lean}.npy', p)
