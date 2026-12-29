# lean from structure: throttle body, vacuum cap and cable bracket seen in 0011 (engine referenced) and 0023 (body referenced camera, fixed)
import os; os.environ['OPENBLAS_NUM_THREADS'] = '1'
import numpy as np; from scipy.optimize import least_squares; from scipy.spatial.transform import Rotation as Ro
import engpos5 as B5; from engpos4 import proj, lean, cam
v5 = np.load('bodycams.npy'); C23 = v5[B5.K + 7:B5.K + 14]; H = 366.
F = {'b1': ((112, -204, H), (5, 8, 5)), 'b2': ((112, -62, H), (5, 6, 5)), 'b3': ((112, 57, H), (5, 6, 5)), 'b4': ((114, 168, H), (5, 8, 5)), 'cap': ((61, -158, 409), (12, 12, 8)), 'p1': ((0, -138.75, 386), (3, 1, 6)), 'p2': ((0, -46.25, 386), (3, 1, 6)), 'p3': ((0, 46.25, 386), (3, 1, 6)), 'h1': ((165, -115, 300), (40, 10, 40)), 'h2': ((165, 121, 300), (40, 10, 40)),
     'green': ((-120, -90, 400), (120, 60, 60)), 'tb': ((-170, 240, 380), (120, 30, 60)), 'brk': ((-110, 90, 400), (120, 60, 60))}
N = list(F); X0 = np.array([F[n][0] for n in N], float); SG = np.array([F[n][1] for n in N], float); K = X0.size
O = {'0011': dict(b1=(228, 413), b2=(393, 403), b3=(531, 395), b4=(655, 393), cap=(274, 338), p1=(304, 281), p2=(405, 277), p3=(507, 270), h1=(338, 456), h2=(593, 440), green=(364.8, 50), tb=(684, 60), brk=(554, 93)), '0005': dict(b1=(86.2, 402), b2=(286.4, 413.5), b3=(455.9, 425), b4=(613.7, 444.3), cap=(146.3, 321.9), h1=(218.7, 462), h2=(529.8, 482.8)), '0019': dict(b1=(89, 192), b2=(163, 191.5), b3=(221, 190.5), b4=(274.5, 190), cap=(112, 163), p1=(129, 141), p2=(173, 141), h1=(139.5, 218), h2=(251, 213), tb=(297.5, 53)), '0023': dict(b1=(285.8, 326.3), b2=(370, 326), b3=(439.5, 324.5), b4=(503.7, 324.7), cap=(315.8, 289.5), green=(363.2, 202), tb=(521, 206.3), brk=(453.7, 230))}
SZ = {'0011': (1000, 563), '0005': (770, 510), '0019': (480, 270)}; F0 = {'0011': 740, '0005': 850, '0019': 410}; S = {'0011': 2., '0005': 2.5, '0019': 1.1, '0023': 1.6}; ST = {'0011': [((-15, -552.7, 524), (47, 37))], '0019': [((-15, -552.7, 541), (24, 28)), ((-15, 552.7, 541), (478.5, 20))]}
E0 = np.array([177., -134., 73.])
def res(v, a_fix=None, jit=None, det=False, body=True):
    g = v[:4]; a = g[3] if a_fix is None else a_fix; X = v[4:4 + K].reshape(-1, 3); r = [((X - X0) / SG).ravel(), [g[1] / 15, g[0] / 200, g[2] / 200]]; k = 4 + K; out = {}
    for n in ('0011', '0005', '0019', '0023'):
        idx = [N.index(m) for m in O[n]]; o = np.array(list(O[n].values()), float); W = lean(X[idx], a) + E0 + g[:3]
        if n == '0023': m = proj(C23, W, (960, 540))
        else: c = v[k:k + 7]; k += 7; m = proj(c, W, SZ[n]); r.append([(c[6] - np.log(F0[n])) / .2])
        e = m - o - (jit[n][:len(o)] if jit else 0); out[n] = np.round(np.hypot(*e.T), 1).tolist(); r.append((e / S[n]).ravel())
        if body:
            for p, q in ST.get(n, []): r.append((proj(c, np.array([p], float), SZ[n])[0] - q) / (S[n] * 1.5))
    return out if det else np.concatenate([np.ravel(x) for x in r])
def start(): return np.r_[0, 0, 0, .15, X0.ravel(), cam(50, 1000, F0['0011'], (300, -50, 430)), cam(65, 1000, F0['0005'], (300, -134, 430)), cam(50, 1000, F0['0019'], (250, 0, 430))]
if __name__ == '__main__':
    best = None
    for a0 in (0., .2):
        v0 = start(); v0[3] = a0; s = least_squares(res, v0, loss='soft_l1', max_nfev=120); best = s if best is None or s.cost < best.cost else best
    v = best.x; print('free lean', round(float(np.degrees(v[3])), 1), 'crank', np.round(E0 + v[:3]).tolist(), 'cost', round(best.cost, 1)); [print('  ', n, e) for n, e in res(v, det=True).items()]; D = lean(np.array([[-165., 299, -95]]), v[3])[0] + E0 + v[:3]; print('diff', np.round(D).tolist())
    print('engine features', {n: np.round(p).astype(int).tolist() for n, p in zip(N, v[4:4 + K].reshape(-1, 3)) if n in ('green', 'tb', 'brk', 'cap', 'h1', 'h2', 'b1', 'b4')})
    for a in (0, 5, 8, 11, 14): s = least_squares(res, v, kwargs=dict(a_fix=np.radians(a)), loss='soft_l1', max_nfev=60); D = lean(np.array([[-165., 299, -95]]), np.radians(a))[0] + E0 + s.x[:3]; print(f'lean fixed {a:3d}: cost {s.cost:6.1f} crank {np.round(E0 + s.x[:3]).tolist()} diff {np.round(D).tolist()}')
    s = least_squares(res, v, kwargs=dict(body=False), loss='soft_l1', max_nfev=80); print('without strut points in 0011/0019: lean', round(float(np.degrees(s.x[3])), 1), 'crank', np.round(E0 + s.x[:3]).tolist()); np.save('lean6.npy', v)
