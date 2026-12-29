# step 1: cameras of 0017 and 0023 from symmetric body points only (struts + upper panel holes of the dimension sheet fix scale and level)
# step 2: engine pose from the cam cover in 0023, then 0011 / 0019 with the same engine
import os; os.environ['OPENBLAS_NUM_THREADS'] = '1'
import numpy as np; from scipy.optimize import least_squares; from scipy.spatial.transform import Rotation as Ro
# name: (0017 car right, 0017 car left, 0023 right, 0023 left)
P = dict(A=((406, 686), (1126, 697), (284.3, 472.3), (725.5, 460.8)), B=((636, 693), (901.6, 697), (426.8, 472), (590, 468.4)), C=((280.5, 590.3), (1247.5, 606.9), (195.1, 421), (790.5, 404.7)), D=((159, 538.2), (1363.4, 558.4), (113.5, 391.2), (850, 375)), E=((89.5, 522), (1427.6, 543.7), None, None), G=((346.5, 708.8), (1180.4, 720.6), (243, 491), (759, 472.3)), H=((238.4, 579.4), (1288.8, 594.6), (169.2, 413.7), (811.2, 400.1)), I=((192.8, 538.6), (1331.6, 555.6), (133.2, 390.1), (820.4, 389.3)), J=((345.2, 627.2), (1173.8, 642.1), (240, 437.7), (695.6, 427)), S=((326, 161), (1210.4, 184.8), (200, 184), (729, 181.6)))
N = [n for n in P if n != 'S']; X0 = dict(A=(560, 260, 392), B=(544, 131, 392), C=(480, 420, 395), D=(500, 560, 400), E=(520, 640, 410), G=(580, 330, 385), H=(500, 480, 400), I=(480, 530, 400), J=(540, 310, 395)); SZ = [(1600, 900), (960, 540)]; F0 = [1300., 800.]
def proj(c, Q, sz): X = Ro.from_rotvec(c[:3]).apply(Q) + c[3:6]; f = np.exp(c[6]); z = np.maximum(X[:, 2], 50); return np.c_[f * X[:, 0] / z + sz[0] / 2, f * X[:, 1] / z + sz[1] / 2]
def cam(el, dist, f, t=(250, 0, 420), yaw=0): e, a = np.radians(el), np.radians(yaw); d = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)]); C = np.array(t) + d * dist; z = -d; x = np.cross([0, 0, 1.], d); x /= np.linalg.norm(x); R = np.array([x, np.cross(z, x), z]); return np.r_[Ro.from_matrix(R).as_rotvec(), -R @ C, np.log(f)]
def body(v, asym): return {n: (v[3 * i:3 * i + 3] * [1, -1, 1], v[3 * i:3 * i + 3]) for i, n in enumerate(N)} | {'S': (np.array([-14.8, -552.7, 541]), np.array([-14.8, 552.7, 541]))}
def res(v, xb, zb, full=False):
    B = body(v, 0); r = []; out = {}
    for k in (0, 1):
        c = v[27 + 7 * k:34 + 7 * k]
        for n, o in P.items():
            for s in (0, 1):
                q = o[2 * k + s]
                if q is None: continue
                e = proj(c, B[n][s][None], SZ[k])[0] - q; r += list(e / (2.2 if k == 0 else 1.6)); out[(n, k, s)] = np.hypot(*e)
        r.append((c[6] - np.log(F0[k])) / .35)
    i = 3 * N.index('B'); r += [(v[i] - xb) / 6, (v[i + 2] - zb) / 5]; r += list((v[:27] - np.concatenate([X0[n] for n in N])) / 150)
    return out if full else np.array(r)
def solve(xb=544., zb=391.):
    best = None
    for e1 in (30, 42):
        for e2 in (25, 38):
            v = np.r_[np.concatenate([X0[n] for n in N]).astype(float), cam(e1, 1500, F0[0]), cam(e2, 1500, F0[1])]; s = least_squares(res, v, args=(xb, zb), loss='soft_l1', max_nfev=400); best = s if best is None or s.cost < best.cost else best
    return best
E0 = np.array([153., -128., 77.]); H = 366.; COV = dict(b1=(112, -204, H), b2=(112, -62, H), b3=(112, 57, H), b4=(114, 168, H), cap=(61, -158, 409))
OBS = {'0023': dict(b1=(285.8, 326.3), b2=(370, 326), b3=(439.5, 324.5), b4=(503.7, 324.7), cap=(315.8, 289.5))}
def lean(Q, a): c, s = np.cos(a), np.sin(a); return np.c_[Q[:, 0] * c + Q[:, 2] * s, Q[:, 1], -Q[:, 0] * s + Q[:, 2] * c]
if __name__ == '__main__':
    for xb, zb in ((544., 391.), (560., 391.), (544., 375.)):
        s = solve(xb, zb); v = s.x; o = res(v, xb, zb, True); print(f'panel holes at x {xb:.0f} z {zb:.0f}: cost {s.cost:.1f}, median px {np.median(list(o.values())):.1f}, worst', sorted(((round(b, 1), a) for a, b in o.items()), reverse=True)[:3])
        print('   points', {n: np.round(v[3 * i:3 * i + 3]).astype(int).tolist() for i, n in enumerate(N)})
        for k in (0, 1): c = v[27 + 7 * k:34 + 7 * k]; C = -Ro.from_rotvec(c[:3]).inv().apply(c[3:6]); print('   camera', k, 'f', round(float(np.exp(c[6]))), np.round(C).tolist())
        c = v[34:41]; q = np.array([COV[n] for n in COV], float); ob = np.array([OBS['0023'][n] for n in COV])
        for free in (0, 1):
            g = lambda w: np.r_[((proj(c, lean(q, w[3] * free) + E0 + w[:3], SZ[1]) - ob) / 1.5).ravel(), [w[1] / 40]] if free else np.r_[((proj(c, q + E0 + w[:3], SZ[1]) - ob) / 1.5).ravel(), [w[1] / 40, w[3]]]
            t = least_squares(g, [0, 0, 0, .1 * free], loss='soft_l1'); D = lean(np.array([[-165., 299, -95]]), t.x[3] * free)[0] + E0 + t.x[:3]; print('     engine', 'leaning' if free else 'upright', 'crank', np.round(E0 + t.x[:3]).tolist(), 'lean', round(float(np.degrees(t.x[3] * free)), 1), 'diff', np.round(D).tolist(), 'cost', round(t.cost, 1), 'cap/cover at', np.round(lean(q[[1, 4]], t.x[3] * free) + E0 + t.x[:3]).tolist())
        if (xb, zb) == (544., 391.): np.save('bodycams.npy', v)
