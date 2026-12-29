"""Engine position and lean in the 323 BA *sedan*.  Photo S (sedan bay) has a camera solved from the body; photos P (Protege BP, from above)
and R (same engine type) only fix the relative positions of the engine features.  Spark plug spacing 92.5 mm is the scale."""
import os; os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import sys, numpy as np; from scipy.optimize import least_squares; from scipy.spatial.transform import Rotation as Ro; import sedancam as S
F = dict(p1=((0, -138.75, 386), (3, 1, 8)), p2=((0, -46.25, 386), (3, 1, 8)), p3=((0, 46.25, 386), (3, 1, 8)), p4=((0, 138.75, 386), (3, 1, 8)),
         m2=((112, -8, 362), (6, 10, 6)), m3=((112, 170, 362), (8, 12, 6)), rl=((0, -222, 375), (60, 20, 15)), cap=((61, -158, 409), (15, 15, 10)),
         pcv=((-80, -80, 385), (25, 60, 20)), hk=((112, -172, 296), (12, 20, 20)), h1=((150, -115, 300), (40, 20, 40)), h3=((150, 116, 300), (40, 20, 40)), lev=((-130, 198, 360), (18, 12, 15)), tbm=((-193, 238, 360), (14, 12, 15)),
         br=((62, 188, 378), (20, 12, 20)), db=((95, 212, 340), (25, 12, 25)))
O = dict(P=dict(p1=(185, 338.3), p2=(266.7, 343.3), p3=(348.3, 345), p4=(427.3, 346.7), m2=(300, 416.7), m3=(460, 438.3), cap=(152.7, 378.3), rl=(109.3, 328.3), h1=(201.7, 465), h3=(410, 478.3), tbm=(530, 150), lev=(497.5, 207.5), pcv=(221, 273.3), br=(473.3, 376.7), db=(498.3, 430)),
         R=dict(p1=(415, 423.5), p2=(507.5, 435), p3=(607.5, 450), m2=(538.5, 535), m3=(737.5, 581), rl=(327.5, 390.5), cap=(359, 440), hk=(355, 570), h1=(413.5, 607.5), h3=(677.5, 654), pcv=(482.5, 332.5), lev=(854.8, 296), br=(755, 489), db=(789, 570)),
         S=dict(m2=(613.3, 339), m3=(781, 353), cap=(461.7, 278.5), rl=(412.7, 244), hk=(455, 383.3), pcv=(533.3, 205), lev=(817.5, 160), tbm=(850, 115), br=(796.7, 285), db=(818.5, 340)))
SZ = dict(P=(800, 600), R=(1600, 1200)); F0 = dict(P=760, R=1500); SG = dict(P=2.2, R=3.5, S=3.)
N = list(F); X0 = np.array([F[n][0] for n in N], float); SX = np.array([F[n][1] for n in N], float); K = X0.size
def prj(c, P, wh): q = P @ Ro.from_rotvec(c[:3]).as_matrix().T + c[3:6]; a = q[:, :2] / q[:, 2:3]; return a * (1 + c[7] * (a ** 2).sum(1, keepdims=True)) * np.exp(c[6]) + np.array(wh) / 2
def look(pos, at, f, up=(0, 0, 1)): z = np.array(at, float) - pos; z /= np.linalg.norm(z); x = np.cross(z, up); x /= np.linalg.norm(x); y = np.cross(z, x); R = np.stack([x, y, z]); return np.r_[Ro.from_matrix(R).as_rotvec(), -R @ np.array(pos, float), np.log(f), 0.]
def lean(X, a): c, s = np.cos(a), np.sin(a); return X @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]).T
def res(v, cam, a=None, jit=None, det=False, diff=None):
    g = v[:4]; ang = g[3] if a is None else a; X = v[4:4 + K].reshape(-1, 3); r = [((X - X0) / SX).ravel()]; k = 4 + K; out = {}
    for n in 'PRS':
        ix = [N.index(m) for m in O[n]]; o = np.array(list(O[n].values()), float)
        if n == 'S': m = S.proj(cam, lean(X[ix], ang) + g[:3])
        else: c = v[k:k + 8]; k += 8; m = prj(c, X[ix], SZ[n]); r.append([(c[6] - np.log(F0[n])) / .25, c[7] / .05])
        e = m - o - (0 if jit is None else jit[n]); out[n] = dict(zip(O[n], np.round(np.hypot(*e.T), 1).tolist())); r.append((e / SG[n]).ravel())
    if diff: D = lean(np.array([[-165., 299, -95]]), ang)[0] + g[:3]; r.append([(D[0] + 0) / diff, (D[2] - 15) / (1.5 * diff)])
    return out if det else np.concatenate([np.ravel(x) for x in r])
def start(a): return np.r_[180, -134, 75, a, X0.ravel(), look((350, -30, 1300), (20, 20, 330), F0['P']), look((900, -250, 1000), (60, 40, 330), F0['R'])]
def solve(cam, v0=None, **k):
    best = None
    for a in ((.05, .25) if v0 is None else (0,)): s = least_squares(res, start(a) if v0 is None else v0, args=(cam,), kwargs=k, loss='soft_l1', max_nfev=150); best = s if best is None or s.cost < best.cost else best
    return best
def show(t, s, a=None): g = s.x[:4]; ang = g[3] if a is None else a; D = lean(np.array([[-165., 299, -95]]), ang)[0] + g[:3]; print(f'{t:26s} lean {np.degrees(ang):5.1f}  crank {np.round(g[:3]).tolist()}  diff {np.round(D).tolist()}  cost {s.cost:.1f}')
if __name__ == '__main__':
    C = np.load(S.H + '/sedancam.npy'); s = solve(C[0]); show('sedan photo alone', s); [print('  ', n, q) for n, q in res(s.x, C[0], det=True).items()]; X = s.x[4:4 + K].reshape(-1, 3); print('   features', {n: np.round(x).astype(int).tolist() for n, x in zip(N, X) if n[0] != 'p' or n == 'pcv'})
    for a in (0, 4, 8, 12, 16, 20): show(f'lean fixed at {a}', solve(C[0], s.x, a=np.radians(a)), np.radians(a))
    d = solve(C[0], s.x, diff=20); show('with drive shafts in line', d); np.save(S.H + '/engsed.npy', d.x)
    rng = np.random.default_rng(1); G = []
    for c in C[1:]: J = {n: rng.normal(0, SG[n] * .6, (len(O[n]), 2)) for n in O}; q = solve(c, d.x, diff=20, jit=J).x; G.append([*q[:3], np.degrees(q[3])])
    print('spread x y z lean', np.round(np.std(G, 0), 1).tolist(), 'mean', np.round(np.mean(G, 0), 1).tolist())
