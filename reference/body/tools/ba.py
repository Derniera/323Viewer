import sys, numpy as np, json; sys.path.insert(0, __file__.rsplit('/',1)[0]); from pts import P
from scipy.optimize import least_squares; from scipy.sparse import lil_matrix
from scipy.spatial.transform import Rotation as Ro
W, H = 1920, 1440; WB = 2605.
N = sorted(P); idx = {n: i for i, n in enumerate(N)}; obs = [(idx[n], s, im, u, v, w) for n in N for s, im, u, v, w in P[n]]
I = np.array([o[0] for o in obs]); S = np.array([o[1] for o in obs], float); M = np.array([o[2] for o in obs]); UV = np.array([o[3:5] for o in obs]); Wt = np.array([o[5] for o in obs]); C0 = S == 0
def proj(X, cam, f, k1, cx=W/2, cy=H/2):
    q = Ro.from_rotvec(cam[..., :3]).apply(X) + cam[..., 3:]; x, y = q[..., 0] / q[..., 2], q[..., 1] / q[..., 2]; r2 = x * x + y * y; d = 1 + k1 * r2
    return np.stack([cx + f * d * x, cy + f * d * y], -1), q[..., 2]
def look(C, T):  # camera at C looking at T, image y down
    z = (T - C) / np.linalg.norm(T - C); x = np.cross(z, [0, 0, 1]); x /= np.linalg.norm(x); y = np.cross(z, x); R = np.stack([x, y, z]); return np.r_[Ro.from_matrix(R).as_rotvec(), -R @ C]
T = np.array([-1300, 0, 300.]); L = np.array([-800, 0, 200.]); K = np.array([-2000, 0, 200.])
cams0 = np.array([look(np.array([3000, 2200, 1300.]), L), look(np.array([3000, -2200, 1300.]), L), look(np.array([-5600, -2200, 1300.]), K), look(np.array([-5600, 2200, 1300.]), K), look(np.array([3800, 0, 1500.]), L), look(np.array([-6500, 0, 1500.]), K)])
G = dict(emblem_f=(740, 0, 270), emblem_r=(-3500, 0, 560), hub_f=(0, 760, 0), hub_r=(-2605, 760, 0)); X0 = np.array([G.get(n, (-900, 700, 300)) for n in N], float)
for n in N:
    if n.startswith(('lamp_in', 'lamp_split', 'corner', 'ind', 'bar', 'bump')): X0[idx[n]] = (650, 550, 200)
    if n.startswith(('trunk', 'lamp_gap', 'tail', 'rev')): X0[idx[n]] = (-3300, 500, 400)
    if n in ('nozzle', 'hood_rc', 'ws_top'): X0[idx[n]] = (-300, 400, 600)
hf, hr = idx['hub_f'], idx['hub_r']; cen = [idx[n] for n in N if all(o[0] == 0 for o in P[n])]
def unpack(p):
    f, k1 = p[0] * 1000, p[1]; cams = p[2:38].reshape(6, 6).copy(); cams[:, 3:] *= 1000; X = p[38:].reshape(-1, 3) * 1000; X = X.copy(); X[hf, [0, 2]] = 0; X[hr, 0] = -WB; X[hr, 2] = 0; X[cen, 1] = 0; return f, k1, cams, X
def res(p):
    f, k1, cams, X = unpack(p); Y = X[I].copy(); Y[:, 1] *= np.where(C0, 0, S); uv, z = proj(Y, cams[M], f, k1); return np.r_[((uv - UV) * Wt[:, None]).ravel(), (f - 1600) / 200, k1 * 20]
p0 = np.r_[1.6, 0., (cams0 * [1, 1, 1, .001, .001, .001]).ravel(), (X0 / 1000).ravel()]
r = least_squares(res, p0, loss='soft_l1', f_scale=3., max_nfev=400, x_scale='jac'); f, k1, cams, X = unpack(r.x); e = res(r.x)[:-2].reshape(-1, 2) / Wt[:, None]; en = np.hypot(*e.T)
print('f', round(f), 'k1', round(k1, 4), 'rms px', round(float(np.sqrt((en ** 2).mean())), 2), 'median', round(float(np.median(en)), 2)); 
for j in range(6): R = Ro.from_rotvec(cams[j, :3]).as_matrix(); print('cam', j, 'pos', np.round(-R.T @ cams[j, 3:]).tolist(), 'err', round(float(np.median(en[M == j])), 2))
for n in N: k = I == idx[n]; print(f'{n:15s}', np.round(X[idx[n]], 0).astype(int).tolist(), ' px err', ' '.join(f'{"LCR"[1 - int(s)]}{m}:{a:.1f}' for s, m, a in zip(S[k], M[k], en[k])))
json.dump(dict(f=f, k1=k1, cams=cams.tolist(), X={n: X[idx[n]].tolist() for n in N}), open(__file__.rsplit('/', 1)[0] + '/cal.json', 'w'))
