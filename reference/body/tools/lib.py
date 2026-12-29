import json, os, sys, numpy as np
from PIL import Image, ImageDraw
from scipy.optimize import least_squares
from scipy.interpolate import splprep, splev, BSpline, make_interp_spline
from scipy.ndimage import map_coordinates, gaussian_filter
from scipy.spatial.transform import Rotation as Ro
D = os.path.dirname(os.path.abspath(__file__)); IMG = os.path.join(D, '..', 'web', 'commons', 'img'); W, H = 1920, 1440
CAL = json.load(open(D + '/cal.json')); CAM = np.array(CAL['cams']); F, K1 = CAL['f'], CAL['k1']; RT = [(Ro.from_rotvec(c[:3]).as_matrix(), c[3:]) for c in CAM]
def proj(X, j, side=1):
    X = np.asarray(X, float) * [1, side, 1]; R, t = RT[j]; q = X @ R.T + t; x, y = q[..., 0] / q[..., 2], q[..., 1] / q[..., 2]; d = 1 + K1 * (x * x + y * y); return np.stack([W / 2 + F * d * x, H / 2 + F * d * y], -1)
_G = {}
def gray(j, s=1.0):
    if (j, s) not in _G: _G[(j, s)] = gaussian_filter(np.asarray(Image.open(f'{IMG}/{j:02d}.jpg').convert('L'), float), s)
    return _G[(j, s)]
def smooth2(P, step=6.):
    P = np.asarray(P, float); d = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]; k = min(3, len(P) - 1); u = np.linspace(0, d[-1], max(8, int(d[-1] / step))); return np.stack([make_interp_spline(d, P[:, i], k)(u) for i in (0, 1)], 1)
def snap(j, P, kind='dark', r=6, lam=.35, step=6., s=1.0):
    """refine a rough polyline: DP over offsets along the normal"""
    Q = smooth2(P, step); t = np.gradient(Q, axis=0); t /= np.hypot(*t.T)[:, None]; n = np.c_[-t[:, 1], t[:, 0]]; o = np.arange(-r, r + .01, .5); g = gray(j, s)
    S = Q[:, None] + n[:, None] * o[None, :, None]; I = map_coordinates(g, [S[..., 1], S[..., 0]], order=1, mode='nearest')
    if kind == 'dark': b = map_coordinates(gaussian_filter(g, 4), [S[..., 1], S[..., 0]], order=1, mode='nearest'); c = I - b
    elif kind == 'light': b = map_coordinates(gaussian_filter(g, 4), [S[..., 1], S[..., 0]], order=1, mode='nearest'); c = b - I
    else: gr = np.gradient(I, axis=1); c = -np.abs(gr) * 2 if kind == 'edge' else -gr * 2 * (1 if kind == 'edge+' else -1)
    c = c / (np.abs(c).max(1, keepdims=True).clip(8)) ; c = c + .004 * o[None] ** 2; m = len(o); T = lam * (o[:, None] - o[None]) ** 2; E = c[0].copy(); B = []
    for i in range(1, len(Q)): q = E[None] + T; k = q.argmin(1); B.append(k); E = q[np.arange(m), k] + c[i]
    k = int(E.argmin()); path = [k]
    for b in B[::-1]: k = int(b[k]); path.append(k)
    return Q + n * o[np.array(path[::-1])][:, None]
def bs(K, n, k=3):
    t = np.r_[[0] * k, np.linspace(0, 1, K - k + 1), [1] * k]; return BSpline.design_matrix(np.linspace(0, 1 - 1e-9, n), t, k).toarray()
def seg_dist(p, C):
    a, b = C[:-1], C[1:]; ab = b - a; L = (ab ** 2).sum(1).clip(1e-9); t = (((p[:, None] - a) * ab).sum(2) / L).clip(0, 1); q = a + t[..., None] * ab; d = p[:, None] - q; m = (d ** 2).sum(2).argmin(1); i = np.arange(len(p)); d = d[i, m]; ab = ab[m] / np.sqrt(L[m])[:, None]; return d[:, 0] * -ab[:, 1] + d[:, 1] * ab[:, 0], d[:, 0] * ab[:, 0] + d[:, 1] * ab[:, 1]
def fit(obs, init, K=8, reg=.6, cen=False, ends=(1, 1), n=160, verbose=''):
    """obs: [(img, side, polyline)]; init: rough 3D points; returns dense 3D polyline"""
    init = np.asarray(init, float); d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(init, axis=0), axis=1))]; g = np.linspace(0, d[-1], K); c0 = np.stack([np.interp(g, d, init[:, i]) for i in range(3)], 1); A = bs(K, n)
    if cen: c0[0, 1] = 0; c0[1, 0] = c0[0, 0]; c0[1, 2] = c0[0, 2]
    def un(p):
        c = p.reshape(K, 3) * 100
        if cen: c = c.copy(); c[0, 1] = 0; c[1, [0, 2]] = c[0, [0, 2]]
        return c
    def res(p):
        c = un(p); X = A @ c; r = [np.diff(c, 3, axis=0).ravel() / 100 * reg]
        for j, s, q in obs:
            P = proj(X, j, s); a, b = seg_dist(q, P); r.append(a / np.sqrt(len(q)) * 6); r.append(b / np.sqrt(len(q)) * 6)
            for e, w in zip((0, -1), ends):
                if w and not (cen and e == 0): r.append((P[e] - q[e]) * .12 * w)
        return np.concatenate(r)
    s = least_squares(res, (c0 / 100).ravel(), loss='soft_l1', f_scale=3., max_nfev=200, x_scale=1.); X = A @ un(s.x); e = [float(np.sqrt((seg_dist(q, proj(X, j, sd))[0] ** 2).mean())) for j, sd, q in obs]
    if verbose: print(f'{verbose:14s} rms px ' + ' '.join(f'{j}{"L" if sd > 0 else "R"}:{a:.1f}' for (j, sd, _), a in zip(obs, e)), ' from', np.round(X[0]).astype(int).tolist(), 'to', np.round(X[-1]).astype(int).tolist())
    return X, e
def draw(j, curves, out, box=None, scale=1., rough=()):
    im = Image.open(f'{IMG}/{j:02d}.jpg').convert('RGB'); x0, y0, w, h = box or (0, 0, W, H); im = im.crop((x0, y0, x0 + w, y0 + h)).resize((int(w * scale), int(h * scale)), Image.LANCZOS); d = ImageDraw.Draw(im)
    for q, col in curves:
        q = (np.asarray(q) - [x0, y0]) * scale
        d.line([tuple(p) for p in q], fill=col, width=1)
    im.save(out, quality=92)
