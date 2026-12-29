import sys, pickle, json, numpy as np; from embreex import rtcore_scene as rs; from embreex.mesh_construction import TriangleMesh; from PIL import Image
from fitc import NP, Ro
def vnorm(X, F):
    n = np.cross(X[F[:, 1]] - X[F[:, 0]], X[F[:, 2]] - X[F[:, 0]]); N = np.zeros_like(X); l = np.linalg.norm(n, axis=1, keepdims=True)
    for k in range(3): u, v = X[F[:, (k + 1) % 3]] - X[F[:, k]], X[F[:, (k + 2) % 3]] - X[F[:, k]]; a = np.arccos(np.clip((u * v).sum(1) / np.maximum(np.linalg.norm(u, axis=1) * np.linalg.norm(v, axis=1), 1e-9), -1, 1)); np.add.at(N, F[:, k], n / np.maximum(l, 1e-9) * a[:, None])
    return N / np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-9)
def full(X, F, ctr=None):
    n = len(X); M = X * [1, -1, 1]; return np.vstack([X, M]), np.vstack([F, F[:, ::-1] + n])
class Scene:
    def __init__(s, X, F, N=None, col=None): s.X, s.F = X, F; s.N = vnorm(X, F) if N is None else N; s.sc = rs.EmbreeScene(); TriangleMesh(s.sc, X[F].astype(np.float32)); s.col = col
    def trace(s, O, D): q = s.sc.run(O.astype(np.float32), D.astype(np.float32), output=1); return q
def cam_rays(j, step=2, box=None):
    c = NP.cam[j]; R = Ro.from_rotvec(c['c'][:3]).as_matrix(); C = -R.T @ c['c'][3:] * 1000; x0, y0, w, h = box or (0, 0, 1920, 1440); u, v = np.meshgrid(np.arange(x0, x0 + w, step) + .5, np.arange(y0, y0 + h, step) + .5); x, y = (u - c['cx']) / c['f'], (v - c['cy']) / c['f']; r = 1 + c['k1'] * (x * x + y * y); D = np.stack([x / r, y / r, np.ones_like(x)], -1).reshape(-1, 3) @ R; D /= np.linalg.norm(D, axis=1)[:, None]; return np.tile(C, (len(D), 1)), D, u.shape
def orbit(az, el, dist, t, fov=22, size=(900, 560)):
    a, e = np.radians(az), np.radians(el); d = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)]); t = np.asarray(t, float); C = t + d * dist; r = np.cross([0, 0, 1], d); r /= np.linalg.norm(r); u = np.cross(d, r); W, H = size; k = np.tan(np.radians(fov / 2)) / (W / 2); x, y = np.meshgrid(np.arange(W) - W / 2 + .5, H / 2 - np.arange(H) - .5); D = -d + (x * k)[..., None] * r + (y * k)[..., None] * u; D = D.reshape(-1, 3); D /= np.linalg.norm(D, axis=1)[:, None]; return np.tile(C, (len(D), 1)), D, (H, W)
def env(r, zebra):
    if zebra: return np.where(np.sin(np.arctan2(r[:, 2], np.hypot(r[:, 0], r[:, 1])) * 26) > 0, 1., .12)
    z = r[:, 2]; s = np.clip((z + .02) / .06, 0, 1); sky = .55 + .45 * np.clip(z, 0, 1) ** .5; g = .16 + .1 * np.clip(-z, 0, 1); v = g * (1 - s) + sky * s; sun = np.array([.5, .55, .67]); sun = sun / np.linalg.norm(sun); return v + 1.6 * np.clip((r @ sun - .93) / .05, 0, 1)
def shade(S, O, D, shape, zebra=False, base=(.30, .36, .42), bg=None):
    q = S.trace(O, D); hit = q['primID'] >= 0; im = np.ones((len(O), 3)) * .82 if bg is None else bg.copy(); f = S.F[q['primID'][hit]]; u, v = q['u'][hit][:, None], q['v'][hit][:, None]; n = S.N[f[:, 0]] * (1 - u - v) + S.N[f[:, 1]] * u + S.N[f[:, 2]] * v; n /= np.linalg.norm(n, axis=1)[:, None]; d = D[hit]; back = (n * d).sum(1) > 0; n[back] *= -1; c = np.clip(-(n * d).sum(1), 0, 1); r = d + 2 * c[:, None] * n; fr = .045 + .955 * (1 - c) ** 5; L = np.array([.35, .4, .85]); L /= np.linalg.norm(L); dif = .42 + .58 * np.clip(n @ L, 0, 1); b = np.asarray(base) if S.col is None else S.col[q['primID'][hit]]
    if zebra: im[hit] = np.repeat(env(r, True)[:, None], 3, 1)
    else: im[hit] = b * dif[:, None] + (fr * 1.0 + .10)[:, None] * env(r, False)[:, None]
    im[hit] = np.where(back[:, None], [.75, .3, .25], im[hit]); return np.clip(im, 0, 1).reshape(*shape, 3), hit.reshape(shape), q
def save(ims, out, cols=2):
    h = max(i.shape[0] for i in ims); w = max(i.shape[1] for i in ims); P = [np.pad(i, ((0, h - i.shape[0]), (0, w - i.shape[1]), (0, 0)), constant_values=1.) for i in ims]
    while len(P) % cols: P.append(np.ones((h, w, 3)))
    A = np.vstack([np.hstack(P[i:i + cols]) for i in range(0, len(P), cols)]); Image.fromarray((A ** (1 / 1.5) * 255).astype(np.uint8)).save(out, quality=90)
if __name__ == '__main__':
    d = pickle.load(open(sys.argv[2] if len(sys.argv) > 2 else 'skin.pkl', 'rb')); X, F = full(d['X'], d['F']); S = Scene(X, F); T = (-1350, 0, 330); Z = len(sys.argv) > 3 and sys.argv[3] == 'zebra'
    V = [(35, 14, 9000), (90, 6, 9500), (150, 14, 9000), (0, 10, 8000), (180, 10, 8000), (40, 50, 9500)]; save([shade(S, *orbit(a, e, r, T, 30, (900, 520)), zebra=Z)[0] for a, e, r in V], sys.argv[1], 2)
