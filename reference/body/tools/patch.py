# low-order guide surfaces for the big panels: height = f(u, v) over a coordinate plane, fitted to the measured lines (and outline points)
import numpy as np; from scipy.interpolate import BSpline
def B(v, a, b, m):
    k = min(3, m - 1); t = np.r_[[0.] * k, np.linspace(0, 1, m - k + 1), [1.] * k]; return BSpline.design_matrix(np.clip((v - a) / (b - a), 0, 1 - 1e-9), t, k).toarray()
# name: (height axis, u axis, v axis, nu, nv, border lines (closed loop, walked in order), extra lines, even in v)
PATCH = dict(
    door=(1, 0, 2, 4, 5, ('fd_gap', 'sill', '-rq_gap', '-belt'), ('b_gap',), 0),
    glass=(1, 0, 2, 5, 4, ('belt', '-door_top'), (), 0),
    hood_c=(2, 0, 1, 5, 3, ('hood_front:crease', '-hood_crease', '-cowl:crease', 'ctr'), (), 1),
    hood_s=(2, 0, 1, 5, 4, ('hood_crease', '-hood_front:out', 'hood_gap', '-cowl:out'), (), 0),
    screen=(0, 2, 1, 4, 4, ('cowl', 'ws_side', '-ws_top', 'ctr'), (), 1),
    roof=(2, 0, 1, 5, 4, ('ws_top', 'roof_side', '-rg_top', 'ctr'), (), 1),
    rear=(0, 2, 1, 4, 4, ('rg_top', 'rg_side', '-rg_bot', 'ctr'), (), 1),
    boot=(2, 0, 1, 5, 4, ('rg_bot', 'tg_side:lip', '-lip', 'ctr'), (), 1))
def piece(L, n):
    r = n.startswith('-'); n = n.lstrip('-'); n, _, c = n.partition(':'); p = L[n]['p']
    if c == 'crease': y = L['hood_crease']['p']; e = y[np.abs(y[:, 0] - p[:, 0].mean()).argmin()] if n == 'hood_front' else y[0]; p = p[p[:, 1] <= e[1]] if p[0, 1] < p[-1, 1] else p[p[:, 1] <= e[1]]
    if c == 'out': y = L['hood_crease']['p']; e = y[-1] if n == 'hood_front' else y[0]; p = p[p[:, 1] >= e[1]]
    if c == 'lip': e = L['lip']['p'][-1]; p = p[p[:, 0] > e[0]]
    return p[::-1] if r else p
class Patch:
    def __init__(s, L, plane, name):
        s.name = name; s.a, s.u, s.v, s.nu, s.nv, b, ex, s.even = PATCH[name]; s.P = [piece(L, n) for n in b if n != 'ctr']; s.loop = plane(np.vstack(s.P)); s.L = np.vstack(s.P + [L[n]['p'] for n in ex]); q = s.L
        s.ru = q[:, s.u].min() - 30, q[:, s.u].max() + 30; s.rv = (0., 1.02 * q[:, s.v].max() ** 2) if s.even else (q[:, s.v].min() - 30, q[:, s.v].max() + 30)
    def A(s, X): v = X[:, s.v] ** 2 if s.even else X[:, s.v]; return np.einsum('ij,ik->ijk', B(X[:, s.u], *s.ru, s.nu), B(v, *s.rv, s.nv)).reshape(len(X), -1)
    def fit(s, T=None, wt=.5, reg=.15):
        M, y = s.A(s.L), s.L[:, s.a]
        if T is not None and len(T): M = np.vstack([M, s.A(T) * wt]); y = np.r_[y, T[:, s.a] * wt]
        R = [np.kron(np.diff(np.eye(s.nu), 2 if s.nu < 4 else 3, axis=0), np.eye(s.nv)) * reg, np.kron(np.diff(np.eye(s.nu), 2, axis=0), np.eye(s.nv)) * reg * .3]
        if s.nv > 2: R.append(np.kron(np.eye(s.nu), np.diff(np.eye(s.nv), 2 if s.nv < 4 else 3, axis=0)) * reg)
        R = np.vstack(R); s.c = np.linalg.lstsq(np.vstack([M, R]), np.r_[y, np.zeros(len(R))], rcond=None)[0]; e = s.A(s.L) @ s.c - s.L[:, s.a]; return float(np.sqrt((e ** 2).mean())), float(np.abs(e).max())
    def target(s, X): T = X.copy(); T[:, s.a] = s.A(X) @ s.c; return T
