# low-order fairing of the measured lines; shared corners are averaged first
import json, numpy as np; from scipy.interpolate import BSpline
N = json.load(open('network.json')); P = {n: np.array(v['p'], float) for n, v in N.items()}
M = dict(hood_front=5, hood_gap=5, cowl=5, ws_side=6, ws_top=4, roof_side=5, rg_top=5, rg_side=6, rg_bot=4, tg_side=6, tg_lamp=4, tg_low=6, tail_out=[.1, .2, .32, .4, .46, .52, .6, .7, .82, .92], rbump_top=7, panel_top=5, panel_bot=4, belt=5, fd_gap=6, b_gap=5, rq_gap=8,
    door_top=[.018, .035, .055, .1, .2, .35, .5, .65, .78, .86, .91, .945, .975], sill=5, sill_bot=5, arch_f=11, arch_r=11, bump_top=8, bump_bot=9, rbump_bot=11, lamp_low=[.15, .3, .38, .46, .54, .62, .75, .88], lamp_split=4, indicator=0, fog=0, lgr_side=7, grille_low=7, rev_lens=0, fuel_door=0, lip=4, hood_crease=5, rb_face=4, rb_low=8, fb_face=4, fb_step=7, fb_step2=7)
def fit(p, m, pin=None, reg=1e-4, h=8.):
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]; u = d / d[-1]; k = 3; inner = np.linspace(0, 1, m - k + 1)[1:-1] if np.isscalar(m) else np.array(m); t = np.r_[np.zeros(4), inner, np.ones(4)]; nb = len(t) - 4; B = BSpline.design_matrix(np.clip(u, 0, 1 - 1e-12), t, k).toarray(); D = np.diff(np.eye(nb), 3, axis=0) if nb > 3 else np.zeros((0, nb)); q = p.copy(); w = np.ones(len(p))
    if pin is not None:
        for e, z in ((0, pin[0]), (-1, pin[1])):
            if z is not None: q[e] = z; w[e] = 1e3
    c = np.linalg.lstsq(np.vstack([B * w[:, None], np.sqrt(reg * len(p)) * D]), np.vstack([q * w[:, None], np.zeros((len(D), 3))]), rcond=None)[0]; s = np.linspace(0, 1, max(8, int(d[-1] / h))); R = BSpline.design_matrix(np.clip(s, 0, 1 - 1e-12), t, k).toarray() @ c; return R, np.linalg.norm(B @ c - p, axis=1)
R0 = {n: fit(P[n], m)[0] if m else P[n] for n, m in M.items()}
# corners: every line end that lies near another line's end is one physical point
ends = [(n, e) for n, m in M.items() if m for e in (0, -1)]; Z = np.array([P[n][e] for n, e in ends]); grp = []; used = np.zeros(len(ends), bool)
for i in range(len(ends)):
    if used[i]: continue
    g = np.where(np.linalg.norm(Z - Z[i], axis=1) < 4)[0]; used[g] = True; grp.append(g)
pin = {}
for g in grp:
    w = np.array([len(P[ends[i][0]]) ** .5 for i in g]); q = (np.array([R0[ends[i][0]][ends[i][1]] for i in g]) * w[:, None]).sum(0) / w.sum(); q0 = Z[g].mean(0); q = .5 * q + .5 * q0
    if abs(q0[1]) < 1e-6: q[1] = 0
    for i in g: pin[ends[i]] = q
    if len(g) > 1: print([ends[i][0] for i in g], 'moved', np.round(q - q0, 1).tolist())
O = {}
for n, m in M.items():
    if not m: O[n] = P[n]; continue
    r, e = fit(P[n], m, (pin[(n, 0)], pin[(n, -1)])); O[n] = r; print(f'{n:11s} rms {np.sqrt((e**2).mean()):4.1f} max {e.max():4.1f}')
W = dict(indicator=.05, fog=.05, lgr_side=.2, lamp_split=.05, lamp_low=.3, panel_top=.7, panel_bot=.2, tail_out=.3, lip=.3, tg_low=.6, rev_lens=0, fuel_door=0, grille_low=0)
for n in N: N[n]['w'] = W.get(n, N[n]['w'])
J = {n: dict(N[n], p=np.round(O[n], 2).tolist()) for n in O}
for n in ('hood_front', 'cowl', 'ws_top', 'rg_top', 'rg_bot', 'panel_top', 'tg_low', 'bump_top', 'bump_bot', 'rbump_bot', 'rb_face', 'rb_low', 'lip', 'fb_face'):  # square to the centre line
    q = np.array(J[n]['p']); e = 0 if abs(q[0, 1]) < abs(q[-1, 1]) else -1; q = q if e == 0 else q[::-1]
    if abs(q[0, 1]) < 1: y = q[:, 1]; m = y < 160; x0, z0 = q[m][:, 0].mean(), q[m][:, 2].mean(); A = np.c_[np.ones(m.sum()), y[m] ** 2]; cx, cz = np.linalg.lstsq(A, q[m][:, 0], rcond=None)[0], np.linalg.lstsq(A, q[m][:, 2], rcond=None)[0]; f = np.clip((160 - y[m]) / 100, 0, 1)[:, None]; q[m] = q[m] * (1 - f) + f * np.c_[A @ cx, y[m], A @ cz]
    J[n]['p'] = np.round(q if e == 0 else q[::-1], 2).tolist()
json.dump(J, open('network_f.json', 'w'))
