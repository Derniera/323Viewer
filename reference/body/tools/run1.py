import json, sys, numpy as np, time; from lib import *; from net import *; import pts, curves1 as c1
from curves1 import cr, A0, B0, C0, A1, B1, A2, B2, A3, B3, A4, B4, A5, B5
Zr0, Zr1 = cr(0, 1500, 380, 3.), cr(1, -360, 330, 3.); R0, R1 = cr(0, 880, 20, 2.4), cr(1, 100, 60, 2.)
S = {k: v for k, v in c1.C.items()}
def ob(L): return [(j, sd, snap(j, P, kind)) for sd, kind, (j, P) in L]
SIDE = dict(
 fd_gap=(7, [(-493, 560), (-400, 300), (-423, 69)], S['fd_gap'][2][:1] + [(1, 'light', A3((175, 500), (172, 560), (175, 620), (180, 680), (186, 710))), (-1, 'dark', B2((1165, 415), (1180, 450), (1192, 500), (1195, 560), (1190, 620), (1183, 670), (1172, 716)))]),
 b_gap=(8, [(-1615, 628), (-1560, 300), (-1600, 40)], S['b_gap'][2] + [(1, 'edge', Zr0((318, 175), (324, 215), (328, 260)))]),
 rq_gap=(10, [(-2499, 671), (-2420, 480), (-2230, 250), (-2257, 33)], S['rq_gap'][2] + [(1, 'light', Zr0((765, 12), (783, 80), (790, 150), (783, 215), (768, 275), (750, 325)))]),
 belt=(6, [(-900, 590), (-1600, 628), (-2499, 671)], S['belt'][2]), sill=(5, [(-420, 20), (-1300, 0), (-2257, 0)], S['sill'][2]),
 arch_f=(9, [(386, -19), (330, 200), (0, 330), (-330, 150), (-350, 0)], S['arch_f'][2]),
 arch_r=(9, [(-2257, 0), (-2300, 200), (-2600, 330), (-2920, 150), (-2960, 0)], S['arch_r'][2] + [(1, 'edge', Zr0((580, 785), (610, 730), (625, 680), (645, 610), (670, 540), (700, 470), (730, 410), (755, 365), (790, 325), (825, 303)))]),
 fbump=(6, [(420, 290), (254, 259)], [(1, 'dark', C0((166, 485), (200, 475), (290, 442), (350, 425), (408, 401))), (-1, 'dark', B1((845, 1121), (910, 1145), (1000, 1185), (1060, 1207)))]),
 rbump=(7, [(-2642, 273), (-2900, 290), (-3200, 320)], [(1, 'dark', A3((920, 950), (1000, 973), (1100, 1000), (1200, 1028), (1300, 1057))), (1, 'dark', B3((0, 960), (100, 985), (200, 1015), (333, 1046))), (-1, 'dark', B2((464, 958), (410, 983), (300, 1012), (200, 1041), (100, 1070), (0, 1103))), (-1, 'dark', A2((1385, 1057), (1300, 1080), (1205, 1103)))]))
FREE = dict(hood_gap=S['hood_gap'], hood_front=S['hood_front'], door_top=S['door_top'],
 roof_side=(dict(K=8), [(-1033, 523, 972), (-1400, 500, 1070), (-2000, 490, 1080), (-2373, 479, 1003)], [(1, 'dark', R0((1180, 466), (1202, 432), (1252, 385), (1312, 352), (1372, 334), (1440, 323))), (-1, 'dark', R1((688, 316), (670, 285), (643, 255), (603, 231), (555, 213), (500, 204))), (1, 'dark', A3((1003, 148), (960, 122), (900, 100), (840, 84), (790, 75))), (-1, 'dark', B2((400, 137), (430, 110), (480, 86), (540, 71), (600, 64)))]))
def build():
    N = Net(); cal = CAL
    for j in range(6): N.camera(j, cal['cams'][j], cal['f'], cal['k1'], grp='phone')
    bad = {'trim_tip': .25, 'bar_u': .4, 'bar_l': .4, 'bump_low': .4, 'fg_bot': .4, 'fd_bot': 0, 'rd_bot': 0, 'sill_r': .3, 'trunk_fc': .4, 'trunk_kink': .4, 'ws_top': .5, 'hood_rc': .5, 'lamp_split_bot': .6}
    for n, L in pts.P.items():
        w0 = bad.get(n, 1.)
        if not w0: continue
        N.point(n, cal['X'].get(n, (-1600, 550, 1010)), [(sd, j, u, v, w * w0) for sd, j, u, v, w in L], cen=all(q[0] == 0 for q in L), fix={'hub_f': {0: (0, 5), 2: (0, 5)}, 'hub_r': {0: (-2605, 5), 2: (0, 5)}}.get(n))
    for n, (o, init, L) in FREE.items(): N.curve(n, o['K'], init, ob(L), cen=o.get('cen', False))
    gz = np.linspace(-80, 700, 8); N.surface('side', -3350, 420, 16, -80, 700, 8, np.tile(np.interp(gz, [-80, 100, 300, 500, 700], [795, 830, 840, 815, 690]), (16, 1)))
    for n, (K, init, L) in SIDE.items(): N.curve(n, K, init, ob(L), on='side')
    return N
TIE = dict(repeater=1, handle_f=.6, handle_r=.6, sail_low=.6, fen_seam_out=.6, bump_arch=.5, tail_seam_b=.3, sill_r=.3, corner_tip=.3)
if __name__ == '__main__':
    N = build(); st = N.solve(30, cams=False)
    for k in range(3): N.pri = [('t', 'side', N.pt[n]['X'][0], N.pt[n]['X'][2], N.pt[n]['X'][1], w * .3) for n, w in TIE.items()]; st = N.solve(16 if k < 2 else 24, lam=1e-3, rob=(6, 3), cams=k > 0)
    for n in N.cu: X = N.xyz(n); print(f'{n:10s}', ' '.join(f'{j}{"L" if sd > 0 else "R"}:{e:.1f}' for j, sd, e in st[n]), np.round(X[0]).astype(int).tolist(), np.round(X[len(X) // 2]).astype(int).tolist(), np.round(X[-1]).astype(int).tolist())
    print('points:', ' '.join(f'{n}:{max(e for *_, e in st[n]):.0f}' for n in N.pt)); xs = np.arange(-3200, 401, 400.); print('z\\x  ', *[f'{x:6.0f}' for x in xs])
    for z in (650, 550, 450, 350, 250, 150, 50, -30): print(f'{z:5d} ', *[f'{v:6.0f}' for v in N.surf('side', xs, np.full(len(xs), float(z)))])
    for j in N.cam: c = N.cam[j]; Rm = Ro.from_rotvec(c['c'][:3]).as_matrix(); print('cam', j, np.round(-Rm.T @ c['c'][3:] * 1000).astype(int).tolist())
    import pickle; pickle.dump(N, open(D + '/net.pkl', 'wb'))
