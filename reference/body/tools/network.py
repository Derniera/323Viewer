# assemble the measured curves into one connected line network (half body, y >= 0, photo ride height)
import json, numpy as np; from scipy.interpolate import splprep, splev
C = {k: np.array(v) for k, v in json.load(open('curves.json')).items() if k != 'side_c'}
A = lambda *p: np.array(p, float)
def rs(P, h=10., s=0):  # arc length resample
    P = np.asarray(P, float); d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]; k = np.r_[True, np.diff(d) > 1e-6]; P, d = P[k], d[k]; n = max(3, int(round(d[-1] / h)) + 1); u = np.linspace(0, d[-1], n)
    if len(P) > 3:
        t, _ = splprep(P.T, u=d, s=s * len(P), k=3); R = np.stack(splev(u, t), 1); R[0], R[-1] = P[0], P[-1]; return R
    return np.stack([np.interp(u, d, P[:, i]) for i in range(3)], 1)
def near(P, q): return int(np.linalg.norm(P - q, axis=1).argmin())
def cut(n, a=None, b=None, blend=120., h=10., s=0, pre=(), post=()):
    """piece of curve n between the points nearest a and b, its ends pulled exactly onto a and b"""
    P = C[n] if isinstance(n, str) else np.asarray(n, float); P = rs(P, 5.); i = near(P, a) if a is not None else 0; j = near(P, b) if b is not None else len(P) - 1
    Q = P[i:j + 1] if i <= j else P[j:i + 1][::-1]; Q = Q.copy(); d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))]; f = lambda x: np.where(x < blend, .5 + .5 * np.cos(np.pi * np.minimum(x / blend, 1)), 0)
    if a is not None: Q += f(d)[:, None] * (np.asarray(a) - Q[0])
    if b is not None: Q += f(d[-1] - d)[:, None] * (np.asarray(b) - Q[-1])
    if len(pre): Q = np.vstack([np.asarray(pre, float), Q])
    if len(post): Q = np.vstack([Q, np.asarray(post, float)])
    return rs(Q, h, s)
def spl(*p, h=10.): return rs(np.array(p, float), h)
# level lower edge of the front bumper: depth along the sight lines of the front photo is chosen so that the edge stays level
from rays import NP as _NP, Ro as _Ro
_c = _NP.cam[4]; _R = _Ro.from_rotvec(_c['c'][:3]).as_matrix(); _C4 = -_R.T @ _c['c'][3:] * 1000
def level(P, z):
    P = np.array(P, float); t = (z - _C4[2]) / (P[:, 2] - _C4[2]); Q = _C4 + (P - _C4) * t[:, None]; w = np.clip((640 - P[:, 1]) / 120, 0, 1)[:, None]; return P * (1 - w) + Q * w
C['bump_bot'] = level(C['bump_bot'], -71.); BB0_ = level([[769, 0, -56]], -71.)[0]
# ---- junctions
J1, J2, J3, J4, J5 = A(530, 696, 386), A(-384, 700, 603), A(-1046, 531, 982), A(-2360, 492, 1009), A(-2912, 616, 702)
J6, J7, J8 = A(-3432, 584, 605), A(-3453, 498, 390), A(-3461, 485, 358); SAIL, TIP = A(-493, 762, 560), A(-2527, 727, 680)
BT0, HF0, CW0, WT0, RT0, RB0, PT0, TL0, RBB0, BB0 = A(736, 0, 241), A(703, 0, 366), A(-189, 0, 604), A(-1001, 0, 1000), A(-2322, 0, 1034), A(-3015, 0, 712), A(-3482, 0, 598), A(-3500, 0, 328), A(-3512, 0, 36), BB0_*[1,0,1]
AFa, AFb, ARa, ARb = A(385, 811, -38), A(-352, 800, -48), A(-2252, 789, -46), A(-3004, 742, -34); SLa, SLb = A(-340, 806, -8), A(-2261, 795, 6)
N = {}
def add(n, P, gap=1, crease=0., w=1.): N[n] = dict(p=np.round(np.asarray(P), 2).tolist(), gap=gap, crease=crease, w=w)
add('hood_front', cut('hood_front', HF0, J1)); add('hood_gap', cut('hood_gap', J1, J2)); add('cowl', cut('cowl', CW0, J2), crease=1)
add('ws_side', cut('ws_side', A(-467, 702, 638), A(-1003, 570, 963), pre=[J2, A(-405, 707, 611), A(-432, 706, 622)], post=[A(-1032, 551, 977), J3]), crease=.5)
add('ws_top', cut('ws_top', WT0, J3), crease=.3); add('roof_side', cut(np.vstack([[J3], C['roof_side'][(C['roof_side'][:, 0] < -1110) & (C['roof_side'][:, 0] > -2300)], [J4]]), J3, J4, s=1.5))
add('rg_top', cut(C['rg_top'][C['rg_top'][:, 1] < 480], RT0, None, post=[J4]), crease=.3); add('rg_side', cut('rg_side', J4, A(-2872, 632, 709), post=[A(-2896, 627, 703), J5]), crease=.5); add('rg_bot', cut('rg_bot', RB0, J5), crease=1)
add('tg_side', cut('tg_side', J5, J6, pre=[])); TL = C['tg_lamp']; add('tg_lamp', cut(TL, J6, J7)); add('tg_low', cut(np.vstack([TL[(TL[:, 1] > 250) & (TL[:, 2] < 385)], [A(-3490, 160, 327), TL0]]), J7, TL0))
to = C['tail_out']; t0 = near(to, J6); to = np.roll(to, -t0, 0); tip = near(to, A(-3240, 724, 432)); low = near(to, J7); add('tail_out', cut(to[:low + 1] if tip < low else np.vstack([to[low:], to[:1]])[::-1], J6, J7))
add('rbump_top', cut('rbump_top', J8, A(-2652, 833, 353 - 78) if False else A(-2700, 812, 300), blend=250., post=[]), crease=.6)
add('tail_seam', spl(A(-3270, 697, 372), A(-3267, 694, 348), A(-3266, 692, 326)), w=0)
add('panel_top', cut('panel_top', PT0, J6), crease=.0); add('panel_bot', cut('panel_bot', A(-3481, 217, 390), J7))
add('door_top', cut('door_top', A(-478, 763, 605), A(-2520, 714, 684), pre=[SAIL, A(-487, 764, 582)], post=[TIP], s=.4), crease=.25); add('belt', cut(np.vstack([[SAIL, A(-600, 768, 567), A(-740, 772, 575)], C['belt'][(C['belt'][:, 0] > -2500)]]), SAIL, TIP, s=.3), crease=1)
add('fen_seam', spl(A(-461, 703, 645), A(-459, 727, 645), A(-463, 750, 633), A(-474, 765, 610)), w=0); 
add('fd_gap', cut('fd_gap', SAIL, A(-441, 829, 88), post=[A(-440, 812, 30), A(-444, 797, -5)])); add('b_gap', cut('b_gap', A(-1573, 777, 614), A(-1523, 800, 20), post=[A(-1521, 793, 2)])); add('rq_gap', cut(C['rq_gap'][C['rq_gap'][:, 2] < 560], None, A(-2225, 801, 20), pre=[TIP, A(-2538, 760, 618)], post=[A(-2229, 796, 5)]))
add('sill', cut('sill', SLa, SLb, blend=200)); add('sill_bot', spl(AFb, A(-700, 780, -56), A(-1300, 779, -52), A(-1900, 784, -48), ARa))
add('arch_f', cut('arch_f', AFa, A(-288, 841, 90), post=[A(-312, 833, 40), SLa, AFb])); add('arch_r', cut('arch_r', SLb, A(-2875, 779, 125), pre=[ARa], post=[A(-2926, 762, 48), ARb]))
add('bump_top', cut('bump_top', BT0, A(268, 838, 268)), crease=.6); add('bump_bot', cut('bump_bot', BB0, AFa)); add('rbump_bot', cut(C['rbump_bot'][C['rbump_bot'][:, 0] < -3330], RBB0, None, post=[A(-3290, 722, 14), A(-3180, 737, -4), A(-3090, 742, -20), ARb], s=2))
lo = C['lamp_out']; l0 = near(lo, J1); lo = np.roll(lo, -l0, 0); k = near(lo, A(664, 404, 367)); b = near(lo, A(606, 678, 276)); LT = A(661, 404, 375)
add('lamp_low', cut(lo[:k + 1] if b < k else np.vstack([lo[k:], lo[:1]])[::-1], J1, LT)); add('lamp_split', cut('lamp_split', J1, A(603, 678, 268)))
add('indicator', rs(np.vstack([C['indicator'], C['indicator'][:1]]))); add('fog', rs(np.vstack([C['fog'], C['fog'][:1]]))); add('lgr_side', cut('lgr_side', None, None), w=1); add('grille_low', cut('grille_low', None, None), w=0)
for n in ('rev_lens', 'fuel_door'): add(n, rs(np.vstack([C[n], C[n][:1]])), w=0)
# soft shape lines without a visible edge
add('hood_crease', cut('hood_crease', A(-190, 547, 600), None), gap=0, crease=.55, w=.8)
add('lip', spl(A(-3436, 0, 686), A(-3432, 250, 684), A(-3420, 430, 677), A(-3399, 602, 660)), gap=0, w=.3)
add('rb_face', spl(A(-3536, 0, 212), A(-3531, 200, 212), A(-3516, 390, 210), A(-3482, 555, 208)), gap=0, w=.4)
add('rb_low', spl(A(-3530, 0, 135), A(-3524, 200, 134), A(-3506, 400, 132), A(-3471, 560, 133), A(-3424, 682, 138), A(-3350, 757, 142), A(-3250, 781, 132), A(-3150, 780, 112)), gap=0, crease=.85, w=.5)
add('fb_face', spl(A(802, 0, 185), A(797, 150, 185), A(785, 290, 186)), gap=0, w=.3)
f1 = spl(A(772, 300, 116), A(757, 370, 118), A(733, 462, 121), A(690, 568, 119), A(652, 660, 121), A(603, 737, 123), A(540, 784, 124), A(460, 814, 124), A(368, 832, 121)); t = np.gradient(f1, axis=0)[:, :2]; t /= np.linalg.norm(t, axis=1)[:, None]; k = np.interp(np.linspace(0, 1, len(f1)), [0, .12, .62, 1], [.35, 1, .85, .3])
f2 = f1.copy(); f2[:, :2] -= np.c_[t[:, 1], -t[:, 0]] * (19 * k)[:, None]; f2[:, 2] -= 24; add('fb_step', f1, gap=0, crease=.85, w=.6); add('fb_step2', f2, gap=0, crease=.5, w=.5)
json.dump(N, open('network.json', 'w'))
if __name__ == '__main__':
    for n, v in N.items(): P = np.array(v['p']); L = np.linalg.norm(np.diff(P, axis=0), axis=1); T = np.diff(P, axis=0) / L[:, None]; k = np.degrees(np.arccos(np.clip((T[1:] * T[:-1]).sum(1), -1, 1))); print(f'{n:11s} n{len(P):4d} len {L.sum():6.0f}  max bend/10mm {k.max():5.1f} at {np.round(P[k.argmax() + 1]).astype(int).tolist()}  {np.round(P[0]).astype(int).tolist()} -> {np.round(P[-1]).astype(int).tolist()}')
