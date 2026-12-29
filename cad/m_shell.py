"""Outer body of the 323 S (BA sedan), cut from the skin measured on photographs (shellgeo.py, reference/body).
Vehicle frame.  Gaps from the body section of the manual (bonnet 3.5, boot lid 4.0, doors 4.0-4.2, fuel lid 3.0)."""
from shellgeo import *
from shapely.geometry import Polygon, LineString, box as sbox
from shapely.ops import split as ssplit, unary_union
import layout as LY
FRO, DOO, SID, REA, GLA, LAM, TRI, STR = ['Outer body/' + x for x in ('Front end', 'Doors', 'Roof and sides', 'Rear end', 'Glass', 'Lamps', 'Trim and mirrors', 'Bumper beams and liners')]
SHAPE = 'Shape measured from six photographs of the same body, about ±3 mm on panel lines and ±8 mm on free surfaces.'
P_ = dict(src='P', note=SHAPE)


class Flat:
    """best plane through a patch of the skin for 2D outline work; lift() drops the result back onto the skin"""
    def __init__(s, P):
        P = np.asarray(P, float); s.c = P.mean(0); n = np.linalg.svd(P - s.c)[2][2]; m = skin().nor(s.c[None])[0]; s.n = n if n @ m > 0 else -n; u = np.cross([0, 0, 1], s.n); s.u = unit(u); s.v = np.cross(s.n, s.u)
    def d(s, P): P = np.asarray(P, float) - s.c; return np.c_[P @ s.u, P @ s.v]
    def poly(s, P): g = Polygon(s.d(P)); return g if g.is_valid else big(g.buffer(0))
    def lift(s, q, h=5.):
        q = np.asarray(q.exterior.coords)[:-1] if hasattr(q, 'exterior') else np.asarray(q, float); q = resample(np.vstack([q, q[:1]]), h)[:-1] if len(q) > 2 else q
        O = s.c + q[:, :1] * s.u + q[:, 1:] * s.v; X, _ = skin().cast(O + s.n * 400, -s.n); b = np.isnan(X[:, 0]); X[b] = skin().on(O[b]) if b.any() else X[b]; return X


def big(g): return max(g.geoms, key=lambda x: x.area) if hasattr(g, 'geoms') else g
def rnd(g, r): return big(g.buffer(-r).buffer(2 * r).buffer(-r))


def lines():
    """panel border loops of the left half"""
    K = skin(); L = K.L; q = {}
    J = dict(J1=L['hood_gap'][0] if L['hood_gap'][0][0] > 0 else L['hood_gap'][-1], J2=L['hood_gap'][-1] if L['hood_gap'][0][0] > 0 else L['hood_gap'][0]); J6, J7 = [e for e in (L['tg_lamp'][0], L['tg_lamp'][-1])]; J.update(J6=J6 if J6[2] > J7[2] else J7, J7=J7 if J6[2] > J7[2] else J6)
    dt = L['door_top']; SAIL, TIP = dt[0], dt[-1]; fs = L['fen_seam']; bt = L['bump_top']; af = L['arch_f']; sb = L['sill_bot']; fdb = L['fd_gap'][-1]; low = K.on(np.array([[fdb[0] + 1, fdb[1], sb[:, 2].mean()]]))[0]
    q['hood'] = chain(L['hood_front'], L['hood_gap'], L['cowl'])
    a_, b_ = L['seam_a'], L['seam_b']; ll = L['lamp_low']; ll = ll if np.linalg.norm(ll[0] - J['J1']) < 20 else ll[::-1]
    be = bt[-1] if abs(bt[0][1]) < 5 else bt[0]
    q['fender'] = chain(L['hood_gap'], part_of(L['ws_side'], J['J2'], fs[0]), fs, part_of(dt, fs[-1], SAIL), L['fd_gap'], [fdb, low], part_of(sb, low, af[-1]), part_of(af, af[-1], be), part_of(bt, be, b_[-1]), b_[::-1], part_of(ll, b_[0], ll[0]))
    q['mould'] = chain(part_of(ll, a_[0], b_[0]), b_, part_of(bt, b_[-1], a_[-1]), a_[::-1])
    c0 = 0 if abs(bt[0][1]) < 5 else -1; gl = L['grille_low']; gl = gl if abs(gl[0][1]) < 5 else gl[::-1]; hf = L['hood_front']; hf = hf if abs(hf[0][1]) < 5 else hf[::-1]
    q['gpanel'] = chain(gl, part_of(hf, gl[-1], ll[-1]), part_of(ll, ll[-1], a_[0]), a_, part_of(bt, a_[-1], bt[c0]))
    q['gopen'] = (gl, part_of(hf, hf[0], gl[-1])); q['bump_f'] = chain(bt, part_of(af, be, L['bump_bot'][-1] if abs(L['bump_bot'][0][1]) < 5 else L['bump_bot'][0]), L['bump_bot'])
    q['low'] = chain(L['low_top'][::-1], L['low_side'], L['low_bot'])
    sp = L['lamp_split']; sp = sp if np.linalg.norm(sp[0] - J['J1']) < np.linalg.norm(sp[-1] - J['J1']) else sp[::-1]
    q['lamp'] = chain(part_of(hf, J['J1'], ll[-1]), part_of(ll, ll[-1], sp[-1]), sp[::-1]); q['corner'] = chain(sp, part_of(ll, sp[-1], ll[0]))
    # doors
    bg, bl = L['b_gap'], L['belt']; bg = bg if bg[0][2] > bg[-1][2] else bg[::-1]; rq = L['rq_gap']; rq = rq if rq[0][2] > rq[-1][2] else rq[::-1]; bu = L['b_up']; bu = bu if bu[0][2] < bu[-1][2] else bu[::-1]; bu = np.vstack([bg[:1], bu[(bu[:, 2] > 690) & (bu[:, 2] < 1062)]]); tp = dt[np.linalg.norm(dt - (bu[-1] + unit(bu[-1] - bu[-5]) * 12), axis=1).argmin()]; bu = np.vstack([bu, tp])
    q['bu'] = bu; q['d1'] = chain(L['fd_gap'], part_of(bl, bl[0], bg[0]), bg, part_of(L['sill'], bg[-1], fdb)); q['d2'] = chain(bg, part_of(bl, bg[0], bl[-1]), rq, part_of(L['sill'], rq[-1], bg[-1]))
    q['f1'] = chain(part_of(dt, SAIL, tp), bu[::-1], part_of(bl, bg[0], bl[0])); q['f2'] = chain(part_of(dt, tp, TIP), part_of(bl, bl[-1], bg[0]), bu)
    # side frame
    ar = L['arch_r']; rb = L['rbump_top']; rb = rb if rb[0][0] < rb[-1][0] else rb[::-1]
    q['side'] = chain(fs[::-1], part_of(L['ws_side'], fs[0], L['ws_side'][-1] if L['ws_side'][-1][2] > L['ws_side'][0][2] else L['ws_side'][0]), L['roof_side'], L['rg_side'], L['tg_side'], L['tail_out'], rb, part_of(ar, rb[-1], ar[0]), part_of(sb, ar[0], low), [low, fdb], part_of(L['sill'], fdb, rq[-1]), rq[::-1], part_of(dt, TIP, fs[-1]))
    q['roof'] = chain(L['ws_top'], L['roof_side'], L['rg_top']); q['boot'] = chain(L['rg_bot'], L['tg_side'], L['tg_lamp'], L['tg_low']); tl = L['tg_low']; te = tl[-1] if abs(tl[-1][1]) < 5 else tl[0]
    q['bump_r'] = chain(part_of(tl, te, rb[0]), rb, part_of(ar, rb[-1], ar[-1]), L['rbump_bot']); q['tail'] = chain(L['tail_out'], L['tg_lamp']); return q, J


def doors(q):
    L = skin().L; W = {}
    sail_t = np.array([-700., 692., 781.])
    for n, k in (('f1', 1), ('f2', 2)):
        F = Flat(q[n]); g = F.poly(q[n]); bl = F.d(L['belt']); lo = Polygon(np.vstack([bl, (bl - [0, 17])[::-1]])); g2 = big(unary_union([g, lo.buffer(.5) & sbox(g.bounds[0], g.bounds[1] - 40, g.bounds[2], g.bounds[3])]))
        w = g2.buffer(-32)
        if k == 1: a = F.d(np.array([sail_t, [-684., 772., 612.]])); m = a[0] - a[1]; m = m / np.hypot(*m); nx = np.array([m[1], -m[0]]); front = 1 if (F.d(np.array([[-500., 766., 608.]]))[0] - a[1]) @ nx > 0 else -1; A2 = np.array([a[1] - m * 200, a[0] + m * 200, a[0] + m * 200 + nx * front * 900, a[1] - m * 200 + nx * front * 900]); cut = Polygon(A2); w = big(w - cut); sail = big(g.buffer(-1.5) & cut)
        else: sail = None
        w = rnd(big(w), 13); W[k] = (F, g, w, sail)
    return W


def build():
    K = skin(); L = K.L; q, J = lines(); BP = 'body_paint'
    # ---------------------------------------------------------------- front end
    rib = lambda *p: K.up(np.array(p, float))[0]
    inner = panel(q['hood'], gap=17., hem=9., off=-10., r=26., half=True, h=20., holes=[(rib((560, 0), (545, 150), (250, 95), (232, 0)), 5., 24.), (rib((520, 215), (470, 420), (330, 560), (100, 595), (40, 520), (215, 165)), 5., 26.), (rib((150, 0), (130, 75), (20, 440), (-60, 560), (-120, 540), (-150, 0)), 5., 26.)])
    part('shl.hood', 'Bonnet', [(panel(q['hood'], gap=1.75, r=9., half=True), BP), (inner, BP)], FRO, mot='hood', **P_)
    part('shl.fender', 'Front fender, {S}', panel(q['fender'], gap=1.8, r=5., hem=13.), FRO, BP, lr=True, **P_)
    part('shl.lampmould', 'Headlamp lower moulding, {S}', panel(q['mould'], gap=1.2, r=2., hem=12., t=2.4), FRO, BP, lr=True, **P_)
    part('shl.gpanel', 'Radiator grille frame', panel(q['gpanel'], gap=1.6, r=3., hem=16., t=2.4, half=True), FRO, BP, **P_)
    part('shl.bumper_f', 'Front bumper', panel(q['bump_f'], gap=2., r=6., hem=14., t=2.8, half=True, holes=[(q['low'], 30., 6.), (L['indicator'], 12., 0.), (L['fog_hole'], 22., 5.)]), FRO, BP, **P_)
    # ---------------------------------------------------------------- roof and sides
    fuel = rnd(Flat(L['fuel_door']).poly(L['fuel_door']), 14); FU = Flat(L['fuel_door']); fl = FU.lift(fuel)
    part('shl.side.L', 'Body side frame and rear fender, left', panel(q['side'], gap=2., r=5., holes=[(fl, 26., 0., 1.5)]), SID, BP, **P_)
    part('shl.side.R', 'Body side frame and rear fender, right', panel(q['side'], gap=2., r=5.).mir('y'), SID, BP, **P_)
    part('shl.fuellid', 'Fuel filler lid', panel(fl, gap=1.5, off=-.5, hem=5., r=0), SID, BP, **P_)
    part('shl.roof', 'Roof panel', panel(q['roof'], gap=4.5, r=8., half=True), SID, BP, **P_)
    part('shl.roofmould', 'Roof moulding, {S}', seal(L['roof_side'], 8.4, 6., off=-3.), TRI, 'rubber', lr=True, **P_)
    # ---------------------------------------------------------------- doors
    W = doors(q)
    for k, m, nm in ((1, 'd1', 'Front door'), (2, 'd2', 'Rear door')):
        F, g, w, sail = W[k]; wl = F.lift(w); fr = panel(q[f'f{k}'], gap=2., r=7., off=-5., hem=16., holes=[(wl, 10., 0.)]); hd = L['h_front' if k == 1 else 'h_rear']; FH = Flat(hd); hp = rnd(FH.poly(hd), 14); hl = FH.lift(hp)
        lower = panel(q[m], gap=2.05, r=6., hem=14., holes=[(hl, 9., 0.)])
        part(f'shl.door{k}', f'{nm}, {{S}}', [(lower, BP), (fr, BP)], DOO, lr=True, mot=f'door{k}{{s}}', **P_)
        part(f'shl.glass{k}', f'{nm} glass, {{S}}', panel(F.lift(w.buffer(8)), gap=0., hem=3.4, t=3.4, off=-15., r=0.), GLA, 'glass_tint', lr=True, mot=f'door{k}{{s}}', **P_)
        part(f'shl.run{k}', f'{nm} glass run channel, {{S}}', seal(F.lift(w.buffer(-1.)), 8., 8., off=-9., closed=True), DOO, 'rubber', lr=True, mot=f'door{k}{{s}}', **P_)
        bp = part_of(L['belt'], [-690, 772, 612] if k == 1 else q['bu'][0] + A(-6, 0, 0), q['bu'][0] + A(8, 0, 0) if k == 1 else L['belt'][-1] + A(22, 0, 0)); part(f'shl.belt{k}', f'{nm} belt line moulding, {{S}}', seal(bp, 13., 8., off=-1.2, side=5. if bp[0][0] > bp[-1][0] else -5.), DOO, 'rubber', lr=True, mot=f'door{k}{{s}}', **P_)
        # handle: black cup with flap
        cupb = panel(hl, gap=.7, off=.4, t=2., hem=12., r=0., dents=[(FH.lift(hp.buffer(-9)), 20., 13.)]); x0, y0, x1, y1 = hp.bounds; fp = rnd(hp.buffer(-10) & sbox(x0, y0 + .34 * (y1 - y0), x1, y1), 6)
        part(f'shl.handle{k}', f'{nm} handle, {{S}}', [(cupb, 'plastic_black'), (panel(FH.lift(fp), gap=0., t=3.2, hem=12., off=-1., r=0.), 'plastic_black')], DOO, lr=True, mot=f'door{k}{{s}}', **P_)
        if sail is not None: part('shl.sail', 'Mirror base plate, {S}', panel(F.lift(sail), gap=.6, t=2.4, hem=8., off=-1.5, r=4.), TRI, 'plastic_black', lr=True, mot='door1{s}', **P_)
    qd = L['quarter']; part('shl.quarter', 'Rear door window divider, {S}', seal(np.vstack([qd[0] + unit(qd[0] - qd[8]) * 14, qd, qd[-1] + unit(qd[-1] - qd[-8]) * 10]), 13., 10., off=-10.), DOO, 'rubber', lr=True, mot='door2{s}', **P_)
    # ---------------------------------------------------------------- rear end
    bootrec = L['panel_top'], L['panel_bot']; pt = L['panel_top']; pt = pt if abs(pt[0][1]) < 5 else pt[::-1]; pb = L['panel_bot']; pb = pb if pb[0][1] < pb[-1][1] else pb[::-1]; pr = L['plate_r']; tgl = L['tg_lamp']; tgl = tgl if tgl[0][2] > tgl[-1][2] else tgl[::-1]
    lowp = pr[(pr[:, 2] < pb[0][2] + 4)]; lowp = lowp[np.argsort(-lowp[:, 1])]
    rec = np.vstack([K.on(pt + A(0, 0, -5))[pt[:, 1] < pt[-1][1] - 8], K.on(tgl + A(0, -9, 0))[(tgl[:, 2] < pt[-1][2] - 9) & (tgl[:, 2] > pb[-1][2] + 5)], K.on(pb + A(0, 0, 1))[::-1][pb[::-1][:, 1] < pb[-1][1] - 8], lowp[lowp[:, 1] < pb[0][1] - 6]]); rec[0, 1] = rec[-1, 1] = 0
    part('shl.boot', 'Boot lid', panel(q['boot'], gap=2., r=9., half=True, dents=[(rec, 17., 5.)]), REA, BP, mot='boot', **P_)
    part('shl.bumper_r', 'Rear bumper', panel(q['bump_r'], gap=2.2, r=6., hem=14., t=2.8, half=True), REA, BP, **P_)
    build.ctx = dict(q=q, J=J, W=W, pt=pt, pb=pb, pr=pr, tgl=tgl, rec=rec)


if __name__ == '__main__':
    import time, sys; t = time.time(); build(); print(len(REG.parts), 'parts', sum(b[0].m.num_tri() for p in REG.parts for b in p['bodies']), 'tris', round(time.time() - t, 1), 's')
    if len(sys.argv) > 1: import preview; T_, C_, I_ = preview.gather(REG.parts, REG.bolts); preview.render(T_, C_, I_, eval(sys.argv[2]), size=eval(sys.argv[3]) if len(sys.argv) > 3 else (900, 560), out=sys.argv[1], cols=2, ao=6)
