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


def fender_flange(L):
    """inner edge of the fender: from the bonnet gap down to the bolting rail of the engine bay"""
    from m_body import strip, FLG
    h = L['hood_gap']; h = h[np.argsort(h[:, 0])]; f = np.array(FLG, float)[::-1]; o = []
    for x in np.linspace(-334, 364, 22):
        yh, zh = np.interp(x, h[:, 0], h[:, 1]), np.interp(x, h[:, 0], h[:, 2]); yr, zr = np.interp(x, f[:, 0], f[:, 1]), np.interp(x, f[:, 0], f[:, 2]); s = strip([(yh + 3.2, zh - 2.6), (yh + 3.2, zh - 17), (yr + 8, zr + 2.2), (yr - 15, zr + 2.2)], .9); o.append(np.c_[np.full(len(s), x), s])
    b = S(rings(o)); b = b if b.m.volume() > 0 else S(rings([p[::-1] for p in o])); return b - [cyl(7, 30, (x, np.interp(x, f[:, 0], f[:, 1]) - 5, np.interp(x, f[:, 0], f[:, 2]) - 12), 'z', lab='M6') for x in LY.FENX]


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
    part('shl.fender', 'Front fender, {S}', [(panel(q['fender'], gap=1.8, r=5., hem=13.), BP), (fender_flange(L), BP)], FRO, lr=True, **P_)
    part('shl.lampmould', 'Headlamp lower moulding, {S}', panel(q['mould'], gap=1.2, r=2., hem=12., t=2.4), FRO, BP, lr=True, **P_)
    part('shl.gpanel', 'Radiator grille frame', panel(q['gpanel'], gap=1.6, r=3., hem=16., t=2.4, half=True), FRO, BP, **P_)
    part('shl.bumper_f', 'Front bumper', panel(q['bump_f'], gap=2., r=6., hem=14., t=2.8, half=True, holes=[(q['low'], 30., 6.), (L['indicator'], 12., 0.), (L['fog_hole'], 22., 5.)]), FRO, BP, **P_)
    # ---------------------------------------------------------------- roof and sides
    fuel = rnd(Flat(L['fuel_door']).poly(L['fuel_door']), 14); FU = Flat(L['fuel_door']); fl = FU.lift(fuel)
    part('shl.side.L', 'Body side frame and rear fender, left', panel(q['side'], gap=2., r=5., holes=[(fl, 26., 0., 1.5)]), SID, BP, **P_)
    part('shl.side.R', 'Body side frame and rear fender, right', panel(q['side'], gap=2., r=5.).mir('y'), SID, BP, **P_)
    part('shl.fuellid', 'Fuel filler lid', panel(fl, gap=1.5, off=-.5, hem=5., r=0), SID, BP, mot='fuellid', **P_)
    part('shl.roof', 'Roof panel', panel(q['roof'], gap=4.5, r=8., half=True), SID, BP, **P_)
    part('shl.roofmould', 'Roof moulding, {S}', seal(L['roof_side'], 8.4, 6., off=-3.), TRI, 'rubber', lr=True, **P_)
    # ---------------------------------------------------------------- doors
    W = doors(q)
    for k, m, nm in ((1, 'd1', 'Front door'), (2, 'd2', 'Rear door')):
        F, g, w, sail = W[k]; wl = F.lift(w); fr = panel(q[f'f{k}'], gap=2., r=7., off=-5., hem=16., holes=[(wl, 10., 0.)]); hd = L['h_front' if k == 1 else 'h_rear']; FH = Flat(hd); hp = rnd(FH.poly(hd), 14); hl = FH.lift(hp)
        lower = panel(q[m], gap=2.05, r=6., hem=14., holes=[(hl, 9., 0.)])
        bl_ = np.asarray(L['belt'], float); xf_ = np.asarray(q[f'f{k}'])[:, 0]; bl_ = bl_[(bl_[:, 0] < xf_.max() - 34) & (bl_[:, 0] > xf_.min() + 34)]; jo = plain(seal(bl_, 11., 2., off=-9.))  # joins the window frame to the door
        part(f'shl.door{k}', f'{nm}, {{S}}', [(lower, BP), (fr, BP), (jo, BP)], DOO, lr=True, mot=f'door{k}{{s}}', **P_)
        part(f'shl.glass{k}', f'{nm} glass, {{S}}', panel(F.lift(w.buffer(8)), gap=0., hem=3.4, t=3.4, off=-15., r=0.), GLA, 'glass_tint', lr=True, mot=f'door{k}{{s}}', **P_)
        part(f'shl.run{k}', f'{nm} glass run channel, {{S}}', seal(F.lift(w.buffer(-1.)), 8., 8., off=-9., closed=True, step=17.), DOO, 'rubber', lr=True, mot=f'door{k}{{s}}', **P_)
        bp = part_of(L['belt'], [-690, 772, 612] if k == 1 else q['bu'][0] + A(-6, 0, 0), q['bu'][0] + A(8, 0, 0) if k == 1 else L['belt'][-1] + A(22, 0, 0)); part(f'shl.belt{k}', f'{nm} belt line moulding, {{S}}', seal(bp, 13., 8., off=-1.2, side=5. if bp[0][0] > bp[-1][0] else -5.), DOO, 'rubber', lr=True, mot=f'door{k}{{s}}', **P_)
        # handle: black cup with flap
        cupb = panel(hl, gap=.7, off=.4, t=2., hem=12., r=0., dents=[(FH.lift(hp.buffer(-9)), 20., 13.)]); x0, y0, x1, y1 = hp.bounds; fp = rnd(hp.buffer(-10) & sbox(x0, y0 + .34 * (y1 - y0), x1, y1), 6)
        part(f'shl.handle{k}', f'{nm} handle, {{S}}', [(cupb, 'plastic_black'), (panel(FH.lift(fp), gap=0., t=3.2, hem=12., off=-1., r=0.), 'plastic_black')], DOO, lr=True, mot=f'door{k}{{s}}', **P_)
        if sail is not None: part('shl.sail', 'Mirror base plate, {S}', panel(F.lift(sail), gap=.6, t=2.4, hem=8., off=-1.5, r=4.), TRI, 'plastic_black', lr=True, mot='door1{s}', **P_)
    qd = L['quarter']; part('shl.quarter', 'Rear door window divider, {S}', seal(np.vstack([qd[0] + unit(qd[0] - qd[8]) * 14, qd, qd[-1] + unit(qd[-1] - qd[-8]) * 10]), 13., 10., off=-10.), DOO, 'rubber', lr=True, mot='door2{s}', **P_)
    # ---------------------------------------------------------------- rear end
    bootrec = L['panel_top'], L['panel_bot']; pt = L['panel_top']; pt = pt if abs(pt[0][1]) < 5 else pt[::-1]; pb = L['panel_bot']; pb = pb if pb[0][1] < pb[-1][1] else pb[::-1]; pr = L['plate_r']; tgl = L['tg_lamp']; tgl = tgl if tgl[0][2] > tgl[-1][2] else tgl[::-1]
    pr = K.on(resample(soften(np.array([[-3480, 0, 594.], [-3478, 194, 592.], [-3478, 203, 440.], [-3478, 209, 412.], [-3480, 203, 398.], [-3490, 0, 397.]]), 11., False), 6.))  # clean plate recess (measured corner points)
    lowp = pr[(pr[:, 2] < pb[0][2] + 4)]; lowp = lowp[np.argsort(-lowp[:, 1])]
    rec = np.vstack([K.on(pt + A(0, 0, -5))[pt[:, 1] < pt[-1][1] - 8], K.on(tgl + A(0, -9, 0))[(tgl[:, 2] < pt[-1][2] - 9) & (tgl[:, 2] > pb[-1][2] + 5)], K.on(pb + A(0, 0, 1))[::-1][pb[::-1][:, 1] < pb[-1][1] - 8], lowp[lowp[:, 1] < pb[0][1] - 6]]); rec[0, 1] = rec[-1, 1] = 0
    part('shl.boot', 'Boot lid', panel(q['boot'], gap=2., r=9., half=True, dents=[(rec, 17., 5.)]), REA, BP, mot='boot', **P_)
    part('shl.bumper_r', 'Rear bumper', panel(q['bump_r'], gap=2.2, r=6., hem=14., t=2.8, half=True) - [cyl(608, 201, (-2605, s * 594, 70), 'y' if s > 0 else '-y') for s in (-1, 1)], REA, BP, **P_)
    c = dict(q=q, J=J, W=W, pt=pt, pb=pb, pr=pr, tgl=tgl, rec=rec); lamps(c); grille(c); glazing(c); trim(c)


def sect(path, sec, up=(0, 0, 1), closed=False):
    """sweep a section whose x points outwards (horizontal, away from the car) and y up"""
    P = np.asarray(path, float); t = np.gradient(P, axis=0); t /= np.linalg.norm(t, axis=1)[:, None]; u = np.asarray(up, float); o = np.cross(t, u); o /= np.linalg.norm(o, axis=1)[:, None]; c = P.mean(0); o *= np.sign((o * (P - A(-1400, 0, 200))).sum(1))[:, None]; w = np.cross(t, o); w *= np.sign(w @ u)[:, None]; sec = np.asarray(sec, float); return S(rings([P[i] + sec[:, :1] * o[i] + sec[:, 1:] * w[i] for i in range(len(P))], closed))
def mirr(P): P = P if abs(P[0][1]) < abs(P[-1][1]) else P[::-1]; P = P.copy(); P[0, 1] = 0; return np.vstack([P[:0:-1] * [1, -1, 1], P])
STROKE = {'3': [[(0, 9), (7, 9), (7, 0), (0, 0)], [(1.5, 4.5), (7, 4.5)]], '2': [[(0, 9), (7, 9), (7, 4.5), (0, 4.5), (0, 0), (7, 0)]], 'm': [[(0, 0), (0, 5.4), (8.6, 5.4), (8.6, 0)], [(4.3, 0), (4.3, 5.4)]], 'a': [[(.6, 5.4), (5.6, 5.4), (5.6, 0), (0, 0), (0, 2.9), (5.6, 2.9)]], 'z': [[(0, 5.4), (5.4, 5.4), (0, 0), (5.4, 0)]], 'd': [[(5.6, 8.4), (5.6, 0), (0, 0), (0, 5.4), (5.6, 5.4)]], 'S': [[(7, 9), (0, 9), (0, 4.5), (7, 4.5), (7, 0), (0, 0)]]}
def word(txt, H, w, gap=2.2, slant=.18):
    """raised letters from strokes: H = height of a capital, w = stroke width (2D region)"""
    k = (H - w) / 9; x = 0; G = []
    for c in txt:
        if c == ' ': x += 4; continue
        wd = max(p[0] for l in STROKE[c] for p in l)
        for l in STROKE[c]: G.append(LineString([((x + a) * k + slant * b * k, b * k) for a, b in l]).buffer(w / 2, join_style=1, cap_style=2))
        x += wd + gap + w / k * .6
    g = unary_union(G); x0, y0, x1, y1 = g.bounds; from shapely.affinity import translate; return translate(g, -(x0 + x1) / 2, -(y0 + y1) / 2)
def slab(g, h, F):
    """extrude a shapely region along the local z of frame F"""
    gs = list(g.geoms) if hasattr(g, 'geoms') else [g]; o = []
    for q in gs:
        q = q.simplify(.02); cs = CS([np.array(q.exterior.coords)[:-1] if q.exterior.is_ccw else np.array(q.exterior.coords)[:-1][::-1]])
        for r in q.interiors: v = np.array(r.coords)[:-1]; cs = cs - CS([v if r.is_ccw else v[::-1]])
        o.append(S(MF.extrude(cs, h)).xf(F))
    return U(o)
def onskin(p, up=(0, 0, 1)):
    """frame on the skin: z outwards, y up"""
    K = skin(); p = K.on(np.array([p], float)); n = K.nor(p)[0]; x = unit(np.cross(up, n)); return np.c_[np.r_[x, 0], np.r_[np.cross(n, x), 0], np.r_[n, 0], np.r_[p[0], 1]]
def emblem(w, h, F):
    """the oval badge with the flame used from 1993 to 1997"""
    t = np.linspace(0, 2 * pi, 56, endpoint=False); ring = sweep(circ(5.6, n=14) * [1, .8], np.c_[w / 2 * np.cos(t), h / 2 * np.sin(t), t * 0 + 3], up=(0, 0, 1), closed=True); q = [(0, h * .47), (w * .1, h * .25), (w * .25, h * .03), (w * .12, -h * .2), (0, -h * .47), (-w * .12, -h * .2), (-w * .25, h * .03), (-w * .1, h * .25)]
    fl = ext([(*p, 5) for p in q], 5.5, c=-1.4) - cyl(w * .23, 20, (0, h * .04, -2)); return (ring + fl).xf(F)


def lamps(c):
    K = skin(); L = K.L; q = c['q']; BL = 'plastic_black'
    # headlamp and corner lamp
    for id, nm, k, back, r, mat, bulb in (('headlamp', 'Headlamp', 'lamp', 120., 48., 'lens_flute', 1), ('cornerlamp', 'Front corner lamp', 'corner', 74., 20., 'lens_clear', 0)):
        Ff = Flat(q[k]); g = Ff.poly(q[k]); lp = q[k]; m = Ff.c; ct = m + A(-back, -14 if bulb else -44, 2); lens = panel(lp, gap=1.7, off=-1.2, t=2.8, hem=15., r=3.)
        D = [(.12, .12), (.34, .42), (.62, .78), (1., 1.)]; inl = K.on(Ff.lift(g.buffer(-9))) - Ff.n * 13; ref = cup(inl, D, ct, r, t=1.2, ins=2.); hs = cup(inl, D, ct + unit(ct - m) * 5, r + 8, t=2.6, ins=-3.4) + tub(2 * r + 21.2, 2 * r + 14, 16, tuple(ct + unit(ct - m) * 5), tuple(unit(ct - m)))
        a = unit(m - ct); B = [(lens, mat), (ref, 'steel_chrome'), (hs, BL)]; part(f'shl.{id}', nm + ', {S}', B, LAM, lr=True, src='P', note=SHAPE + ' Housing depth estimated.', pg=791)
        if bulb: part('shl.bulb_h4', 'Headlamp bulb H4 60/55 W, {S}', [(rev([(0, -9), (21, -9), (21, -6), (11, -6), (11, 6), (0, 6)], tuple(ct + a * 1), tuple(a)), 'steel_zinc'), (rev([(0, 6), (8.4, 6), (8.4, 50), (6, 55), (0, 56)], tuple(ct + a * 1), tuple(a)), 'glass_clear'), (cyl(2.2, 24, tuple(ct + a * 18), tuple(a)), 'steel_chrome'), (box(26, 26, 17, tuple(ct - a * 17), a=tuple(a)), BL)], LAM, lr=True, src='M', pg=791); part('shl.lampboot', 'Headlamp rubber cover, {S}', rev([(20, -26), (24, -26), (30, -20), (r + 6, -9), (r + 6, 0), (r + 3, 0), (r + 3, -6), (22, -17), (20, -19)], tuple(ct - a * 3.2), tuple(a)), LAM, 'rubber', lr=True, src='E')
        else: part('shl.bulb_pos', 'Corner lamp bulb 5 W, {S}', [(cyl(17, 16, tuple(ct - a * 12), tuple(a)), 'plastic_grey'), (rev([(0, 0), (4.6, 0), (4.6, 17), (3, 20), (0, 21)], tuple(ct + a * 4), tuple(a)), 'glass_clear')], LAM, lr=True, src='E')
    # indicators in the bumper
    il = L['indicator']; Fi = Flat(il); gi = Fi.poly(il); ci = Fi.c + A(-46, -8, 0); inl = Fi.lift(gi.buffer(-7)) - Fi.n * 9; part('shl.indicator', 'Front indicator, {S}', [(panel(il, gap=1.3, off=-1., t=2.4, hem=10., r=0.), 'lens_orange'), (cup(inl, [(.3, .4), (.8, .8), (1., 1.)], ci, 17., t=1.8, ins=1.), 'plastic_white')], LAM, lr=True, src='P', note=SHAPE, pg=795)
    part('shl.bulb_ind', 'Front indicator bulb 21 W, {S}', [(cyl(16, 18, tuple(ci - Fi.n * 13), tuple(Fi.n)), 'brass'), (sph(17, tuple(ci + Fi.n * 13)), 'glass_clear')], LAM, lr=True, src='M', pg=795); sc = K.on(np.array([[641, 678, 202.]]))[0]; bolt('SC4x22', tuple(sc + Fi.n * .4), tuple(-K.nor(sc[None])[0]), (.9, 1.5), LAM, lr=True, n='Indicator screw', pg=795); ni_ = K.nor(sc[None])[0]; part('shl.indclip', 'Spring nut for the indicator screw {S}', (box(13, 13, 2, (0, 0, 0)) - cyl(3.4, 10, (0, 0, -5))).xf(frame(tuple(-ni_), None, tuple(sc + Fi.n * .4 - ni_ * 4.95))), LAM, 'steel_spring', lr=True, src='E')
    # fog lamp blanks
    fg = L['fog_hole']; Fg = Flat(fg); gg = Fg.poly(fg); x0, y0, x1, y1 = gg.bounds; bl = panel(fg, gap=1.2, off=-19., t=2.4, hem=6., r=4.); rb = []
    for k in range(6): y = y0 + (k + .8) * (y1 - y0) / 6.6; ln = gg.buffer(-9) & LineString([(x0, y), (x1, y)]); ln = big(ln) if not ln.is_empty else None; rb += [seal(Fg.lift(np.array(ln.coords)), 5., 5., off=-17.6, r=1.5)] if ln is not None and ln.length > 25 else []
    part('shl.fogblank', 'Fog lamp opening cover, {S}', [(bl, 'plastic_black'), (U(rb), 'plastic_black')], FRO, BL, lr=True, **P_)
    # tail lamps in the rear fenders
    tl = q['tail']; Ft = Flat(tl); gt = Ft.poly(tl); sl = Ft.d(L['tl_split']); d0, d1 = unit(sl[0] - sl[3]), unit(sl[-1] - sl[-4]); cut = LineString(np.vstack([sl[0] + d0 * 90, sl, sl[-1] + d1 * 90])); g1 = gt.buffer(-6.5, join_style=2); pc = sorted(ssplit(g1, cut).geoms, key=lambda x: -x.centroid.y); hi, lo = pc[0], pc[1]
    B = [(panel(Ft.lift(x.buffer(-.25)), gap=0., off=-.6, t=2.6, hem=13., r=2.), m) for x, m in ((hi, 'lens_orange'), (lo, 'lens_red'))]; mid = Ft.c + A(62, -26, -4); inl = Ft.lift(g1.buffer(-6)) - Ft.n * 12; B += [(cup(inl, [(.25, .35), (.7, .75), (1., 1.)], mid, 40., t=2.2, ins=1.), 'plastic_white'), (seal(Ft.lift(gt.buffer(-2.4)), 8.6, 7., off=-3.4, closed=True), 'rubber')]; part('shl.taillamp', 'Tail lamp, {S}', B, LAM, lr=True, src='P', note=SHAPE, pg=796)
    # lamp strip on the boot lid
    pt, pb, pr, tgl = c['pt'], c['pb'], c['pr'], c['tgl']; ie = L['in_end']; ie = ie if ie[0][2] > ie[-1][2] else ie[::-1]; y1, y2 = ie[0][1], ie[-1][1]; Fb = Flat(np.vstack([pt, pb])); lid = Fb.poly(np.vstack([pt, tgl, pb[::-1], pr[(pr[:, 1] < pb[0][1])][::-1] if 0 else [[pb[0][0], 0, pb[0][2]]]])); rec = Fb.poly(np.vstack([c['rec'], [[c['rec'][-1][0], -30, c['rec'][-1][2]], [c['rec'][0][0], -30, c['rec'][0][2]]]])).buffer(-7); e2 = Fb.d(ie); e2 = np.vstack([e2[0] + A(0, 60), e2, e2[-1] - A(0, 60)]); sg = 1 if (Fb.d(np.array([[-3460, 600, 500.]]))[0] - e2[4])[0] > 0 else -1; outr = Polygon(np.vstack([e2, e2[-1] + A(sg * 600, 0), e2[0] + A(sg * 600, 0)])).buffer(0)
    lampr = big(rec & outr); hole = Fb.poly(np.vstack([pr, [[pr[-1][0], -40, pr[-1][2]], [pr[0][0], -40, pr[0][2]]]])).buffer(5); gar = big(rec - outr.buffer(1.) - hole); s2 = Fb.d(L['in_split']); cut2 = LineString(np.vstack([s2[0] - unit(s2[3] - s2[0]) * 80, s2, s2[-1] + unit(s2[-1] - s2[-4]) * 80])); pc = sorted(ssplit(lampr, cut2).geoms, key=lambda x: -x.centroid.y); rv = rnd(Fb.poly(L['rev_lens']), 6)
    B = [(panel(Fb.lift(pc[0].buffer(-.25)), gap=0., off=-1.4, t=2.6, hem=9., r=2., holes=[(Fb.lift(rv.buffer(.5)), 4., 0.)]), 'lens_orange'), (panel(Fb.lift(pc[1].buffer(-.25)), gap=0., off=-1.4, t=2.6, hem=9., r=2.), 'lens_red'), (panel(Fb.lift(rv), gap=0., off=-1., t=2.6, hem=8., r=0.), 'lens_clear'), (panel(Fb.lift(lampr.buffer(-3)), gap=0., off=-15.6, t=1.2, hem=1.2, r=0.), 'plastic_white')]; part('shl.inlamp', 'Boot lid lamp with reversing light, {S}', B, LAM, lr=True, mot='boot', src='P', note=SHAPE, pg=797)
    gl = Fb.lift(gar); gx = gl[gl[:, 1] > .8]; i = int(np.argmax(np.linalg.norm(np.diff(np.vstack([gx, gx[:1]]), axis=0), axis=1))); gx = np.roll(gx, -i - 1, 0); gx = np.vstack([[gx[0][0], 0, gx[0][2]], gx, [gx[-1][0], 0, gx[-1][2]]]); part('shl.garnish', 'Boot lid centre garnish', [(panel(gx, gap=0., off=-1.4, t=2.6, hem=15.4, r=2., half=True), 'lens_smoke')], REA, mot='boot', **P_)
    k = K.on(np.array([[-3475, -211, 570.]]) * [1, -1, 1])[0]; Fk = onskin(k); part('shl.bootlock', 'Boot lock cylinder', (tub(26, 13, 6, (0, 0, -3), c=1.2) + cyl(13, 5, (0, 0, -4)) + cyl(20, 14.6, (0, 0, -17.4)) - box(1.6, 8, 4, (0, 0, 1))).xf(mirror('y') @ Fk), REA, 'steel_black', mot='boot', src='P')


def grille(c):
    K = skin(); L = K.L; gl, hf = c['q']['gopen']; hf = hf if abs(hf[0][1]) < abs(hf[-1][1]) else hf[::-1]; z0, zt = gl[0][2], hf[0][2] - 7; n = 7; p = (zt - z0) / n; ys = np.linspace(0, 372, 32); B = []
    op = np.vstack([np.c_[gl[:, 1], gl[:, 2]], np.c_[hf[::-1, 1], hf[::-1, 2] - 5]]); op = Polygon(np.vstack([op, op[::-1] * [-1, 1]])).buffer(0); op = big(op.buffer(-1.6)); clip = ext(np.array(op.exterior.coords)[:-1], 400, (400, 0, 0), 'x', x='y')
    hz = lambda y: np.interp(y, hf[:, 1], hf[:, 2]); hx = [(-1.2, -1.5), (0, 0), (-1.2, 2.2), (-22, 12), (-24, 11), (-23, 8.8)]
    for k in range(n): z = hz(ys) - 7 - (k + .62) * p; X = K.front(ys, z); ok = ~np.isnan(X[:, 0]); B.append(sect(mirr(X[ok] - A(5.5, 0, 0)), hx))
    for y in (-255, -150, 150, 255): B.append(box(26, 2.4, 160, (K.front(np.array([abs(y)]), np.array([340.]))[0][0] - 27, y, 340)))
    part('shl.grille', 'Radiator grille', U(B) & clip, FRO, 'plastic_black', **P_); F = onskin((735, 0, 345)); F[:3, 3] += F[:3, 2] * -5.1; part('shl.emblem_f', 'Front emblem', emblem(72, 58, F), TRI, 'steel_chrome', src='P')
    B = []; se = rrect(26, 13, 4, -12, 0)[0]
    for n_ in ('bar1', 'bar2'):
        P = resample(L[n_], 24.); P = P if P[0][1] < P[-1][1] else P[::-1]; P = np.vstack([P, P[-1] + unit(P[-1] - P[-2]) * 10]); B.append(sect(mirr(P - A(2, 0, 6)), se))
    lo = L['low_side']; w = Polygon(np.r_[c['q']['low'][:, 1:], c['q']['low'][::-1, 1:] * [-1, 1]]).buffer(0); cl = ext(np.array(big(w.buffer(5.)).exterior.coords)[:-1], 300, (600, 0, 0), 'x', x='y'); part('shl.lowgrille', 'Front bumper lower grille bars', U(B) & cl, FRO, 'body_paint', **P_)
    W, H = 520., 110.; xz = 829.; Fp = np.eye(4); Fp[:3, :3] = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]]); Fp[:3, 3] = (xz, 0, 206); hold = ext([(-W / 2 - 4, -H / 2 - 4, 8), (W / 2 + 4, -H / 2 - 4, 8), (W / 2 + 4, H / 2 + 4, 8), (-W / 2 - 4, H / 2 + 4, 8)], 3, (0, 0, -3.2)).xf(Fp) + U([box(22, 40, 60, (xz - 13, y, 200)) for y in (-90, 90)]); pl = ext([(-W / 2, -H / 2, 7), (W / 2, -H / 2, 7), (W / 2, H / 2, 7), (-W / 2, H / 2, 7)], 1.2); part('shl.plate_f', 'Number plate 520 x 110 with holder', [(hold, 'plastic_black'), (pl.xf(Fp), 'plate_white'), (slab(word('mazda 323', 64, 9.5, slant=0), .5, Fp @ T(0, 0, 1.2)), 'plastic_black')], TRI, src='C')


def glazing(c):
    K = skin(); L = K.L; q = c['q']; cw = L['cowl']; cw = cw if abs(cw[0][1]) < 5 else cw[::-1]; ws = L['ws_side']; ws = ws if ws[0][2] < ws[-1][2] else ws[::-1]; wt = L['ws_top']; wt = wt if abs(wt[0][1]) < 5 else wt[::-1]
    up = K.on(cw * [1, .97, 1] + A(-58, 0, 34)); sd = part_of(ws, up[-1], ws[-1]); up[-1] = sd[0]; up[0, 1] = 0; wl = chain(up, sd, wt[::-1])
    part('shl.windscreen', 'Windscreen, laminated 5.4 mm', panel(wl, gap=5., hem=5.4, t=5.4, off=-3., r=26., half=True), GLA, 'glass_tint', **P_)
    F = Flat(wl); gw = F.poly(np.vstack([wl, wl[::-1] * [1, -1, 1]])); hol = F.lift(big(gw.buffer(-34)).buffer(-22).buffer(22)); hh = hol[hol[:, 1] > 2]; i = int(np.argmax(np.linalg.norm(np.diff(np.vstack([hh, hh[:1]]), axis=0), axis=1))); hh = np.roll(hh, -i - 1, 0); hh = np.vstack([[hh[0][0], 0, hh[0][2]], hh, [hh[-1][0], 0, hh[-1][2]]])
    part('shl.frit_f', 'Windscreen black border', panel(wl, gap=6., hem=.5, t=.5, fold=.12, off=-8.5, r=26., half=True, holes=[(hh, .5, 0.)]), GLA, 'plastic_black', **P_); part('shl.wsmould', 'Windscreen moulding', seal(chain(sd, wt[::-1]), 9., 5., off=-1., half=True, side=0.), TRI, 'rubber', **P_)
    low = chain(cw, part_of(ws, cw[-1], up[-1]), up[::-1]); cg = panel(low, gap=2., off=-15., t=2.4, hem=9., r=8., half=True); part('shl.cowlgrille', 'Cowl grille', cg - [box(96, 14, 80, (-392, y, 632), r=3) for y in (-685, 685)], TRI, 'plastic_black', src='P', note=SHAPE, pg=705)
    rl = q['rear'] = chain(L['rg_top'], L['rg_side'], L['rg_bot']); part('shl.rearglass', 'Rear window, 4 mm', panel(rl, gap=5., hem=4., t=4., off=-3., r=30., half=True), GLA, 'glass_tint', **P_); F = Flat(rl); g = F.poly(np.vstack([rl, rl[::-1] * [1, -1, 1]])); hl = F.lift(rnd(big(g.buffer(-36)), 30)); hh = hl[hl[:, 1] > 2]; i = int(np.argmax(np.linalg.norm(np.diff(np.vstack([hh, hh[:1]]), axis=0), axis=1))); hh = np.roll(hh, -i - 1, 0); hh = np.vstack([[hh[0][0], 0, hh[0][2]], hh, [hh[-1][0], 0, hh[-1][2]]])
    part('shl.frit_r', 'Rear window black border', panel(rl, gap=6., hem=.5, t=.5, fold=.12, off=-7.1, r=30., half=True, holes=[(hh, .5, 0.)]), GLA, 'plastic_black', **P_); part('shl.rgmould', 'Rear window moulding', seal(chain(L['rg_top'], L['rg_side'], L['rg_bot']), 9., 5., off=-1., half=True), TRI, 'rubber', **P_)
    gi = big(g.buffer(-44)); x0, y0, x1, y1 = gi.bounds; H = []
    for y in np.linspace(y0 + 22, y1 - 14, 13): ln = big(gi & LineString([(x0 - 5, y), (x1 + 5, y)])); a, b = np.array(ln.coords)[[0, -1]]; pts = np.linspace(a, b, 40); O = F.c + pts[:, :1] * F.u + pts[:, 1:] * F.v; m = np.where(O[:, 1:2] < 0, [1, -1, 1], [1, 1, 1]); X, N = K.cast((O + F.n * 400) * m, -F.n); ok = ~np.isnan(X[:, 0]); X, N = (X * m)[ok], (N * m)[ok]; X = X - N * 7.25; tt = np.gradient(X, axis=0); tt /= np.linalg.norm(tt, axis=1)[:, None]; bb = np.cross(N, tt); H.append(S(rings([X[i] + np.outer([-.5, .5, .5, -.5], bb[i]) + np.outer([-.12, -.12, .12, .12], N[i]) for i in range(len(X))])))
    part('shl.heater', 'Rear window heating wires', U(H), GLA, 'copper', src='P')


def trim(c):
    K = skin(); L = K.L; q = c['q']; BL = 'plastic_black'
    # mirrors
    m = Cast((-790, 742, 628), (-600, 975, 800), 2.2); m.box(92, 196, 132, (-700, 862, 714), 34); m.ell(120, 214, 146, (-694, 862, 714), k=26); m.cap((-664, 784, 668), (-690, 830, 690), 58, 74, k=30); m.plane((-.985, .17, 0), 745 * .985 + 862 * .17 - 4, k=3); hs = m.mesh(tol=.12); Fm = frame((-.985, .17, 0), (0, 1, 0), (-746.5, 862, 714)); gl = ext([(-88, -56, 26), (88, -56, 26), (88, 56, 34), (-88, 56, 34)], 3, (0, 0, -1.2)).xf(Fm); hs = hs - ext([(-90, -58, 27), (90, -58, 27), (90, 58, 35), (-90, 58, 35)], 40, (0, 0, -5)).xf(Fm); part('shl.mirror', 'Outside mirror, {S}', [(hs + cyl(70, 4.9, (0, 0, -6)).xf(Fm), BL), (gl, 'mirror')], TRI, lr=True, mot='door1{s}', src='P', note='Size and place from two photographs, about ±10 mm.', pg=706)
    # repeaters, nozzles, antenna, badges
    F = onskin((-347, 822, 460), (1, 0, 0)); part('shl.repeater', 'Side repeater, {S}', [(rev([(0, 9), (9, 8.4), (16, 5.5), (19.5, 0), (18, -2), (0, -2)]).xf(F @ np.diag([.72, 1.35, 1, 1])), 'lens_orange')], LAM, lr=True, src='P')
    nz = K.on(np.array([[-79, 146, 624.]]))[0]; F = onskin(nz, (1, 0, 0)); part('shl.nozzle', 'Washer nozzle, {S}', Cast((-14, -10, -4), (14, 10, 12), .8).box(22, 13, 9, (0, 0, 2), 4).mesh().xf(F) + cyl(5, 30, tuple(nz), (0, 0, -1)), TRI, BL, lr=True, mot='hood', src='P')
    F = onskin((-1096, 556, 1055), (1, 0, 0)); part('shl.antenna', 'Pillar antenna, retracted', [(Cast((-16, -26, -4), (16, 26, 12), 1.).box(18, 40, 12, (0, 0, 1), 6).mesh().xf(F), BL), (pipe([(0, -6, 4), (0, -14, 22), (0, -40, 40)], 3.2, Rb=20).xf(F), 'steel_chrome')], TRI, src='P')
    F = onskin((-3470, 0, 663)); F[:3, 3] += F[:3, 2] * -1; part('shl.emblem_r', 'Rear emblem', emblem(74, 58, F), TRI, 'steel_chrome', mot='boot', src='P'); FR = lambda p: onskin(p)
    F = FR((-3466, 383, 396)); part('shl.badge323', 'Badge "323"', slab(word('323', 24, 5.2), 2.6, F @ T(0, 0, -.4)), TRI, 'steel_chrome', mot='boot', src='P'); F = mirror('y') @ FR((-3466, 372, 396)) @ np.diag([-1., 1, 1, 1]); part('shl.badgemz', 'Badge "mazda"', slab(word('mazda', 30, 4.2), 2.4, F @ T(0, 0, -.4)), TRI, 'steel_chrome', mot='boot', src='P')
    # wipers, parked for a left-hand-drive car
    cw = L['cowl']; cw = mirr(cw)
    def wip(y0, y1, yb0, yb1):
        at = lambda y, u, h: (lambda P, N: (P + N * h)[0] * (1 if y >= 0 else A(1, -1, 1)))(*[(lambda X: (X, K.nor(X)))(K.on(np.array([[np.interp(y, cw[:, 1], cw[:, 0]) - u * .86, abs(y), np.interp(y, cw[:, 1], cw[:, 2]) + u * .5]])))][0])
        pv = at(y0, 34, -2); arm = pipe([at(y0, 34, 14), at(y0 + 60, 48, 17), at((y0 + y1) / 2, 64, 15), at(y1, 72, 14)], 9, Rb=60, n=10); bl = [at(y, 72 + 10 * (y - y1) / 400, 8.) for y in np.linspace(yb0, yb1, 16)]; bw = [at(y, 72 + 10 * (y - y1) / 400, 3.) for y in np.linspace(yb0, yb1, 16)]; return arm + cyl(24, 20, tuple(at(y0, 34, 0)), tuple(unit(at(y0, 34, 14) - at(y0, 34, 0))), c=3), pipe(bl, 7, Rb=300, n=8), pipe(bw, 5.4, Rb=300, n=8), tuple(at(y0, 34, 21)), tuple(-unit(at(y0, 34, 14) - at(y0, 34, 0)))
    for i, (n, a) in enumerate((('driver', (24, 320, 78, 588)), ('passenger', (-530, -258, -486, -36)))): X = wip(*a); part(f'shl.wiper_{n}', f'Wiper arm and blade, {n} side', [(X[0], 'steel_black'), (X[1], 'steel_black'), (X[2], 'rubber')], TRI, src='P', note='Parked position for a left-hand-drive car.'); bolt('N8b', X[3], X[4], (16, 19), TRI, n='Wiper arm nut', pg=821); wd = unit(A(*X[4])); part(f'shl.wipershaft_{n}', f'Wiper shaft and bearing, {n} side', [(cyl(8, 125, tuple(A(*X[3]) - wd * 6), tuple(wd)), 'steel'), (tub(20, 8.4, 74, tuple(A(*X[3]) + wd * 34), tuple(wd)) + tub(40, 8.4, 3, tuple(A(*X[3]) + wd * 66), tuple(wd)), 'alu_cast')], TRI, mot='body', src='E', pg=[705])
    # mud flaps
    for id, n, x, y0, y1, zt, zb in (('f', 'Front', -353, 648, 800, 60, -115), ('r', 'Rear', -2985, 600, 752, 62, -72)):
        w = y1 - y0; part(f'shl.mudflap_{id}', f'{n} mud flap, {{S}}', ext([(-w / 2, 0, 12), (w / 2, 0, 12), (w / 2 - 6, zt - zb, 26), (-w / 2 + 14, zt - zb, 26)], 4., (x, (y0 + y1) / 2, zt), (-1, 0, .07) if id == 'f' else (-.965, 0, .262), x='y'), TRI, 'rubber', lr=True, src='P', note='Accessory flaps as seen on European cars.')


if __name__ == '__main__':
    import time, sys; t = time.time(); build(); print(len(REG.parts), 'parts', sum(b[0].m.num_tri() for p in REG.parts for b in p['bodies']), 'tris', round(time.time() - t, 1), 's')
    if len(sys.argv) > 1: import preview; T_, C_, I_ = preview.gather(REG.parts, REG.bolts); preview.render(T_, C_, I_, eval(sys.argv[2]), size=eval(sys.argv[3]) if len(sys.argv) > 3 else (900, 560), out=sys.argv[1], cols=2, ao=6)
