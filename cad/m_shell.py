"""Outer body of the 323 S (BA sedan), cut from the skin measured on photographs (shellgeo.py, reference/body).
Vehicle frame.  Gaps from the body section of the manual (bonnet 3.5, boot lid 4.0, doors 4.0-4.2, fuel lid 3.0)."""
from shellgeo import *
from shapely.geometry import Polygon, LineString, box as sbox
from shapely.ops import split as ssplit, unary_union
import layout as LY, bumper as BM
from shellgeo import WIPER, glass_at, wiper_shaft
FRO, DOO, SID, REA, GLA, LAM, TRI, STR = ['Outer body/' + x for x in ('Front end', 'Doors', 'Roof and sides', 'Rear end', 'Glass', 'Lamps', 'Trim and mirrors', 'Bumper beams and liners')]
SHAPE = 'Shape measured from six photographs of the same body, about ±3 mm on panel lines and ±8 mm on free surfaces.'
P_ = dict(src='P', note=SHAPE)
OWN = dict(src='P', note='Measured in 3D on seven photos of your own car: edges about ±3 mm, free surfaces ±5 mm.')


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
    q['gopen'] = (gl, part_of(hf, hf[0], gl[-1]))
    sp = L['lamp_split']; sp = sp if np.linalg.norm(sp[0] - J['J1']) < np.linalg.norm(sp[-1] - J['J1']) else sp[::-1]
    q['lamp'] = chain(part_of(hf, J['J1'], ll[-1]), part_of(ll, ll[-1], sp[-1]), sp[::-1]); q['lamptop'] = part_of(hf, J['J1'], ll[-1]); q['corner'] = chain(sp, part_of(ll, sp[-1], ll[0]))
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
    part('shl.lampmould', 'Headlamp lower moulding, {S}', panel(q['mould'], gap=2.2, r=2., hem=5., t=2.4), FRO, BP, lr=True, **P_)
    part('shl.gpanel', 'Radiator grille frame', panel(q['gpanel'], gap=1.6, r=3., hem=16., t=2.4, half=True), FRO, BP, **P_)
    part('shl.bumper_f', 'Front bumper', BM.bumper().build(), FRO, BP, **OWN)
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
    pb = np.vstack([K.on(np.array([[-3486, 0, 428.], [-3485, 50, 427.8], [-3483, 100, 427.2], [-3479, 150, 426.], [-3475, 190, 424.6]])), pb]); pb[0, 1] = 0  # straight lower edge as on European cars
    pr = K.on(resample(soften(np.array([[-3483, 0, 583.], [-3464, 286, 579.], [-3466, 286, 405.], [-3486, 0, 405.]]), 9., False), 6.)); pr[[0, -1], 1] = 0  # opening of the garnish for the 520 mm plate, open at the bottom
    rec = np.vstack([K.on(pt + A(0, 0, -5))[pt[:, 1] < pt[-1][1] - 8], K.on(tgl + A(0, -9, 0))[(tgl[:, 2] < pt[-1][2] - 9) & (tgl[:, 2] > pb[-1][2] + 5)], K.on(pb + A(0, 0, 1))[::-1][pb[::-1][:, 1] < pb[-1][1] - 8]]); rec[0, 1] = rec[-1, 1] = 0
    rec2 = K.on(resample(soften(np.array([[-3483, 0, 586.5], [-3464, 291, 582.5], [-3466, 291, 437.], [-3486, 0, 438.]]), 9., False), 9.)); rec2[[0, -1], 1] = 0  # plate recess, floor about 50 mm behind the skin
    part('shl.boot', 'Boot lid', panel(q['boot'], gap=2., r=9., half=True, dents=[(rec, 17., 5.), (rec2, 50., 5., 17.)]), REA, BP, mot='boot', **P_)
    bu = panel(q['bump_r'], gap=2.2, r=6., hem=14., t=2.8, half=True) - [cyl(608, 226, (-2605, s * 594, 50), 'y' if s > 0 else '-y') & under_skin(3.1) for s in (-1, 1)]  # room for the tyre: only the folded edge is trimmed, never the visible skin
    bu = bu - ext(rrect(156, 140, 36, -340, 46)[0], 200, (-3620, 0, 0), 'x', x='y')  # cut-out for the tail pipe
    zb = [(-3700, 153), (-3522, 153), (-3514, 150), (-3495, 148), (-3464, 143), (-3432, 139), (-3404, 137), (-3358, 136), (-3264, 126), (-3178, 109), (-3092, 93), (-2989, 81), (-2800, 60)]; under = lambda d: ext(np.array([(x, z + d) for x, z in zb] + [(-2800, -200), (-3700, -200)]), 1900, (0, 950, 0), '-y', x='x')
    part('shl.bumper_r', 'Rear bumper with black lower part', [(bu - under(.5), BP), (bu & under(-.7), 'plastic_black')], REA, BP, src='P', note='Shape from two cars; the edge between paint and black measured on the owner\'s photo.')
    c = dict(q=q, J=J, W=W, pt=pt, pb=pb, pr=pr, tgl=tgl, rec=rec); lamps(c); foglamps(); grille(c); lowgrille(); plate_front(); glazing(c); trim(c)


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
    """the oval badge with the flame used from 1993 to 1997: ring wider at the sides and below, drop-shaped flame with a round hole (traced on the owner's car)"""
    k, m = w / 72., h / 58.; t = np.linspace(0, 2 * pi, 72, endpoint=False); el = lambda a, b, y=0.: [(a * math.cos(x), b * math.sin(x) + y) for x in t]; c = Cast((-w / 2 - 1, -h / 2 - 1, -3), (w / 2 + 1, h / 2 + 1, 7), .55)
    c.ext(el(w / 2, h / 2), 9, (0, 0, -3), r=2.2); c.ext(el(28.4 * k, 20.6 * m, 3.7 * m), 12, (0, 0, .4), r=.4, k=1.4, sub=True)
    fl = [(0, 25.5), (3.2, 22.4), (9, 18.6), (14.6, 13), (18.6, 7), (20.4, 2.4), (19, -2), (14, -8), (9.2, -13.6), (6.4, -18.6), (6.6, -22)]; fl = [(x * k, y * m) for x, y in fl]; fl += [(-x, y) for x, y in fl[:0:-1]]; c.ext(fl[::-1], 8.2, (0, 0, -3), r=1.7, k=1.2); c.cyl(19.6 * k, 12, (0, 9.4 * m, .6), r=.3, k=1.2, sub=True); return S(c.mesh(tol=.04).m.refine_to_length(2.4)).xf(F)  # short edges keep the flat faces clean


def on_bumper(s, sc, zc, off):
    """bends a flat solid (u along the bumper, v up, w outwards) onto the face of the front bumper"""
    def f(V): V = np.asarray(V, float); z = zc + V[:, 1]; return BM.at(sc + V[:, 0], off + V[:, 2] - 2.2 * (BM.FACE1 - z) / (BM.FACE1 - BM.FACE2 + 3.), z)
    return S(s.m.refine_to_length(5.).warp_batch(f))


def indicator_():
    """outline of the front indicator in bumper coordinates: length, inset outline, position, 3D line"""
    a, b = BM.s_of(BM.IND[0]), BM.s_of(BM.IND[1]); w, h, r0 = b - a, BM.IND[3] - BM.IND[2], BM.IND[4]; th = np.linspace(0, pi / 2, 13); sc, zc = (a + b) / 2, (BM.IND[2] + BM.IND[3]) / 2
    rr = lambda i: np.vstack([np.c_[sx * (w / 2 - r0) + (r0 - i) * np.cos(th + q), sy * (h / 2 - r0) + (r0 - i) * np.sin(th + q)] for sx, sy, q in ((1, 1, 0), (-1, 1, pi / 2), (-1, -1, pi), (1, -1, 1.5 * pi))])
    p = np.array(Polygon(rr(0.)).segmentize(9.).exterior.coords)[:-1]; return w, rr, (sc, zc), BM.at(sc + p[:, 0], -2.2 * (BM.FACE1 - zc - p[:, 1]) / (BM.FACE1 - BM.FACE2 + 3.), zc + p[:, 1])


def indicator_lens():
    """glass of the front indicator with its folded edge, and the collar of the housing that closes the gap to the bumper"""
    w, rr, at, _ = indicator_(); g = S(rings([np.c_[rr(i), np.full(len(rr(i)), z)] for i, z in ((1.3, -10.), (1.3, -1.), (1.6, -.3), (2.4, 0.))])) - ext(rr(3.7), 20, (0, 0, -22.4)); q = Polygon(rr(4.)) & sbox(-.13 * w + 2.5, -99, w, 99)
    return on_bumper(g, *at, -1.), on_bumper(ext(rr(.55), 1.4, (0, 0, -11.2)) - ext(rr(3.3), 6, (0, 0, -14.)), *at, -1.), on_bumper(ext(np.array(q.exterior.coords)[:-1], 1.6, (0, 0, -8.6)), *at, 0.)


def lamps(c):
    K = skin(); L = K.L; q = c['q']; BL = 'plastic_black'
    # headlamp and corner lamp
    for id, nm, k, back, r, mat, bulb in (('headlamp', 'Headlamp', 'lamp', 98., 30., 'lens_flute', 1), ('cornerlamp', 'Front corner lamp', 'corner', 74., 20., 'lens_clear', 0)):
        Ff = Flat(q[k]); g = Ff.poly(q[k]); lp = q[k]; m = Ff.c; ct = m + A(-back, -14 if bulb else -44, -42 if bulb else 2); lens = panel(lp, gap=1.7, off=-1.2, t=2.8, hem=15., r=3.)
        D = [(.12, .12), (.34, .42), (.62, .78), (1., 1.)]; inl = K.on(Ff.lift(g.buffer(-9))) - Ff.n * 13; rr, rm = (23., 86.) if bulb else (r, 56.); ref = cup(inl, [(f, 1 - ((rm - f * (rm - rr)) ** 2 - rr ** 2) / (rm ** 2 - rr ** 2)) for f in np.linspace(.1, 1, 10)], ct, rr, t=1.2, ins=2.); hs = cup(inl, D, ct + unit(ct - m) * 5, r + 8, t=2.6, ins=-3.4) + tub(2 * r + 21.2, 2 * r + 14, 16, tuple(ct + unit(ct - m) * 5), tuple(unit(ct - m)))
        if bulb: nt = unit(A(-.28, 0, 1)); hs = hs.cut(tuple(nt), float(nt @ A(457, 0, 355.5)))  # stays below the flat upper side
        a = unit(m - ct); B = [(lens, mat), (ref, 'steel_chrome'), (hs, 'plastic_natural')]; part(f'shl.{id}', nm + ', {S}', B, LAM, lr=True, src='P', note=SHAPE + ' Housing depth estimated.', pg=791)
        if bulb: part('shl.bulb_h4', 'Headlamp bulb H4 60/55 W, {S}', [(rev([(0, -9), (21, -9), (21, -6), (11, -6), (11, 6), (0, 6)], tuple(ct + a * 1), tuple(a)), 'steel_zinc'), (rev([(0, 6), (8.4, 6), (8.4, 50), (6, 55), (0, 56)], tuple(ct + a * 1), tuple(a)), 'glass_clear'), (cyl(2.2, 24, tuple(ct + a * 18), tuple(a)), 'steel_chrome'), (box(26, 26, 17, tuple(ct - a * 17), a=tuple(a)), BL)], LAM, lr=True, src='M', pg=791); part('shl.lampboot', 'Headlamp rubber cover, {S}', rev([(20, -26), (24, -26), (30, -20), (r + 6, -9), (r + 6, 0), (r + 3, 0), (r + 3, -6), (22, -17), (20, -19)], tuple(ct - a * 3.2), tuple(a)), LAM, 'rubber', lr=True, src='E')
        else: part('shl.bulb_pos', 'Corner lamp bulb 5 W, {S}', [(cyl(17, 16, tuple(ct - a * 12), tuple(a)), 'plastic_grey'), (rev([(0, 0), (4.6, 0), (4.6, 17), (3, 20), (0, 21)], tuple(ct + a * 4), tuple(a)), 'glass_clear')], LAM, lr=True, src='E')
    # upper side of the headlamp housing with the arm to the front panel: light plastic, rear edge and bolt measured on photos of the owner's car
    tp = np.asarray(q['lamptop']); tp = tp[np.argsort(tp[:, 1])]; ys = np.linspace(max(tp[0][1] + 6, 330.), min(tp[-1][1] - 8, 716.), 40); f3 = np.stack([np.interp(ys, tp[:, 1], tp[:, k]) for k in range(3)], 1) - A(13, 0, 9); rr_ = A((330, 548, 380), (400, 519, 369), (457, 502, 364), (543, 457.5, 359), (565, 456, 359), (650, 453, 357), (716, 462, 359)); r3 = np.stack([np.interp(ys, rr_[:, 0], rr_[:, 1]), ys, np.interp(ys, rr_[:, 0], rr_[:, 2])], 1)
    tq = np.linspace(0, 1, 7)[:, None]; G = [f3 + (r3 - f3) * t for t in tq]; rg = [np.vstack([np.array([g[i] for g in G]), np.array([g[i] - A(0, 0, 2.6) for g in G])[::-1]]) for i in range(len(ys))]; tc = S(rings(rg)); PB = A(389.8, 586.7, 432.6)
    arm = sheet([(464, 356.6), (453, 368, 9), (434, 412, 12), (420, 430.8, 9), (376, 430.8)], 30, 3, 6, a='-y', x='x', p=(0, 587, 0)) + U([sheet([(464, 360), (456, 372, 9), (438, 415, 12), (425, 433, 6)], 2.4, 7, 6, a='-y', x='x', p=(0, 587 + k * 12, 0)) for k in (-1, 1)]) - cyl(6.8, 40, tuple(PB - A(0, 0, 20)))
    part('shl.lamptop', 'Headlamp housing, upper side with arm, {S}', main_part(tc + arm, .02), LAM, 'plastic_natural', lr=True, src='P', note='Rear edge and bolt measured on photos of your car.', pg=791); bolt('FB6x16', tuple(PB + A(0, 0, .1)), '-z', (7.9, 10.7), LAM, lr=True, n='Headlamp arm bolt', pg=791)
    # indicators in the bumper: bulb chamber in the inner third, flat reflector behind the rest
    il = indicator_()[3]; Fi = Flat(il); gi = Fi.poly(il); x0, y0, x1, y1 = gi.bounds; sg = 1 if Fi.u[1] > 0 else -1; xi = x0 if sg > 0 else x1; xs = xi + sg * .37 * (x1 - x0); g7 = gi.buffer(-4.); inn = g7 & sbox(min(xi, xs) - 5, y0, max(xi, xs), y1).buffer(0); rest = g7 & sbox(min(xs, x0 + x1 - xi) + (2.5 if sg > 0 else -5), y0, max(xs, x0 + x1 - xi) + (5 if sg > 0 else -2.5), y1)
    inl = Fi.lift(big(inn)); ni = K.nor(K.on(inl.mean(0)[None]))[0]; ci = inl.mean(0) - ni * 38; inl = inl - ni * 7; lens, rim, pl = indicator_lens()
    part('shl.indicator', 'Front indicator, {S}', [(lens, 'lens_orange'), (rim, 'plastic_black'), (cup(inl, [(.25, .45), (.75, .85), (1., 1.)], ci, 17., t=1.6, ins=1.), 'steel_chrome'), (pl, 'plastic_white')], LAM, lr=True, pg=795, **OWN)
    part('shl.bulb_ind', 'Front indicator bulb 21 W, {S}', [(cyl(16, 18, tuple(ci - ni * 13), tuple(ni)), 'brass'), (sph(17, tuple(ci + ni * 13)), 'glass_clear')], LAM, lr=True, src='M', pg=795); sc = K.on(np.array([[663.5, 685.7, 210.7]]))[0]; bolt('SC4x22', tuple(sc + Fi.n * .4), tuple(-K.nor(sc[None])[0]), (.9, 1.5), LAM, lr=True, n='Indicator screw', pg=795); ni_ = K.nor(sc[None])[0]; part('shl.indclip', 'Spring nut for the indicator screw {S}', (box(13, 13, 2, (0, 0, 0)) - cyl(3.4, 10, (0, 0, -5))).xf(frame(tuple(-ni_), None, tuple(sc + Fi.n * .4 - ni_ * 4.95))), LAM, 'steel_spring', lr=True, src='E')
    # tail lamps in the rear fenders
    tl = q['tail']; Ft = Flat(tl); gt = Ft.poly(tl); sl = Ft.d(L['tl_split']); d0, d1 = unit(sl[0] - sl[3]), unit(sl[-1] - sl[-4]); cut = LineString(np.vstack([sl[0] + d0 * 90, sl, sl[-1] + d1 * 90])); g1 = gt.buffer(-6.5, join_style=2); pc = sorted(ssplit(g1, cut).geoms, key=lambda x: -x.centroid.y); hi, lo = pc[0], pc[1]
    B = [(panel(Ft.lift(x.buffer(-.25)), gap=0., off=-.6, t=2.6, hem=13., r=2.), m) for x, m in ((hi, 'lens_orange'), (lo, 'lens_red'))]; mid = Ft.c + A(62, -26, -4); inl = Ft.lift(g1.buffer(-6)) - Ft.n * 12; B += [(cup(inl, [(.25, .35), (.7, .75), (1., 1.)], mid, 40., t=2.2, ins=1.), 'plastic_white'), (seal(Ft.lift(gt.buffer(-2.4)), 8.6, 7., off=-3.4, closed=True), 'rubber')]; part('shl.taillamp', 'Tail lamp, {S}', B, LAM, lr=True, src='P', note=SHAPE, pg=796)
    # lamp strip on the boot lid
    pt, pb, pr, tgl = c['pt'], c['pb'], c['pr'], c['tgl']; ie = L['in_end']; ie = ie if ie[0][2] > ie[-1][2] else ie[::-1]; y1, y2 = ie[0][1], ie[-1][1]; Fb = Flat(np.vstack([pt, pb])); lid = Fb.poly(np.vstack([pt, tgl, pb[::-1], pr[(pr[:, 1] < pb[0][1])][::-1] if 0 else [[pb[0][0], 0, pb[0][2]]]])); rec = Fb.poly(np.vstack([c['rec'], [[c['rec'][-1][0], -30, c['rec'][-1][2]], [c['rec'][0][0], -30, c['rec'][0][2]]]])).buffer(-7); e2 = Fb.d(ie); e2 = np.vstack([e2[0] + A(0, 60), e2, e2[-1] - A(0, 60)]); sg = 1 if (Fb.d(np.array([[-3460, 600, 500.]]))[0] - e2[4])[0] > 0 else -1; outr = Polygon(np.vstack([e2, e2[-1] + A(sg * 600, 0), e2[0] + A(sg * 600, 0)])).buffer(0)
    lampr = big(rec & outr); hole = Fb.poly(np.vstack([pr, [[pr[-1][0], -40, pr[-1][2]], [pr[0][0], -40, pr[0][2]]]])).buffer(5); gar = big(rec - outr.buffer(1.) - hole); s2 = Fb.d(L['in_split']); cut2 = LineString(np.vstack([s2[0] - unit(s2[3] - s2[0]) * 80, s2, s2[-1] + unit(s2[-1] - s2[-4]) * 80])); pc = sorted(ssplit(lampr, cut2).geoms, key=lambda x: -x.centroid.y); rv = rnd(Fb.poly(K.on(np.array([[-3447, 374, 590.], [-3442, 506, 598.], [-3450, 494, 549.], [-3452, 367, 545.]]))), 7)
    B = [(panel(Fb.lift(pc[0].buffer(-.25)), gap=0., off=-1.4, t=2.6, hem=9., r=2., holes=[(Fb.lift(rv.buffer(.5)), 4., 0.)]), 'lens_orange'), (panel(Fb.lift(pc[1].buffer(-.25)), gap=0., off=-1.4, t=2.6, hem=9., r=2.), 'lens_red'), (panel(Fb.lift(rv), gap=0., off=-1., t=2.6, hem=8., r=0.), 'lens_clear'), (panel(Fb.lift(lampr.buffer(-3)), gap=0., off=-15.6, t=1.2, hem=1.2, r=0.), 'plastic_white')]; part('shl.inlamp', 'Boot lid lamp with reversing light, {S}', B, LAM, lr=True, mot='boot', src='P', note=SHAPE, pg=797)
    gl = Fb.lift(gar); gx = gl[gl[:, 1] > .8]; i = int(np.argmax(np.linalg.norm(np.diff(np.vstack([gx, gx[:1]]), axis=0), axis=1))); gx = np.roll(gx, -i - 1, 0); gx = np.vstack([[gx[0][0], 0, gx[0][2]], gx, [gx[-1][0], 0, gx[-1][2]]]); part('shl.garnish', 'Boot lid centre garnish', [(panel(gx, gap=0., off=-1.4, t=2.6, hem=15.4, r=2., half=True), 'lens_smoke')], REA, mot='boot', **P_)
    k = K.on(np.array([[-3457, 322, 552.]]))[0]; Fk = onskin(k); part('shl.bootlock', 'Boot lock cylinder', (tub(26, 13, 6, (0, 0, -3), c=1.2) + cyl(13, 5, (0, 0, -4)) + cyl(20, 14.6, (0, 0, -17.4)) - box(1.6, 8, 4, (0, 0, 1))).xf(mirror('y') @ Fk), REA, 'steel_black', mot='boot', src='P')
    F_ = BM.bumper().F; st = np.linspace(405, 800, 66); sec = [(-16., -2.7), (-4., -2.7), (-4., 3.8), (-16., 3.8)]; part('shl.lampseal', 'Seal behind the gap below the headlamp, {S}', S(rings([BM.at(np.full(4, u), np.array([float(F_[0](u)) + x for x, _ in sec]), np.array([float(F_[1](u)) + 2.6 + z for _, z in sec])) for u in st])), LAM, 'rubber', lr=True, src='E', note='The photos show a closed dark line here. Shape estimated.')


def grille(c):
    """radiator grille of the 1994-96 front: one thin and four wide bars with a groove.  Heights of the bars, ribs and emblem solved from the owner's photos"""
    K = skin(); L = K.L; gl, hf = c['q']['gopen']; hf = hf if abs(hf[0][1]) < abs(hf[-1][1]) else hf[::-1]; ys = np.linspace(0, 372, 40); B = []
    op = np.vstack([np.c_[gl[:, 1], gl[:, 2]], np.c_[hf[::-1, 1], hf[::-1, 2] - 5]]); op = Polygon(np.vstack([op, op[::-1] * [-1, 1]])).buffer(0); rim_ = ext(np.array(big(op.buffer(1.52)).simplify(.02).exterior.coords)[:-1], 400, (400, 0, 0), 'x', x='y'); op = big(op.buffer(-1.6)).simplify(.03); clip = ext(np.array(op.exterior.coords)[:-1], 400, (400, 0, 0), 'x', x='y')
    wide = [(-1.6, -3.9), (0, -3.2), (.5, -2.2), (.5, -1.), (-.6, 0), (.5, 1.), (.5, 2.2), (0, 3.2), (-1.8, 4.1), (-25, 8.6), (-26.4, 7.6), (-25.4, 6.4), (-4.2, 1.9), (-3.6, -3.5)]; thin = [(-1.2, -1.9), (0, -1.1), (.2, 0), (0, 1.1), (-1.4, 2.), (-22, 5.6), (-23, 4.7), (-22, 3.6), (-3.4, .2), (-3., -1.7)]
    for z0, hx in ((390.3, thin), (377.2, wide), (361.8, wide), (345.7, wide), (331.2, wide)): z = z0 + 1.7 * (ys / 190.) ** 2; X = K.front(ys, z); ok = ~np.isnan(X[:, 0]); B.append(sect(mirr(X[ok] - A(6., 0, 0)), hx))
    ribs = []
    for y in (-211, -104, 104, 211): ribs.append(box(13, 2.4, 160, (K.front(np.array([abs(y)]), np.array([350.]))[0][0] - 28.5, y, 350)))  # set far back: only faint ticks in the photos
    F = onskin((735, 0, 359)); G = F.copy(); G[:3, 3] += F[:3, 2] * 6.1; F[:3, 3] += F[:3, 2] * -3.; t = np.linspace(0, 2 * pi, 72, endpoint=False); base = ext([(39.5 * math.cos(x), 32.5 * math.sin(x)) for x in t], 5.4, (0, 0, -1.2)).xf(F) + ext([(35 * math.cos(x), 28 * math.sin(x)) for x in t], 7.2, (0, 0, -1.2)).xf(F)
    part('shl.grille', 'Radiator grille', (U(B) & clip) + (U(ribs) & rim_) + base, FRO, 'plastic_black', **OWN); part('shl.emblem_f', 'Front emblem', emblem(67, 53.5, G), TRI, 'steel_chrome', **OWN)


def lowgrille():
    """insert in the lower opening: two deep, almost level blades, the lower lip and two ribs.  Depth of the blades from the view into the slots at three camera heights"""
    yl = BM.GY - .4; ys = np.linspace(-yl, yl, 61); cv = lambda *p: (lambda q: BM.make_smoothing_spline(np.r_[-q[:0:-1, 0], q[:, 0]], np.r_[q[:0:-1, 1], q[:, 1]], lam=2e4)(ys))(np.array(p, float)); th = np.linspace(pi / 2, -pi / 2, 11); B = []
    x1 = cv((0, 785), (52, 784), (103, 780.5), (154, 775.5), (203, 769.5), (249, 764.5), (291, 760), (333, 755.5), (380, 748.5)); x2 = cv((0, 790), (49, 788), (100, 784), (149, 777.5), (196, 771.5), (243, 765.5), (289, 760), (337, 754.5), (380, 749)); x3 = cv((0, 790), (58, 787), (109, 782), (159, 777), (206, 771.5), (250, 765.5), (293, 759), (337, 752.5), (380, 748.6))
    z1, z2 = 103. + 5. * (ys / 380.) ** 2, 51.6 + 2.4 * (ys / 380.) ** 4  # height of the nose; radius 3.6, top face rises 6 mm over a depth of 62 mm
    for X, z in ((x1, z1), (x2, z2)): B.append(lofted_([np.array([(x - 3.6 + 3.6 * math.cos(a), h + 3.6 * math.sin(a)) for a in th] + [(x - 9, h - 2.6), (x - 20, h - .3), (x - 62, h + 5.6), (x - 62, h + 8.4), (x - 20, h + 4.6)]) for x, h in zip(X, z)], ys))
    m = 9; L_ = []; dz = BM.LOW + 40.  # lip: top face rises to the rear, front rounds under to the lower edge like the bumper cover beside it
    for x in x3: o = [(x - 72, 17.5), (x - 58, 18.2), (x - 42, 14.5), (x - 24, 5.5), (x - 11, -1.2)] + [(x - 5.5 + 5.5 * math.cos(a), -7.5 + 5.5 * math.sin(a)) for a in np.linspace(1.9, 0, 7)] + [(x - 24. * (1 - math.cos(a)), -8.5 - 31.5 * math.sin(a)) for a in np.linspace(.12, pi / 2, m)] + [(x - 50, -38.6), (x - 74, -37.4)]; o = np.array(o) + [0, dz]; t = np.gradient(o, axis=0); t /= np.linalg.norm(t, axis=1)[:, None]; i = o + np.c_[t[:, 1], -t[:, 0]] * 2.8; L_.append(np.vstack([o, i[::-1]]))
    B.append(lofted_(L_, ys)); caps = [tuple(p) for p in L_[-1][:len(L_[-1]) // 2]]; caps = caps if area2(np.array(caps)) > 0 else caps[::-1]; rib = lambda y, X, zb, zt, dx: box(50, 2.6, zt - zb, (float(np.interp(y, ys, X)) - 34 - dx, y, (zb + zt) / 2)); zi = lambda y, z: float(np.interp(y, ys, z))
    for s in (-1, 1): y = s * 117.; B += [rib(y, x1, zi(y, z2) + 5.2, zi(y, z1) + .4, 2.), rib(y, x3, 9.5 + dz, zi(y, z2) + .4, 4.), ext([(float(x3[-1]) - a, z) for a, z in ((54, 0), (6, 0), (6, 117), (54, 117))], 2.4, (0, s * yl if s > 0 else -yl + 2.4, 0), '-y', x='x'), ext(caps, 2.4, (0, s * yl if s > 0 else -yl + 2.4, 0), '-y', x='x')]
    part('shl.lowgrille', 'Front bumper lower grille', U(B) - cyl(70, 260, (654, 388, -60)), FRO, 'body_paint', **OWN)


def lofted_(L, ys): q = [np.c_[p[:, 0], np.full(len(p), y), p[:, 1]] for p, y in zip(L, ys)]; s = S(rings(q)); return s if s.m.volume() > 0 else S(rings([x[::-1] for x in q]))


def plate_front():
    """520 x 110 plate in a plastic holder on the bumper face; position solved from three photos"""
    W, H = 524., 134.; xz = 802.; Fp = np.eye(4); Fp[:3, :3] = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]]); Fp[:3, 3] = (xz, 0, 193.2); rr = lambda w, h, r, y=0.: [(-w / 2, y - h / 2, r), (w / 2, y - h / 2, r), (w / 2, y + h / 2, r), (-w / 2, y + h / 2, r)]; K = skin(); back = lambda y: float(K.front(np.array([abs(y)]), np.array([215.]))[0, 0])
    hold = ext(rr(W, H, 7), 3, (0, 0, -7.4)).xf(Fp) + (ext(rr(W, H, 7), 4.6, (0, 0, -4.6)) - ext(rr(520.8, 110.8, 6, 8.6), 3., (0, 0, -4.7)) - ext(rr(516.4, 106.4, 5, 8.6), 9, (0, 0, -5.))).xf(Fp) + U([cyl(16, xz - 7. - back(y) + .3, (back(y) - .3, y, 215), 'x') for y in (-150, 150)])
    part('shl.plate_f', 'Number plate 520 x 110 with holder', [(hold, 'plastic_black'), (ext(rr(520, 110, 6, 8.6), 1.2, (0, 0, -3.)).xf(Fp), 'plate_white'), (slab(word('mazda 323', 64, 9.5, slant=0), .5, Fp @ T(0, 8.6, -1.8)), 'plastic_black')], TRI, **OWN)


def foglamps():
    """rectangular fog lamp behind the pocket of the bumper.  Glass measured, housing depth estimated"""
    c = A(*BM.LENS['c']); a = math.radians(BM.LENS['yaw']); n, t = A(math.cos(a), math.sin(a), 0), A(-math.sin(a), math.cos(a), 0); F = frame(tuple(n), tuple(t), tuple(c)); w, h = BM.LENS['w'] / 2, BM.LENS['h'] / 2; u = np.linspace(0, 2 * pi, 72, endpoint=False); sg = lambda v, e: np.sign(v) * np.abs(v) ** e
    lay = lambda z, k, e=2 / 5.5, q=0.: np.c_[(w * k - q) * sg(np.cos(u), e), (h * k - q) * sg(np.sin(u), e), np.full(72, float(z))]; L_ = lambda *l: (lambda s: s if s.m.volume() > 0 else S(rings([x[::-1] for x in l])))(S(rings(list(l))))
    glass = L_(lay(-3, 1), lay(1.6, 1), lay(3.6, .972), lay(5, .90), lay(6, .70), lay(6.5, .36), lay(6.6, .1)) - L_(lay(-6, 1, q=2.8), lay(-.6, 1, q=2.8), lay(1.4, .96, q=2.8), lay(2.7, .87, q=2.8), lay(3.5, .66, q=2.8), lay(3.9, .33, q=2.8), lay(4., .1))
    hs = L_(lay(-3.4, 1.015), lay(-24, .985), lay(-42, .80, 2 / 4), lay(-56, .52, 2 / 2.6), lay(-60, .44, 1.)) - L_(lay(-1, .985), lay(-24, .955), lay(-41, .77, 2 / 4), lay(-54, .49, 2 / 2.6), lay(-70, .2, 1.)); ref = L_(lay(-4, .955), lay(-24, .92), lay(-40, .70, 2 / 4), lay(-50, .40, 2 / 2.6), lay(-52, .24, 1.)) - L_(lay(-3, .935), lay(-24, .90), lay(-39, .68, 2 / 4), lay(-48.6, .38, 2 / 2.6), lay(-60, .10, 1.))
    br = ext([rrect(2 * w + 16.7, 2 * h + 21.2, 21.6, 2.75, -2.), rrect(2 * w * .995, 2 * h * .995, 20)], 2.4, (0, 0, -18.)); br = br + ext([rrect(2 * w * 1.0 + 12, 2 * h + 12, 24), rrect(2 * w * .995, 2 * h * .995, 20)], 6, (0, 0, -22.))
    part('shl.foglamp', 'Front fog lamp, {S}', [(glass.xf(F), 'lens_flute'), (ref.xf(F), 'steel_chrome'), (hs.xf(F) + br.xf(F), 'plastic_black')], LAM, lr=True, src='P', note='Glass 153 x 90 mm, measured on photos of your car (about ±3 mm). Housing, bulb and bracket are estimated.')
    part('shl.bulb_fog', 'Fog lamp bulb and rubber cover, {S}', [(cyl(9.5, 24, (0, 0, -46)).xf(F), 'glass_clear'), ((cyl(17, 15, (0, 0, -61)) + cyl(40, 1.2, (0, 0, -61.2))).xf(F), 'steel_zinc'), (rev([(0, -78.4), (12, -78.4), (16, -74.4), (22, -66.4), (34, -63), (34, -60.4), (31, -60.4), (31, -61.4), (20, -64.4), (14, -72.4), (0, -74.4)]).xf(F), 'rubber')], LAM, lr=True, src='E')


def glazing(c):
    K = skin(); L = K.L; q = c['q']; cw = L['cowl']; cw = cw if abs(cw[0][1]) < 5 else cw[::-1]; ws = L['ws_side']; ws = ws if ws[0][2] < ws[-1][2] else ws[::-1]; wt = L['ws_top']; wt = wt if abs(wt[0][1]) < 5 else wt[::-1]
    up = K.on(cw * [1, .97, 1] + A(-58, 0, 34)); sd = part_of(ws, up[-1], ws[-1]); up[-1] = sd[0]; up[0, 1] = 0; wl = chain(up, sd, wt[::-1])
    part('shl.windscreen', 'Windscreen, laminated 5.4 mm', panel(wl, gap=5., hem=5.4, t=5.4, off=-3., r=26., half=True), GLA, 'glass_tint', **P_)
    F = Flat(wl); gw = F.poly(np.vstack([wl, wl[::-1] * [1, -1, 1]])); hol = F.lift(big(gw.buffer(-34)).buffer(-22).buffer(22)); hh = hol[hol[:, 1] > 2]; i = int(np.argmax(np.linalg.norm(np.diff(np.vstack([hh, hh[:1]]), axis=0), axis=1))); hh = np.roll(hh, -i - 1, 0); hh = np.vstack([[hh[0][0], 0, hh[0][2]], hh, [hh[-1][0], 0, hh[-1][2]]])
    part('shl.frit_f', 'Windscreen black border', panel(wl, gap=6., hem=.5, t=.5, fold=.12, off=-8.5, r=26., half=True, holes=[(hh, .5, 0.)]), GLA, 'plastic_black', **P_); part('shl.wsmould', 'Windscreen moulding', seal(chain(sd, wt[::-1]), 9., 5., off=-1., half=True, side=0.), TRI, 'rubber', **P_)
    low = chain(cw, part_of(ws, cw[-1], up[-1]), up[::-1]); cg = panel(low, gap=2., off=-15., t=2.4, hem=9., r=8., half=True); part('shl.cowlgrille', 'Cowl grille', cg - [box(96, 14, 80, (-392, y, 632), r=3) for y in (-685, 685)] - [cyl(24, 40, tuple(A(*p_) + A(*w_) * 0), tuple(w_)) for p_, w_ in (wiper_shaft(n_) for n_ in ('driver', 'passenger'))], TRI, 'plastic_black', src='P', note=SHAPE, pg=705)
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
    nz = K.on(np.array([[-62, 147.5, 622.]]))[0]; F = onskin(nz, (1, 0, 0)); part('shl.nozzle', 'Washer nozzle, {S}', rev([(0, -1), (8.4, -1), (8.4, 1.6), (7.2, 4), (4.4, 5.6), (0, 6)]).xf(F) + cyl(5, 30, tuple(nz), (0, 0, -1)), TRI, BL, lr=True, mot='hood', **OWN)
    ft = K.on(np.array([[-1173, 552.6, 1053.6]]))[0]; F = onskin(ft, (1, 0, 0)); d = A(-.813, -.116, .571); e = ft + d * 320
    part('shl.antenna', 'Pillar antenna, pulled out', [(Cast((-16, -26, -4), (16, 26, 12), 1.).box(18, 40, 12, (0, 0, 1), 6).mesh().xf(F) + pipe([tuple(ft + F[:3, 2] * 3), tuple(ft + F[:3, 2] * 9 + d * 12), tuple(ft + F[:3, 2] * 6 + d * 30)], 8., Rb=10), BL), (cyl(3.2, 296, tuple(ft + F[:3, 2] * 6 + d * 24), tuple(d)), 'steel_chrome'), (sph(6., tuple(e + F[:3, 2] * 6)), BL)], TRI, **OWN)
    F = onskin(K.top(np.array([-2160.]), np.array([70.]))[0], (1, 0, 0)); part('shl.antenna_r', 'Roof antenna, short', rev([(0, .05), (17, .05), (17, 1.5), (14, 5), (8, 9), (5.2, 15), (4.2, 30), (4., 46), (2.5, 48.5), (0, 48.5)]).xf(F), TRI, BL, src='P', note='Added later on this car; position good to a few centimetres.')
    FR = lambda p: onskin(p)  # no emblem on the boot lid: it is missing on this car
    F = FR((-3466, 383, 396)); part('shl.badge323', 'Badge "323"', slab(word('323', 24, 5.2), 2.6, F @ T(0, 0, -.4)), TRI, 'steel_chrome', mot='boot', src='P'); F = mirror('y') @ FR((-3466, 372, 396)) @ np.diag([-1., 1, 1, 1]); part('shl.badgemz', 'Badge "mazda"', slab(word('mazda', 30, 4.2), 2.4, F @ T(0, 0, -.4)), TRI, 'steel_chrome', mot='boot', src='P')
    # wipers, parked for a left-hand-drive car (both point to the right side)
    def wip(who):
        y0, a, bl = WIPER[who]; bl = np.array(sorted(bl), float); q = np.polyfit(bl[:, 0], bl[:, 1], 2); ys = np.linspace(bl[0, 0], bl[-1, 0], 18); B = lambda h, y=ys: [tuple(glass_at(y_, float(np.polyval(q, y_)), h)) for y_ in y]; w = A(*wiper_shaft(who)[1]); base = A(*glass_at(y0, 30, -14))
        return pipe([tuple(glass_at(*p)) for p in a], 9, Rb=60, n=10) + cyl(24, 12, tuple(base), tuple(-w), c=2), pipe(B(8.), 7, Rb=300, n=8), pipe(B(3.), 5.4, Rb=300, n=8), B
    for n in ('driver', 'passenger'):
        arm, blade, lip, B = wip(n); ps, wd = wiper_shaft(n); bod = [(arm, 'steel_black'), (blade, 'steel_black'), (lip, 'rubber')]
        if n == 'driver':  # small spoiler on the arm
            y_ = np.linspace(102, 264, 9); lo = np.array([glass_at(a_, 20, 17.6) for a_ in y_]); hi = np.array([glass_at(a_ + e_, 70, 17.6) for a_, e_ in zip(y_, np.linspace(7, -7, 9))]); t_ = A(.9, 0, 1.3); bod.append((lofted_y([np.array([l, h_, h_ + t_, l + t_]) for l, h_ in zip(lo, hi)]), 'plastic_black'))
        part(f'shl.wiper_{n}', f'Wiper arm and blade, {n} side', bod, TRI, **OWN); bolt('N8b', tuple(ps), tuple(wd), (16, 19), TRI, n='Wiper arm nut', pg=821)
        part(f'shl.wipershaft_{n}', f'Wiper shaft and bearing, {n} side', [(cyl(8, 102, tuple(ps - wd * 6), tuple(wd)), 'steel'), (tub(20, 8.4, 66, tuple(ps + wd * 18), tuple(wd)) + tub(40, 8.4, 3, tuple(ps + wd * 43), tuple(wd)), 'alu_cast')], TRI, mot='body', src='E', pg=[705])
    # mud flaps (outline of the visible part from the owner's photos)
    part('shl.mudflap_f', 'Front mud flap, {S}', ext(prof([(688, 62), (828, 62, 8), (833, 0), (830, -108, 16), (736, -128, 14), (700, -70, 20)])[0], 4., (-358, 0, 0), '-x', x='y'), TRI, BL, lr=True, **OWN)
    part('shl.mudflap_r', 'Rear mud flap, {S}', ext(prof([(648, 58), (752, 76), (793, 76, 4), (800, 40), (799, -70, 14), (655, -96, 14)])[0], 4., (-2922, 0, 0), '-x', x='y'), TRI, BL, lr=True, **OWN)


def lofted_y(L): s = S(rings(L)); return s if s.m.volume() > 0 else S(rings([x[::-1] for x in L]))

if __name__ == '__main__':
    import time, sys; t = time.time(); build(); print(len(REG.parts), 'parts', sum(b[0].m.num_tri() for p in REG.parts for b in p['bodies']), 'tris', round(time.time() - t, 1), 's')
    if len(sys.argv) > 1: import preview; T_, C_, I_ = preview.gather(REG.parts, REG.bolts); preview.render(T_, C_, I_, eval(sys.argv[2]), size=eval(sys.argv[3]) if len(sys.argv) > 3 else (900, 560), out=sys.argv[1], cols=2, ao=6)
