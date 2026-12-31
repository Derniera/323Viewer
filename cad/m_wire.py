"""simplified engine wiring: main harness from the firewall with a plug on every sensor of the engine; wiper motor and link; washer hose.
Plug positions belong to the sensors, the course of the cables in between is a sensible guess (the manual shows no harness drawing)."""
import numpy as np, layout as L, m_intake as mi, m_timing as mt, m_manifold as mm, m_gearbox as mg
from core import *; from math import pi
SW, SP_, SH = 'Electrical/Engine wiring', 'Electrical/Wiper and washer', 'Cooling/Hoses and reservoir'
e = lambda *p: A(*L.e2v(*p)); ed = lambda *d: unit(A(*L.e2d(*d))); C, PL, GR, RED, WH, YE, GN, TIES, BL = [[] for _ in range(9)]  # cables, plugs and single wires by colour, ties


def W(n, pts, D=6.5, a=2, b=2, pin=False):
    """one branch of the harness"""
    r = route('ele.harness.' + n, [tuple(map(float, p)) for p in pts], D, a, b, pin=pin); C.append(pipe(r, D, sp=True)); return r


def plug(p, d, w=15, h=12, l=19, x=None, to=None, D=6.5, grey=False):
    """plug on a socket: p = middle of the socket opening, d = direction away from the sensor; returns the first two points of its cable"""
    d = unit(A(*d)); x = x if x is not None else (0, 0, 1) if abs(d[2]) < .9 else (1, 0, 0); x = unit(A(*x) - d * float(A(*x) @ d)); y = np.cross(d, x)
    b = ext([[(-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2)]], l, tuple(p + d * .05), tuple(d), x=tuple(x)) + box(w * .5, 3, l * .7, tuple(p + d * (l * .4) + y * (h / 2 + .8)), a=tuple(d), x=tuple(x)) + cyl(D + 3.4, 7, tuple(p + d * (l - 1)), tuple(d), c=1)
    (GR if grey else PL).append(b); return [tuple(p + d * (l + 3)), tuple(p + d * (l + 15))]


def node(p, t, D=20):
    """taped branch point; t = direction of the main cable"""
    p, t = A(*p), unit(A(*t)); PL.append(cyl(D, 26, tuple(p - t * 13), tuple(t), c=3)); return p, t


def join(N, s=1):
    """last two points of a cable that ends in a branch point: s = +1 arrives from ahead, -1 from behind"""
    p, t = N; return [tuple(p + t * s * 26), tuple(p + t * s * 6)]


def build():
    import m_head as mh, m_cooling as mc
    nf = unit(A(1, 0, -.352)); mv = lambda *p: tuple(float(v) for v in L.mv(*p)); T_ = lambda q: [tuple(map(float, p)) for p in q]
    # ---- engine loom: through the firewall behind the intake manifold, ribbed tube to the right, below the manifold to the belt end and along the block to the gearbox end (visible parts measured on photos of the owner's car)
    G = A(L.fw(L.LOOM_Z) + 5, L.LOOM_Y, L.LOOM_Z); NV = node(mv(48, -196, 272), (.1, -1, 0), 17); NL = node(mv(26, -90, 252), (.02, -1, 0), 17); NR = node(mv(24, 14, 246), (.05, -1, .02), 18); NA = node(mv(62, 100, 299), (1, .1, 0), 20); NB = node(mv(152, 110, 298), (1, 0, -.05), 18)
    pv_, tv = NV; pl, tl = NL; pr, tr = NR; pa, ta = NA; pb, tb = NB
    tb2 = [(-148, -251, 292), (-136, -253, 285), (-120, -250, 279)]; L.OWNP.extend(tb2)  # lower end in photo 7
    tb_ = [tuple(G + nf * .1), tuple(G + nf * 16), (-242, -5, 322), (-221, -11, 338), (-201, -18, 352), (-187, -23, 359.5), *L.own('loom.tube', 0, 0, 16), *tb2]
    tp = np.array(spline(W('main', [*tb_, (-84, -240, 270), (-40, -220, 266), *join(NV)], 16), 4)); st = np.r_[0, np.cumsum(np.linalg.norm(np.diff(tp, axis=0), axis=1))]; P_ = lambda t: A(*[np.interp(t, st, tp[:, k]) for k in range(3)]); s1 = float(st[np.linalg.norm(tp - A(-120, -250, 279), axis=1).argmin()])
    RB = [(P_(t), unit(P_(t + 1.5) - P_(t - 1.5))) for t in np.arange(float(st[np.linalg.norm(tp - A(-175, -30, 361), axis=1).argmin()]), s1, 4.4)]; part('ele.loomtube', 'Ribbed tube of the engine wiring', U([tub(23, 18, 2.6, tuple(p - d * 1.3), tuple(d)) for p, d in RB]) + pipe([tuple(p) for p, d in RB[::3]], 19.8, 16.1, sp=True), SW, 'plastic_black', mot='body', src='P', note='Behind the intake manifold. Course measured on photos of your car.')
    W('rear3', [pl, pl + tl * 16, pv_ - tv * 16, pv_], 12); W('rear2', [pr, pr + tr * 16, pl - tl * 16, pl], 12); W('rear', [pa, pa + ta * 14, mv(84, 84, 296), mv(44, 52, 276), pr - tr * 16, pr], 12, 2, 2); W('front', [pa, pa + ta * 18, pb - tb * 18, pb], 12)
    # ---- gearbox end of the head: two-part plug of the injector loom on its bracket, throttle sensor, idle valve
    c1, c2 = A(158.3, 113.4, 402.1), A(204.4, 122.7, 394.9); cd = unit(c2 - c1); cx = unit(A(0, 1, .2) - cd * float(A(0, 1, .2) @ cd)); cu = np.cross(cd, cx); NI = node(c1 - cd * 40 + A(0, 0, 2), cd, 15)
    PL.append(box(31, 19, 34, tuple(c1 + cd * 15), 2, a=tuple(cd), x=tuple(cx)) + box(25, 15, 30, tuple(c1 + cd * 45), 2, a=tuple(cd), x=tuple(cx)) + U([box(5, 9, 24, tuple(c1 + cd * 18 + cx * k * 17), 1, a=tuple(cd), x=tuple(cx)) for k in (-1, 1)]) + box(12, 3, 26, tuple(c1 + cd * 20 + cu * 10.6), 1, a=tuple(cd), x=tuple(cx)))
    for k, (u, v, m) in enumerate(((-9, 2, YE), (-3, 4, YE), (4, 3, YE), (9, 0, GN), (1, -4, WH))): m.append(pipe([tuple(NI[0] + cd * 9 + cx * u * .4 + cu * v * .4), tuple(NI[0] + cd * 22 + cx * u + cu * (v + 5)), tuple(c1 + cd * 1 + cx * u + cu * v)], 2.4, sp=True))
    cv = lambda *p: A(*L.e2v(*mi.ce(*p))); cdv = lambda *v: unit(A(*L.e2d(*mi.dce(*v)))); TO = mi.TPSF[:3, 3]; plug(tuple(cv(*(TO + A(-14.5, 28.5, 12)))), tuple(cdv(0, 1, 0)), 34, 15, 14.5, x=tuple(cdv(0, 0, 1)), D=1)
    for k, m in ((-1.3, WH), (-.45, RED), (.4, GN), (1.3, WH)): a_ = cv(*(TO + A(-14.5, 42, 12 + 8 * k))); m.append(pipe([tuple(a_), tuple(a_ + A(0, 8, -.5)), (-43.6 + k, 126.5 + k, 455 + 2 * k), (-45 + k, 130.4 + k * .8, 436)], 2.4, sp=True))
    W('tps', [(-45, 130.4, 441), (-45, 131.5, 430), (-44, 137, 414), (-37, 150, 405), (-23, 166, 399), (-7, 179, 392), (10, 184, 380), (28, 181, 362), (44, 171, 336), (54, 164, 308), (62, 146, 297), *join(NA, -1)], 8)  # plug, wires and sleeve: photos 5, 6, 13, 14
    bp, bd_ = mi.BACP; q = plug(tuple(cv(*(bp + bd_ * 12))), tuple(cdv(*bd_)), 17, 15, x=tuple(cdv(1, 0, 0))); W('iac', [q[0], tuple(A(*q[0]) + A(6, 1.5, 3)), (100, 130, 408), tuple(NI[0] + A(-3, 14, 1)), tuple(NI[0] + A(0, 4, 0))], 6)
    q = [e(-163.6, 197, 311), e(-169.5, 211, 321)]; W('inj', [q[0], q[1], (91, 84, 418), *join(NI, -1)], 9)
    NT = node((286, 105, 404), (.62, -.12, -.5), 15); NC = node(c2 + cd * 34 + A(0, 0, -1), cd, 13); W('conn', [c2 + cd * 2, c2 + cd * 14, *join(NC, -1)], 9); W('conn2', [NC[0], NC[0] + cd * 16, *join(NT, -1)], 9); W('conn3', [NT[0], NT[0] + NT[1] * 18, (300, 104, 366), (262, 106, 326), *join(NB)], 9)
    part('ele.connbracket', 'Bracket of the injector wiring plug', sheet([(-1.2, -36), (-1.2, 0), (54, 0)], 24, 2.4, 4, a='x', x='y', p=(-68, 202, 318)).xf(L.ENGINE) + hexa(10, 5, (-62.2, 227.4, 311.9)).xf(L.ENGINE) - cyl(8.6, 40, tuple(e(-68, 190, 296)), tuple(ed(0, 1, 0)), lab='M8') - cyl(6.8, 40, tuple(e(-62.2, 227.4, 300)), tuple(ed(0, 0, 1)), lab='M6'), SW, 'steel_zinc', mot='eng', src='P/E', note='Place read from photos of your car, shape simplified.')
    bolt('FB8x16', tuple(e(-68, 202.1, 296)), tuple(ed(0, -1, 0)), (19, 25), SW, 'eng', n='Plug bracket bolt'); bolt('FB6x12', tuple(e(-62.2, 227.4, 319.3)), tuple(ed(0, 0, -1)), (7.9, 10.7), SW, 'eng', n='Plug clip bolt')
    # distributor: wide plug, taped loop back over the end of the head
    q = plug(e(mh.CX - 12, mh.YR + 75, mh.CZ + 31), ed(0, -1, 0), 40, 17, 31, x=tuple(ed(1, 0, 0)), D=9); W('dist', [*q, *L.own('loom.distA', 14, 0, 18), *join(NT, -1)], 10)
    W('arch', [NC[0], NC[0] + cd * 10 + A(0, 3, 6), *L.own('loom.dist2', 6, 0, 16), (300, 178, 414), (288, 186, 366), (266, 168, 322), (255, 142, 301), (246, 118, 294.5), join(NB)[1]], 9)
    # sensors on the gearbox and in the exhaust, coolant temperature sensor
    pe = e(-45, 199, 285); de = ed(0, 1, 0); q = plug(pe + de * 25, de, 13, 11, 16); W('ect', [*q, tuple(A(*q[1]) + A(18, 13, -3)), tuple(A(*q[1]) + A(37, 22, -14)), (251, 134, 324), (230, 118, 302), join(NB, -1)[1]], 5.5, 2, 2)
    q = plug(e(60, 277.6, 218), ed(-1, 0, 0), 19, 14, 18, grey=True); W('o2', [*q, mv(206, 140, 286), *join(NB)])
    FR_ = frame('z', None, (36, mg.Y(196), 62)); p = e(*(FR_ @ A(30, 0, 70, 1))[:3]); d = unit(e(*(FR_ @ A(34, 0, 74, 1))[:3]) - p); W('rev', [p + d * .05, p + d * 14, (326, 214, 262), (300, 186, 276), (262, 160, 292), *join(NB)], 6)
    q = plug(e(-172.6, mg.Y(136), 56), ed(1, 0, 0), 14, 12, 17); W('vss', [*q, mv(52, 190, 190), mv(70, 170, 250), mv(80, 130, 288), *join(NA)], 6)
    # ribbed tube beside and below the brake cylinder: link between the body loom and the engine loom (photos 10, 11, 13; a loom lies in the same place on another 1.8)
    bl = [(-82, 288, 288.5), (-68, 278, 301.5), (-52, 270, 320), (-32, 265.5, 335), (-12, 261, 345), (-1, 256, 341), (1, 250, 328), (1, 245, 305)]; L.OWNP.extend(bl)
    vq = np.array(spline(W('link', [*join(NA, -1)[::-1], (40, 120, 284), (4, 148, 270), (-30, 178, 257), (-45, 200, 256), (-43, 216, 258.5), (-31, 227, 267), (-16, 236, 280), (-4, 242, 292), *bl[::-1], (-84, 297, 279), (-97, 312, 268), (-112, 350, 270), (-121, 404, 288), (-121, 446, 306), (-117, 478, 322)], 8), 4)); vt = np.r_[0, np.cumsum(np.linalg.norm(np.diff(vq, axis=0), axis=1))]; vP = lambda t: A(*[np.interp(t, vt, vq[:, k]) for k in range(3)]); vn = lambda p: float(vt[np.linalg.norm(vq - A(*p), axis=1).argmin()]); VB = [(vP(t), unit(vP(t + 1.5) - vP(t - 1.5))) for t in np.arange(vn((-43, 205, 262)), vn((-84, 297, 279)), 4.2)]
    part('ele.loomtube3', 'Ribbed tube beside the brake cylinder', U([tub(14.4, 10.6, 2.4, tuple(p - d * 1.2), tuple(d)) for p, d in VB]) + pipe([tuple(p) for p, d in VB[::3]], 12, 8.1, sp=True), SW, 'plastic_black', mot='body', src='P/E', note='Links the wiring of the body with that of the engine. The part beside the brake cylinder is measured on photos 10, 11 and 13 of your car (depth about 15 mm uncertain), the rest follows a loom that lies there on another 1.8.')
    CA = A(*L.ABSU); q = plug(CA + A(-64.05, 20, -10), (-1, 0, 0), 19, 18, 15, x=(0, 1, 0), D=7); q2 = plug(CA + A(-57.05, -8, -16), (-1, 0, 0), 13, 11, 13, x=(0, 1, 0), D=5); W('abs2', [*q2, (-144, 352, 150), (-141, 340, 163)], 5)
    W('abs', [*q, (-153, 380, 152), (-147, 362, 172), (-130, 352, 212), (-117, 353, 256), (-118, 385, 283), (-122, 420, 294), (-124, 446, 304), (-119, 474, 319)], 7)
    # VICS and PRC valves (and the third one): from the rear cable
    FS = mi.SVF; vd_ = -FS[:3, 1]; vp = lambda k, *a: tuple(float(v) for v in (FS @ A(*a, 1))[:3] - A(0, 0, 0) * k)
    pw = [(84, -403, 408), (90, -412, 414), (101, -416, 425), (105, -414, 434), (98, -409, 436), (90, -402, 432), (81.5, -386, 424.5), (73.8, -371, 414), (67, -353, 402)]; L.OWNP.extend(pw[1:])  # taped loop at the upper valve: photos 4, 8, 14
    for k, n in enumerate(('prc', 'vics', 'egr')):
        q = plug(vp(k, 0, -38.6, -26 * k), tuple(vd_), 14, 13, 13, x=tuple(FS[:3, 2]), D=5)
        if k == 0: W(n, [q[0], *pw, (60.5, -349, 399.5), (57.5, -341.5, 391.5), (57, -334.5, 386), (57, -327, 383.2), (56.4, -317, 375.6), (52, -305, 361), (47, -298, 346), (47, -294.5, 327), (54, -288, 307), (63, -281, 297), (71, -272, 289), (79, -262, 281), *join(NV)], 9.5, pin=True)  # squeezed between two vacuum hoses
        else: W(n, [*q, tuple(A(*q[1]) + A(-8, -5, -14)), tuple(A(*q[1]) + A(-18, 12, -34 + 14 * k)), (52, -322, 380 - 14 * k), (52 + 6 * k, -300, 324 + 6 * k), (60 + 7 * k, -281, 302 + 6 * k), (70 + 6 * k, -262, 285 + 6 * k), *join(NV)], 5)
    # rear: starter, oil pressure switch, alternator
    S_ = lambda *a: e(*(mm.STF @ A(*a, 1))[:3]); sd = ed(*mm.STF[:3, 2]); q = plug(S_(67.1, -26, 90), ed(*mm.STF[:3, 0]), 9, 7, 12, x=tuple(sd), D=5); W('start', [*q, mv(54, -20, 268), *join(NR)], 5)
    oc = e(-130, 27, 100); od = ed(-1, 0, 0); PL.append(cyl(12, 14, tuple(oc), tuple(od), c=1) - cyl(8.2, 6.2, tuple(oc - od * .1), tuple(od))); W('oil', [oc + od * 13, oc + od * 24, mv(22, -106, 212), *join(NL)], 5)
    FA = frame('-y', 'x', (mt.ALT[0], mt.Y1 + 9, mt.ALT[1])); a_ = lambda *k: e(*(FA @ A(*k, 1))[:3]); ad = ed(*(-FA[:3, 2])); q = plug(a_(40, 22, -129), ad, 20, 13, 17, D=6); W('alt', [*q, mv(58, -232, 240), *join(NV)], 6)
    sp = a_(-20, 40, -136); RED.append(cyl(14, 17, tuple(sp - ad * 14), tuple(ad), c=2) - cyl(6.05, 14.2, tuple(sp - ad * 14.2), tuple(ad))); W('altb', [sp + ad * 2.6, sp + ad * 16, mv(24, -226, 262), *join(NV)], 7.5)
    part('ele.ect', 'Coolant temperature sensor', [(hexa(19, 9, tuple(pe + de * 1.2), tuple(de)) + cyl(12, 22, tuple(pe - de * 20), tuple(de)) + tub(18, 12.2, 1.2, tuple(pe), tuple(de)), 'brass'), (cyl(15, 15, tuple(pe + de * 10), tuple(de), c=1), 'plastic_green')], 'Cooling/Thermostat and pipes', mot='eng', src='M/E', pg=[269, 282], tq=[16, 23], note='Tells the engine computer the coolant temperature. Position on the head from the overview drawing in the manual.')
    # ---- belt end: two plugs in front of the belt cover, cable loop to the magnetic clutch of the A/C compressor, pressure switch of the steering pump
    # black two-part plug close to the pressure hose (axis measured on photos 9 and 14), grey two-part plug behind the edge of the head cover (photos 1, 9 and 14)
    S0, E0 = A(372.7, -433.9, 424.7), A(399.4, -421.5, 394.75); pa_ = unit(E0 - S0); pw_ = A(-6.1, 8., -3.65); pw_ = unit(pw_ - pa_ * float(pw_ @ pa_)); pn_ = np.cross(pa_, pw_); bx = lambda t, l, w_, h_, o=0., up=0., r_=1.2, c_=.4: box(w_, h_, l, tuple(S0 + pa_ * (t + l / 2) + pw_ * o - pn_ * (h_ / 2 - up)), r_, c=c_, a=tuple(pa_), x=tuple(pw_))
    PL.append(bx(-1, 22.5, 11, 17, .8) + bx(20.5, 21.5, 13, 18, .4) + U([bx(t, 1.4, 12, 16, .8, .6, .5, .2) for t in (5, 10)] + [bx(21.5, 19.5, 1.3, 4, o, .9, .4, .2) for o in (2.6, 5.4)])); t0, e0 = S0 - pa_ * 1 - pn_ * 13, E0 - pn_ * 9
    b1 = A(366, -414.5, 391); ga = unit(A(.047, -.261, -.964)); gp = A(379.7, -422.5, 375.5); gx = (1, 0, .05); GR.append(box(24, 13, 15, tuple(b1), 2, c=.6)); GR.append(box(12, 14, 35, tuple(gp + ga * 17.5), 1.5, a=tuple(ga), x=gx) + box(15, 18, 31, tuple(gp + ga * 50.5), 1.5, a=tuple(ga), x=gx) + box(6, 3, 16, tuple(gp + ga * 40 + A(0, -9.6, 2)), .8, a=tuple(ga), x=gx)); ge = gp + ga * 66; PL.append(pipe([(372, -416, 384), (374.5, -417.5, 380.5), (378.6, -421, 379), tuple(gp + ga * 2)], 4, sp=True))
    cb_ = [(404.5, -419.5, 390), (411, -413.5, 397.5), (417.5, -410, 399.5), (424, -405.5, 394.5), (429, -397.5, 384), (432.5, -390, 371.5)]; L.OWNP.extend(cb_); lp = L.own('loom.loop', 34, 0, 9); ce = e(184, -262, 88)  # tied to the pressure hose, loop in front of the head cover; from there estimated: behind the steering pump and below it to the compressor
    W('clutch', [e0 - pa_ * 1, e0 + pa_ * 8, *cb_, *lp, (406.5, -354.5, 358), (408, -349, 340), (407.5, -342, 320), (411, -331, 300), (414, -320, 278), (414, -317.5, 255), (412, -318, 230), (410, -319, 208), (408, -326, 190), (407, -342, 188), (406, -362, 188), (405, -382, 185), (404.7, -397, 172), ce + ed(0, 0, 1) * 16, ce - ed(0, 0, 1) * 1.05], 6, pin=True)
    sw = e(mt.PS[0] - 14, mt.Y2 + 59, mt.PS[1] + 75.5); W('pswitch', [ge - ga * 1, ge + ga * 7, (389, -446, 296), (396, -437, 295), (402, -425, 297), (407, -411, 301), (411, -396, 308), (413, -382, 313), tuple(sw + ed(0, 0, 1) * 9), tuple(sw - ed(0, 0, 1) * .5)], 5, 2, 2)
    # cable from there below the three steering hoses and behind the neck of the washer tank to the loom of the right wing (ends seen in photos 9 and 14)
    bn_ = [(304.5, -526, 283.5), (301.5, -541, 285), (299.5, -557.5, 294), (300, -570, 297.5), (298.5, -580, 298), (296.4, -589.4, 297), (293.7, -596, 295.5), (291.4, -604.7, 298), (290.2, -613.5, 306.5), (290.2, -620.9, 319), (292, -626, 332), (297, -627.5, 348), (302, -630, 364), (301.5, -633, 377)]; L.OWNP.extend(bn_)  # it goes below the neck
    W('belt', [t0 + pa_ * 2, t0 - pa_ * 4, (357, -446.5, 415.5), (352, -457, 403), (344, -469, 385), (334, -480, 364), (321.5, -495, 341), (311.5, -511, 309), *bn_, (296.5, -633, 384)], 5.5, 2, 2); W('belt1', [b1 - A(11, 0, 0), b1 - A(17, 1, -1), (344, -421, 394), (342, -434, 396), (343.5, -449, 393), (346, -462, 391.5)], 4.5, 2, 1)
    # ---- air meter: along the front of the battery and behind the coolant tank to the fuse box
    FM = frame(tuple(-mc.MAF[1]), 'z', tuple(mc.MAF[0])); fm_ = lambda *k: tuple((FM @ A(*k, 1))[:3]); fb = A(*L.FUSEB); PL.append(box(17, 34, 13, fm_(26, 55.4, 21), 1.5, a=tuple(FM[:3, 1]), x=tuple(FM[:3, 0])) + box(4, 12, 15, fm_(36, 53, 21), 1, a=tuple(FM[:3, 1]), x=tuple(FM[:3, 0])))
    for k, m in enumerate((YE, RED, RED, GN, WH, PL)): o_ = A(((k % 3) - 1) * 2.3, 0, (k // 3 - .5) * 2.5); m.append(pipe([fm_(27 + 3 * (k % 2), 61.4, 8 + 5.2 * k), fm_(28 + 3 * (k % 2), 66, 9 + 4.4 * k), tuple(A(223.5, 347, 465) + o_), tuple(A(220, 356.5, 461.7) + o_ * .9), tuple(A(217.6, 368, 457) + o_ * .7)], 2.2, sp=True))  # open wires up to the taped part: photos 2, 3 and 12
    W('maf', [(219, 361.5, 460), (217.8, 367, 457.5), *L.own('loom.maf', 58, 0, 14), (212, 440, 392), (204, 464, 380), (203, 486, 376), (204, 502, 384), (205, 509.5, 390)], 8)
    # ---- body loom: fuse box, front left corner with the headlamp, left wing, firewall (black cover), relays, right wing, right headlamp, fans
    NF = node((338, 612, 312), (.45, .65, .5), 21); W('fuse', [*L.own('loom.fuse', 0, 14, 12), *join(NF, -1)], 18, 1, 2); C.append(sph(17.9, tuple(L.own('loom.fuse', 0, 0, 12)[0])))  # photos 1, 2, 3 and 12
    # white plugs under the front edge of the fuse box and their open wires (photos 1 and 3)
    WH.append(box(8, 12, 11, (258.5, 543.5, 368.4), 1.5) + box(8, 38, 11, (258.5, 576, 368.4), 1.5)); wb = [(260, 541, 364), (264, 546, 361), (268.5, 562, 353), (262.5, 576, 346.5), (256.5, 591, 343.5), (253, 600, 341), (252.4, 603, 333)]
    for k, m in enumerate((WH, RED, GR, WH, PL, WH)): o_ = A(1.3 * (k % 2), 0, 0) + A(.5, 0, .86) * 2.5 * (k // 2 + .5 * (k % 2)); m.append(pipe([tuple(A(*p_) + o_ * (1 if 0 < i_ < 5 else .5)) for i_, p_ in enumerate(wb)], 2.4, sp=True))
    for j, m in enumerate((WH, GN, WH, GR, RED)): m.append(pipe([(258, 562 + 7 * j, 364), (260.5, 567 + 6.2 * j, 357), (258.5, 584 + 2.6 * j, 349.5), (254.5, 598, 345.5), (252.6, 603, 336)], 2.4, sp=True))
    # taped bundle behind the front panel with a fold beside the A/C pipe, second cable with a ribbed plug to the wing (photos 2, 3 and 12)
    sd_ = [(329, 619, 351), (318, 627.6, 347), (309.3, 638.3, 350.6)]; fo = [(301, 640.5, 366), (293, 641.5, 379), (290.5, 645, 386), (294, 650.5, 383.5), (299, 656, 370), (303, 662, 350)]; wt = [(346.5, 618, 380), (338.4, 627, 384), (329.6, 634.9, 384)]; L.OWNP.extend(sd_ + fo + wt); w0, w1_ = A(324, 639.6, 383.4), A(308, 648.2, 382); wu = unit(w1_ - w0); wl = float(np.linalg.norm(w1_ - w0))
    W('side', [NF[0], NF[0] + A(0, 1, 16), (336, 613.5, 344), *sd_, (305, 640.4, 357), (303, 640.5, 362)], 15.5); W('fold', [(306, 640, 353), *fo, (305.5, 671, 334), (305.8, 679, 327.5), (305.8, 692, 327)], 11.5, 1, 2)
    W('wing', [NF[0], NF[0] + A(5, -1, 18), (349, 612, 356), *wt, tuple(w0 - wu * 6), tuple(w0 + wu * 1)], 8); PL.append(box(14, 13, wl, tuple((w0 + w1_) / 2), 2, a=tuple(wu), x=(0, 0, 1)) + U([box(16, 15, 1.6, tuple(w0 + wu * t), 2, a=tuple(wu), x=(0, 0, 1)) for t in (3, 6.4, 9.8, 13.2)]))
    W('wing2', [tuple(w1_ - wu * 1), tuple(w1_ + wu * 6), (298.5, 660, 361), (297, 666, 341), (297.2, 674, 326), (297.4, 680, 320.6), (297.4, 692, 320)], 7.5); PL.append(cyl(27, 3, (302, 680.2, 324), 'y', c=1) + cyl(22.8, 7, (302, 681, 324), 'y') + cyl(27, 3, (302, 685.4, 324), 'y', c=1))  # both dive behind the plug and leave through the wing apron
    NM = node((256, 590, 317), (.43, -.58, -.69), 21); bt = [(24, 478, 338), (-8, 470.2, 325), (-34, 471.5, 325), (-64, 476, 330)]; L.OWNP.extend(bt)  # held above the two pipes beside the battery
    W('left', [NM[0], NM[0] - NM[1] * 18, (214, 560, 345), (178, 537, 351), (142, 514, 356), *[(x, y + 4.5, z) for x, y, z in L.own('loom.batt', 34, 0, 16, rev=True)], *bt, (-108, 478, 350), (-150, 456, 388), (-184, 420, 410), (-200, 388, 424), (-199, 360, 432), (-190, 345, 444)], 16.5, 2, 3)
    W('cover', [(-199, 360, 432), (-190, 345, 444), (-176, 330, 460), (-162, 308, 480), (-148.5, 281, 500), (-142, 262, 506), (-136, 235, 508), (-130.5, 200, 507), (-127.5, 160, 503), (-128, 130, 492), (-131, 106, 474), (-138, 82, 455), (-150, 51, 428)], 11.5, 11, 2)
    lb = lambda s: A(505.6, s * 511, 314.5)
    for s, k in ((1, 'L'), (-1, 'R')): plug(lb(s), (-1, 0, 0), 27, 25, 20, x=(0, 1, 0), D=9)
    W('lampL', [NF[0], NF[0] + A(14, 4, 0), (366, 628, 316), (410, 616, 326), (446, 552, 322), tuple(lb(1) - A(35, 0, 0)), tuple(lb(1) - A(23, 0, 0))], 9)
    ND = node((-137.5, -517.5, 389), (.08, -.12, -1), 15); da_ = [(-205, -372, 404), (-204, -396, 404), (-201, -425, 410), (-194, -454, 422)]; L.OWNP.extend(da_); W('dash', [(-138, 82, 455), (-150, 51, 428), *L.own('loom.dash', 14, 0, 16, rev=True), *da_, (-183, -474, 432), *L.own('loom.dashend', 0, 10, 10), *join(ND, -1)], 11)
    rb = [A(*p) for p in L.own('loom.dash', 300, 60, 4.2)]; part('ele.loomtube2', 'Thin ribbed tube of the firewall wiring', U([tub(14, 10.1, 2.4, tuple((p + q) / 2 - unit(q - p) * 1.2), tuple(unit(q - p))) for p, q in zip(rb[:-1], rb[1:])]), SW, 'plastic_black', mot='body', src='P', note='Course measured on photos of your car.')
    rl = [(48.4, -486, 345), (66.7, -484.2, 345), (82.6, -491.4, 345), (101.1, -506.8, 345), (118.5, -524.2, 345)]; wl_ = [(240, -641, 383), (253, -639, 384), (267, -636, 384), (281, -634, 385), (296, -633, 386)]; sl_ = [(304, -636.5, 382), (310.5, -643, 371), (311.5, -648.5, 357), (309.5, -651, 342), (310.5, -652.5, 328), (315.5, -649, 314), (326, -646, 303)]; rh_ = [(12, -474.8, 340), (24, -477.6, 342.5), (33, -480.5, 343.5)]; L.OWNP.extend(rh_ + rl + wl_ + sl_)  # beside the return hose (photo 9), beside the insulated A/C pipe and down in the sleeve (photos 1, 9 and 14)
    rr = W('right', [ND[0], ND[0] + ND[1] * 20, (-126, -516, 355), (-100, -502, 343), (-66, -483, 338), (-32, -471, 337), (-8, -471, 338), *rh_, *rl, (140, -552, 345), (160, -590, 347), (172, -622, 351), (190, -645, 361), (214, -652.5, 372), (230, -650, 380), *wl_, *sl_, (338, -644, 293), (350, -637, 287)], 10.5, pin=True)
    Ps = np.array(spline(rr, 10)); ss = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Ps, axis=0), axis=1))]; s0_ = float(ss[np.linalg.norm(Ps - A(309, -641, 374), axis=1).argmin()]); ts = np.linspace(s0_, ss[-1] - 3, 90); Pw = np.array([np.interp(ts, ss, Ps[:, k]) for k in range(3)]).T; uu = ts - s0_; part('ele.loomsleeve', 'Sleeve of the front wiring', sweep(circ(15.4, n=28), Pw, scale=1 + .035 * np.sin(uu * 2 * pi / 7.3) + .025 * np.sin(uu * 2 * pi / 4.1 + 1)) - pipe([tuple(p) for p in Pw[::4]], 10.6, sp=True), SW, 'plastic_black', mot='body', src='P', note='Wrinkled vinyl sleeve beside the filler neck of the washer tank, measured on photos of your car. Below the front panel the cables divide (estimated).')
    # the front loom hangs on the panel; at the washer tank it turns down in a loop and its wires come back below it into the white plug (photos 1, 9 and 14)
    NP = node((390, -553, 391), (.80, .58, .15), 14); arc = [(371, -563, 381.5), (362, -563, 379.5), (353, -562.5, 377.5), (346, -561, 376.5), (340, -558.5, 373.5), (335, -555.5, 368.8), (330.7, -552, 362.5), (327.3, -548.6, 353.7), (324, -545.3, 343.5)]; L.OWNP.extend(arc); W('arch2', [NP[0], NP[0] + A(-9.5, -7, -3.3), *arc], 12, 2, 2)
    cw = unit(A(0, -20.4, -21.5)); c0_ = A(357.5, -583.9, 334.5); bk = [(324.6, -545.9, 346), (324.3, -544.8, 339.5), (327.5, -546.2, 336.4), (332, -550, 336.8), (337, -559, 338.5), (343, -569.5, 338.8), (349.5, -577.5, 337.8), tuple(c0_ - cw * 6), tuple(c0_ + cw * 1)]; L.OWNP.extend(bk[2:7]); W('back', bk, 6, 2, 2)
    WH.append(box(12, 16, 28, tuple(c0_ + cw * 14), 1.5, a=tuple(cw), x=(0, 1, 0))); BL.append(pipe([(343, -571.5, 341.8), (348.5, -577, 341), tuple(c0_ - cw * 4 + A(-3.6, 0, 2)), tuple(c0_ + cw * 1 + A(-3.6, 0, 0))], 2.2, sp=True)); RED.append(pipe([(343, -568, 342.2), (350, -576.5, 341.6), tuple(c0_ - cw * 4 + A(3, 0, 2)), tuple(c0_ + cw * 1 + A(3, 0, 0))], 2.2, sp=True)); NS = node((353, -634, 286.5), (.85, .45, -.05), 15)
    W('corner2', [c0_ + cw * 27, c0_ + cw * 34, (357, -621, 297), (353.5, -630, 290), tuple(NS[0])], 6, 2, 1); W('lampR', [NS[0], NS[0] + NS[1] * 16, (384, -612, 295), (402, -597, 306), (440, -562, 321), tuple(lb(-1) - A(36, 0, 0)), tuple(lb(-1) - A(23, 0, 0))], 9, 2, 2)
    # radiator fans: plug on top of each motor (the exhaust shield is only 10 mm behind the right one)
    fq = [A(484, y, 212) for y in (176, -166)]; PL.append(U([box(15, 13, 16, tuple(q + A(0, 0, 4)), 1.5) + cyl(9, 6, tuple(q + A(0, 0, 11)), c=1) for q in fq])); q1, q2 = [[tuple(q + A(0, 0, 40)), tuple(q + A(0, 0, 28)), tuple(q + A(0, 0, 14))] for q in fq]
    fm = [(443, -440.4, 395), (453, -424.2, 395), (456.7, -397.3, 395), (461.2, -370.6, 395), (465.7, -344, 395), (467.4, -317.2, 395)]; L.OWNP.extend(fm); NG = node((466, -254, 349), (-.3, .35, -.89), 12)  # along the rear edge of the panel: photo 9
    W('fans', [NP[0], NP[0] + NP[1] * 16, (426, -489, 394), (437.5, -467.5, 394.6), (441, -452, 395), *fm, (467.7, -304, 395), (467.6, -299, 395)], 9); WH.append(box(20, 13, 11, (466.2, -284.5, 394.8), 1.5, x=(0, 1, 0)))
    for k, m in enumerate((YE, GN, WH, YE)): u = 2.5 * (k - 1.5); m.append(pipe([(467.6 + u * .6, -301, 395), (467 + u, -297, 395.8), (466.3 + u, -292.5, 395)], 2.4, sp=True))
    W('fan0', [(465.8, -276, 394.6), (467.5, -270.5, 393.5), (473, -263, 384), (474, -258, 368), *join(NG, -1)[1:]], 7, 2, 1); W('fan2', [NG[0], NG[0] + NG[1] * 15, (464, -222, 306), (479, -182, 268), *q2], 6); W('fan1', [NG[0], NG[0] + A(-10, 14, -8), (446, -222, 337), (432, -200, 334), (426, -172, 334), (428, -140, 334), (438, -100, 333), (452, -60, 332), (456, 60, 312), (472, 140, 282), *q1], 6)
    for a, b, c, r_ in (((390.5, -538.8), (405.3, -549.9), (11.7, 392.9), 7.), ((435.3, -465.8), (448.6, -473.6), (2.8, 394.6), 4.5)):  # flat cable ties: out of a hole in the panel, over its rear edge and round the loom (photos 1, 9 and 14)
        ub = math.hypot(b[0] - a[0], b[1] - a[1]); u = A(b[0] - a[0], b[1] - a[1], 0) / ub; q = [(ub, 412), (ub + .1, 421), (ub - .8, 426.6), (ub - 3, 428.1), (ub * .45, 428.1), (2.4, 427.8), (-1, 425.4), (-1.9, 420), (-1.9, 408), *[(c[0] + (r_ + 1) * cosd(w_), c[1] + (r_ + 1) * sind(w_)) for w_ in (150, 200, 250, 300, 350, 390)], (ub, 403), (ub, 413)]
        Pt = np.array(spline([(a[0] + u[0] * s_, a[1] + u[1] * s_, z_) for s_, z_ in q], 6)); TIES.append(sweep([(-2.3, -.6), (2.3, -.6), (2.3, .6), (-2.3, .6)], Pt, up=(-u[1], u[0], 0)))
    lw = [(-124, 301, 448), (-122, 312, 452), (-121, 323, 454)]; L.OWNP.extend(lw); PL.append(box(13, 9, 11, (-104, 287, 421), 2)); GR.extend([pipe([(-106 + k, 291, 423), (-113 + k, 291, 429 + k), (-121, 293 + k, 441 + k), *[(x, y, z + k) for x, y, z in lw], (-125, 336, 457 + k), (-140, 346, 463 + k), (-160, 340, 467 + k), (-171, 330, 464 + k)], 2.6, sp=True) for k in (-1.8, 1.8)])  # brake fluid level switch: photos 6, 13
    wiper()
    part('ele.harness', 'Engine bay wiring', U(C), SW, 'rubber', mot='body', src='P/E', note='What can be seen on photos of your car was measured there: the loom behind the intake manifold and on the firewall, the plug at the gearbox end, the loops at the distributor and at the belt end, the cable of the air meter and the looms in both front corners. The hidden stretches in between are estimated.')
    part('ele.plugs', 'Plugs of the engine bay wiring', [(U(PL), 'plastic_black'), (U(GR), 'plastic_grey'), (U(RED), 'rubber_red'), (U(WH), 'plastic_white'), (U(YE), 'plastic_yellow'), (U(GN), 'plastic_green'), (U(BL), 'plastic_blue')], SW, mot='body', src='P/E'); part('ele.ties', 'Cable ties on the upper front panel', U(TIES), SW, 'plastic_black', mot='body', src='P')
    relays(); boxcover(); washer()


def relays():
    """two relays on a bracket held by the two rear nuts of the right strut mount (measured on photos of the owner's car)"""
    zt = L.TOPM[2] + 4.1; st = [(L.TOPM[0] + x, -(L.TOPM[1] + y)) for x, y in L.ST3[1:]]; xb = -111.6
    pl = ext(prof([(-44, -491, 5), (-46, -514, 6), (-64, -526, 8), (-71, -545, 10), (-71, -566, 10), (-62, -588, 8), (-50, -599, 6), (-50, -617, 8), (xb, -617, 3), (xb, -491, 3)][::-1])[0], 1.6, (0, 0, zt)) - [cyl(11, 20, (x, y, zt - 8)) for x, y in st] - cyl(9, 20, (-91, -567, zt - 8))
    fl = box(1.6, 126, 30, (xb - .7, -554, zt - 13.4)); fl = fl - [cyl(5.4, 12, (xb - 6, y, zt - 17), 'x', lab='M5') for y in (-521, -613)]
    part('ele.relaybracket', 'Relay bracket on the right strut mount', pl + fl, SW, 'paint_black', mot='body', src='P', note='Held by the two rear nuts of the strut mount.')
    for k, (y, z) in enumerate(((-521, zt - 14), (-613, zt - 5))):
        part(f'ele.relay{k + 1}', f'Relay {k + 1} behind the right strut mount', [(box(33, 35, 37, (xb - 18.2, y, z - 18.5), 6) + box(26, 28, 12, (xb - 18.2, y, z - 41), 2), 'plastic_black')], SW, mot='body', src='P', note='Position measured on photos of your car. What it switches is not certain (probably fan and A/C).')


CV = np.array([(57, -134, 440, 497), (74, -130, 443, 500), (90, -126, 449, 503), (104, -124, 458, 505), (114, -122, 468, 507), (126, -119, 477, 515), (143, -117, 480, 523), (160, -117, 485, 523), (173, -118, 489, 522), (200, -120, 498, 521), (230, -125, 503.5, 521), (245, -128, 503.5, 521), (270, -134, 496, 517), (281, -138, 492, 512), (305, -150, 472, 491), (334, -165, 436, 462), (356, -172, 424, 446)], float)  # black cover: y, front x, lower and upper edge (read off photos of the owner's car)


def boxcover():
    """black cover that leads the body loom over the brake booster (the same on other 1.8 cars)"""
    from scipy.interpolate import PchipInterpolator as Pc
    y = np.linspace(CV[0, 0], CV[-1, 0], 48); f = [Pc(CV[:, 0], CV[:, k])(y) for k in (1, 2, 3)]; t = np.radians([0, 30, 60, 90])
    def rr(w, h, r, cx, cz):  # rounded rectangle, 16 points
        r = min(r, h / 2 - .3); return np.array([(cx + sx * (w / 2 - r) + r * np.cos(a0 + a), cz + sz * (h / 2 - r) + r * np.sin(a0 + a)) for sx, sz, a0 in ((1, 1, 0), (-1, 1, pi / 2), (-1, -1, pi), (1, -1, 1.5 * pi)) for a in t])
    def sec(e, w): return S(rings([np.c_[q[:, 0], np.full(16, yy), q[:, 1]] for yy, q in ((yy, rr(56 - 2 * e, b - a - 2 * e, 5 - e, x - 28, (a + b) / 2)) for yy, x, a, b in zip(y + np.linspace(-w, w, 48), *f))]))
    o, i = sec(0, 0), sec(1.9, .5)
    part('ele.loomcover', 'Black cover over the wiring above the brake booster', o - i, SW, 'plastic_black', mot='body', src='P', note='Leads the wiring over the booster; outline read off photos of your car.')


def wiper():
    """motor on the firewall behind the battery (position measured in a photo of a 1.8 with a solved camera), link in the cowl tray"""
    n, a, g = [A(*q) for q in (L.WIPN, L.WIPA, L.WIPG)]; y = np.cross(n, a); F = np.eye(4); F[:3, 0], F[:3, 1], F[:3, 2], F[:3, 3] = a, y, n, g  # x along the motor, z backwards through the wall
    fz = L.wipleg(0, 0); lg = [(u_, v_, L.wipleg(u_, v_)) for u_, v_ in ((52., 19.), (-25., 48.), (-2., -66.))]; c = Cast((-60, -84, -34), (80, 66, 44), 1.4); c.cyl(82, 34, (0, 0, -18), r=6).cyl(44, 36, (20, -31.3, -7), 'x', r=4, k=8).cyl(30, fz - 14, (0, 0, 14), r=2, k=5)
    for x, z, D in lg: c.cap((x * .6, z * .6, min(4, D - 16)), (x, z, D - 12), 14, 14, k=8).cyl(22, 9, (x, z, D - 14.6), r=1.5, k=4)
    b = c.mesh(tol=.12) - [cyl(12.2, 30, (x, z, D - 25)) for x, z, D in lg] - [cyl(24, 20, (x, z, D - 5.6)) for x, z, D in lg] - cyl(11.1, 90, (0, 0, 11.8)); mot = (rev([(0, 0), (31.6, 0, 2), (31.6, 66, 9), (23, 70, 3), (21, 78, 4), (13, 80, 3), (11, 88, 4), (0, 89)]) + tub(67, 60, 4, (0, 0, 0))).xf(frame('x', None, (46, -31.3, -7)))
    cr = unit(A(.352, 0, 1.) @ F[:3, :3]); shaft = cyl(11, 30 + fz, (0, 0, 12)); pin = cr * 44; dc = [cyl(6, 4, (s_ * 33, 19, -28)) for s_ in (-1, 1)]
    cov = cyl(76, 7, (0, 0, -25), r=1.5) + tub(76, 66, 3, (0, 0, -28)) + cyl(27, 6, (1, 2, -31), c=2) + box(26, 16, 13, (17, -21, -29), 2); fw_ = lambda *q: tuple((F @ A(*q, 1))[:3]); wire = [[fw_(12 + k_, -22, -33), (-114, 417, 507 + k_), (-108.5 + k_ * .5, 413 - k_, 496), (-113, 411.5 - k_, 489), (-120, 414 - k_ * .4, 484.5), (-125.5, 418.5, 480 - k_)] for k_ in (0, 2.6)]; pn = unit(A(.22, .32, .92)); plug2 = lambda x_, l_, h_: box(l_, 17, h_, tuple(A(x_, 423.1, 477.5 + (-111.4 - x_) * .1) - pn * (h_ / 2)), 1.2, a=tuple(pn), x=(1, 0, -.12))
    part('ele.wipermotor', 'Wiper motor', [(b.xf(F), 'alu_cast'), (mot.xf(F), 'paint_black'), (cov.xf(F), 'plastic_black'), (U(dc).xf(F), 'steel_zinc'), (U([tub(21, 12, 5.4, (x, z, D - 5.5)) + tub(12, 6.6, 14, (x, z, D - 14.1)) for x, z, D in lg]).xf(F), 'rubber'), (plug2(-111.4, 14.5, 9), 'plastic_white'), (plug2(-124, 11, 9.5), 'plastic_grey'), (pipe(wire[0], 2.4, sp=True), 'cable_blue'), (pipe(wire[1], 2.4, sp=True), 'rubber_red')], SP_, mot='body', src='P/M', pg=[818, 819, 820], note='Between brake booster and strut tower. Motor and gear measured on five photos of your car, about 3 mm; the lower foot is estimated.')
    bolt('FB6x20', [fw_(x, z, D - 14.7) for x, z, D in lg], tuple(n), (6.9, 9.8), SP_, 'body', n='Wiper motor bolt', pg=818)
    W('wiper', [(-105, 421.5, 473.5), (-97, 420.5, 473), (-94.5, 411, 475), (-99, 400, 477.5), (-111, 391, 478), (-128, 386, 470), (-152, 384, 452), (-178, 378, 437), (-199, 362, 432)], 5, pin=True)
    # crank, two rods and the levers on the wiper shafts
    cz = fz + 30; C0 = (F @ A(0, 0, cz, 1))[:3]; P0 = (F @ A(*(pin[:2]), cz, 1))[:3]; lev = []; Q = []
    for w0, w1 in shafts(): w = unit(w0 - w1); l = unit(A(-.95, 0, .3) - w * float(A(-.95, 0, .3) @ w)); q0 = w0 - w * 4.6; q1 = q0 + l * 46; lev.append(ext(slot(62, 16, ang=0)[0], 3.4, tuple((q0 + q1) / 2 - w * 1.7), tuple(w), x=tuple(l)) - cyl(8.05, 20, tuple(q0 - w * 10), tuple(w)) - cyl(9.05, 20, tuple(q1 - w * 10), tuple(w))); Q.append((q1, w))
    def rod(p, wp, q, wq): u = unit(q - p); return pipe([tuple(p + u * 7), tuple(q - u * 7)], 9) + U([cyl(19, 9, tuple(a - w * 4.5), tuple(w), c=1) for a, w in ((p, wp), (q, wq))]) - [cyl(9.05, 40, tuple(a - w * 20), tuple(w)) for a, w in ((p, wp), (q, wq))]
    a1, w1_ = Q[0]; a2, w2_ = Q[1]; r1 = P0 + n * 7.6; r2 = a1 - w1_ * 6.4; s1 = a1 - w1_ * 16; s2 = a2 - w2_ * 6.4
    part('ele.wipercrank', 'Wiper motor crank', [(ext(slot(62, 18, ang=0)[0], 4, tuple((C0 + P0) / 2 - n * 2), tuple(n), x=tuple(unit(P0 - C0))) + shaft.xf(F) + cyl(9, 16, tuple(P0), tuple(n), c=1), 'steel_zinc')], SP_, mot='body', src='M/E', pg=[818, 823])
    part('ele.wiperlink', 'Wiper link', [(rod(r1, n, r2, w1_) + rod(s1, w1_, s2, w2_), 'paint_black'), (U(lev) + cyl(9, 26, tuple(a1 + w1_ * 1.7), tuple(-w1_), c=1) + cyl(9, 16, tuple(a2 + w2_ * 1.7), tuple(-w2_), c=1), 'steel_zinc')], SP_, mot='body', src='M/E', pg=[823], note='Shown in the parked position. Shape simplified.')


def shafts():
    """wiper shafts, passenger side first (the crank rod goes there, manual p. 823): lower end, seat of the arm nut"""
    from shellgeo import wiper_shaft
    return [(p + w * 96, p) for p, w in (tuple(A(*x) for x in wiper_shaft(n)) for n in ('passenger', 'driver'))]


def washer():
    """washer hose: pump, right apron, white elbow at the cowl, bonnet hinge, nozzles"""
    N = [A(-62, s * 147.5, 606.) for s in (-1, 1)]; ps = A(440, -543, 154); J = A(-168.8, -507.7, 494.3); lo, up = [[A(*p) for p in q] for q in (L.own('wash.low', 14, 0, 14), L.own('wash.up', 12, 0, 12))]; dl, du = unit(lo[0] - J), unit(up[0] - J)  # elbow and both hoses: photos 7, 8, 14
    h = route('ele.washhose', [tuple(ps - A(0, 0, 6)), tuple(ps + A(0, 0, 18)), (449, -545, 186), (462, -548, 207), (462, -566, 234), (436, -600, 259), (402, -632, 269), (366, -651, 275), (340, -658, 286), (324, -660, 299), (312, -663, 312), (306, -665.5, 327), (304, -665, 344), (300, -659, 362), (288, -650, 372), (266, -651, 371), (241, -656, 369), (214, -664, 360), (192, -657, 348), (171, -634, 338), (159, -602, 333), (142, -567, 332), (122, -538, 332), (104, -517, 332), (84, -502, 332), (66, -494, 331), (48, -493, 330), (30, -488, 328), (4, -478, 326), (-24, -474, 323), (-66, -486, 322), (-104, -503, 331), (-129, -517, 348), (-143, -522, 370), (-146, -517, 392), *[tuple(p) for p in lo[::-1]], tuple(J + dl * 5)], 7, 2, 2)
    part('ele.washhose', 'Windscreen washer hose, pump to elbow', pipe(h, 7, 4.3, sp=True), SP_, 'rubber', mot='body', src='P/E', pg=[817, 826], note='The upper end is measured on photos of your car. The part from the pump to the strut tower is hidden and estimated.')
    h = route('ele.washhose3', [tuple(J + du * 5), *[tuple(p) for p in up], (-134, -452, 570), (-124, -430, 590), (-110, -388, 604), (-90, -190, 602), tuple(N[0] - A(0, 0, 16)), tuple(N[0] + A(0, 0, 8))], 7, 2, 2)
    Hh = np.array(h); cl = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Hh, axis=0), axis=1))]; at = lambda *p: float(cl[np.linalg.norm(Hh - A(*p), axis=1).argmin()] / cl[-1])
    part('ele.washhose3', 'Windscreen washer hose, elbow to bonnet', pipe(h, 7, 4.3, sp=True), SP_, 'rubber', mot='body', flex=('hood', [tuple(p) for p in h], (at(-146, -468, 548), at(-110, -388, 604))), src='P/E', pg=[817, 826], note='Over the seal of the cowl and along the hinge to the nozzles.')
    part('ele.washclip', 'Elbow of the washer hose with its clip', cyl(5, 22, tuple(J), tuple(dl)) + cyl(5, 20, tuple(J), tuple(du)) + sph(10).at(*J) + cyl(9.6, 6, tuple(J), tuple(dl)) + cyl(9.6, 6, tuple(J), tuple(du)) + box(26, 7, 7, tuple(J - A(13, 0, 0)), 1.5), SP_, 'plastic_white', mot='body', src='P')
    h = route('ele.washhose2', [tuple(N[0] - A(0, 0, 7) + A(-3.8, 0, 0)), tuple(N[0] - A(0, 0, 7) + A(-18, 6, 0)), (-104, -60, 604), (-104, 60, 604), tuple(N[1] - A(0, 0, 18)), tuple(N[1] + A(0, 0, 8))], 7, 2, 2)
    part('ele.washhose2', 'Washer hose between the nozzles', pipe(h, 7, 4.3, sp=True), SP_, 'rubber', mot='hood', src='M/E', pg=[817, 826])


if __name__ == '__main__':
    import sys, time, preview; t = time.time(); build(); print('built', len(REG.parts), 'parts', round(time.time() - t, 1), 's')
