"""simplified engine wiring: main harness from the firewall with a plug on every sensor of the engine; wiper motor and link; washer hose.
Plug positions belong to the sensors, the course of the cables in between is a sensible guess (the manual shows no harness drawing)."""
import numpy as np, layout as L, m_intake as mi, m_timing as mt, m_manifold as mm, m_gearbox as mg
from core import *; from math import pi
SW, SP_, SH = 'Electrical/Engine wiring', 'Electrical/Wiper and washer', 'Cooling/Hoses and reservoir'
e = lambda *p: A(*L.e2v(*p)); ed = lambda *d: unit(A(*L.e2d(*d))); C, PL, GR, RED, WH, YE, GN, TIES = [[] for _ in range(8)]  # cables, plugs and single wires by colour, ties


def W(n, pts, D=6.5, a=2, b=2):
    """one branch of the harness"""
    r = route('ele.harness.' + n, [tuple(map(float, p)) for p in pts], D, a, b); C.append(pipe(r, D, sp=True)); return r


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
    tb_ = [tuple(G + nf * .1), tuple(G + nf * 16), (-206, -127, 372), (-187, -136, 391), *L.own('loom.tube', 34, 0, 20), (-184, -243, 320)]
    tp = np.array(spline(W('main', [*tb_, (-166, -247, 296), (-110, -238, 280), (-40, -218, 268), *join(NV)], 16), 4)); st = np.r_[0, np.cumsum(np.linalg.norm(np.diff(tp, axis=0), axis=1))]; P_ = lambda t: A(*[np.interp(t, st, tp[:, k]) for k in range(3)]); s1 = float(st[np.linalg.norm(tp - A(-184, -243, 318), axis=1).argmin()])
    RB = [(P_(t), unit(P_(t + 1.5) - P_(t - 1.5))) for t in np.arange(26, s1, 4.4)]; part('ele.loomtube', 'Ribbed tube of the engine wiring', U([tub(20, 15.9, 2.5, tuple(p - d * 1.25), tuple(d)) for p, d in RB]), SW, 'plastic_black', mot='body', src='P', note='Behind the intake manifold. Course measured on photos of your car.')
    W('rear3', [pl, pl + tl * 16, pv_ - tv * 16, pv_], 12); W('rear2', [pr, pr + tr * 16, pl - tl * 16, pl], 12); W('rear', [pa, pa + ta * 14, mv(84, 84, 296), mv(44, 52, 276), pr - tr * 16, pr], 12, 2, 2); W('front', [pa, pa + ta * 18, pb - tb * 18, pb], 12)
    # ---- gearbox end of the head: two-part plug of the injector loom on its bracket, throttle sensor, idle valve
    c1, c2 = A(158.3, 113.4, 402.1), A(204.4, 122.7, 394.9); cd = unit(c2 - c1); cx = unit(A(0, 1, .2) - cd * float(A(0, 1, .2) @ cd)); cu = np.cross(cd, cx); NI = node(c1 - cd * 40 + A(0, 0, 2), cd, 15)
    PL.append(box(31, 19, 34, tuple(c1 + cd * 15), 2, a=tuple(cd), x=tuple(cx)) + box(25, 15, 30, tuple(c1 + cd * 45), 2, a=tuple(cd), x=tuple(cx)) + U([box(5, 9, 24, tuple(c1 + cd * 18 + cx * k * 17), 1, a=tuple(cd), x=tuple(cx)) for k in (-1, 1)]) + box(12, 3, 26, tuple(c1 + cd * 20 + cu * 10.6), 1, a=tuple(cd), x=tuple(cx)))
    for k, (u, v, m) in enumerate(((-9, 2, YE), (-3, 4, YE), (4, 3, YE), (9, 0, GN), (1, -4, WH))): m.append(pipe([tuple(NI[0] + cd * 9 + cx * u * .4 + cu * v * .4), tuple(NI[0] + cd * 22 + cx * u + cu * (v + 5)), tuple(c1 + cd * 1 + cx * u + cu * v)], 2.4, sp=True))
    cv = lambda *p: A(*L.e2v(*mi.ce(*p))); cdv = lambda *v: unit(A(*L.e2d(*mi.dce(*v)))); F = mi.TPSF; q = plug(tuple(cv(*(F @ A(50, 0, 9, 1))[:3])), tuple(cdv(*F[:3, 0])), 20, 13, x=tuple(cdv(1, 0, 0))); W('tps', [*q, tuple(A(*q[1]) + A(6, 14, -10)), (-12, 176, 412), (2, 182, 384), (30, 174, 352), (46, 166, 328), (54, 168, 306), (62, 148, 296), *join(NA, -1)], 6)
    bp, bd_ = mi.BACP; q = plug(tuple(cv(*(bp + bd_ * 12))), tuple(cdv(*bd_)), 17, 15, x=tuple(cdv(1, 0, 0))); W('iac', [q[0], tuple(A(*q[0]) + A(6, 1.5, 3)), (100, 130, 408), tuple(NI[0] + A(-3, 14, 1)), tuple(NI[0] + A(0, 4, 0))], 6)
    q = [e(-163.6, 197, 311), e(-165.5, 212, 321)]; W('inj', [q[0], q[1], *join(NI, -1)], 9)
    NT = node((286, 105, 404), (.62, -.12, -.5), 15); NC = node(c2 + cd * 34 + A(0, 0, -1), cd, 13); W('conn', [c2 + cd * 2, c2 + cd * 14, *join(NC, -1)], 9); W('conn2', [NC[0], NC[0] + cd * 16, *join(NT, -1)], 9); W('conn3', [NT[0], NT[0] + NT[1] * 18, (300, 104, 366), (262, 106, 326), *join(NB)], 9)
    part('ele.connbracket', 'Bracket of the injector wiring plug', sheet([(-1.2, -36), (-1.2, 0), (54, 0)], 24, 2.4, 4, a='x', x='y', p=(-68, 202, 318)).xf(L.ENGINE) - cyl(8.6, 40, tuple(e(-68, 190, 296)), tuple(ed(0, 1, 0)), lab='M8') - cyl(6.8, 40, tuple(e(-62.2, 227.4, 300)), tuple(ed(0, 0, 1)), lab='M6'), SW, 'steel_zinc', mot='eng', src='P/E', note='Place read from photos of your car, shape simplified.')
    bolt('FB8x16', tuple(e(-68, 202.1, 296)), tuple(ed(0, -1, 0)), (19, 25), SW, 'eng', n='Plug bracket bolt'); bolt('FB6x12', tuple(e(-62.2, 227.4, 319.3)), tuple(ed(0, 0, -1)), (7.9, 10.7), SW, 'eng', n='Plug clip bolt')
    # distributor: wide plug, taped loop back over the end of the head
    q = plug(e(mh.CX - 12, mh.YR + 75, mh.CZ + 31), ed(0, -1, 0), 40, 17, 31, x=tuple(ed(1, 0, 0)), D=9); W('dist', [*q, *L.own('loom.distA', 14, 0, 18), *join(NT, -1)], 10)
    W('arch', [NC[0], NC[0] + cd * 10 + A(0, 3, 6), *L.own('loom.dist2', 6, 0, 16), (300, 178, 414), (288, 186, 366), (250, 160, 316), *join(NB)], 9)
    # sensors on the gearbox and in the exhaust, coolant temperature sensor
    pe = e(-45, 199, 285); de = ed(0, 1, 0); q = plug(pe + de * 25, de, 13, 11, 16); W('ect', [*q, tuple(A(*q[1]) + A(18, 13, -3)), tuple(A(*q[1]) + A(37, 22, -14)), (251, 134, 324), (230, 118, 302), join(NB, -1)[1]], 5.5, 2, 2)
    q = plug(e(60, 277.6, 218), ed(-1, 0, 0), 19, 14, 18, grey=True); W('o2', [*q, mv(206, 140, 286), *join(NB)])
    FR_ = frame('z', None, (36, mg.Y(196), 62)); p = e(*(FR_ @ A(30, 0, 70, 1))[:3]); d = unit(e(*(FR_ @ A(34, 0, 74, 1))[:3]) - p); W('rev', [p + d * .05, p + d * 14, (326, 214, 262), (300, 186, 276), (262, 160, 292), *join(NB)], 6)
    q = plug(e(-172.6, mg.Y(136), 56), ed(1, 0, 0), 14, 12, 17); W('vss', [*q, mv(52, 190, 190), mv(70, 170, 250), mv(80, 130, 288), *join(NA)], 6)
    # VICS and PRC valves (and the third one): from the rear cable
    sb = [(-199, -136), (-160, -147)]; m = A(np.mean(sb, 0).tolist() + [272.]); FS = frame('z', tuple(unit(A(39, -11, 0))), tuple(m)) @ T(mi.SVO[0], mi.SVO[1], 0) if False else frame('z', tuple(unit(A(39, -11, 0))), tuple(m)) @ T(0, mi.SVO[0], mi.SVO[1])
    for k, s in (('vics', -12), ('prc', 12), ('egr', 36)): q = plug(e(*(FS @ A(s, -50.55, 24, 1))[:3]), ed(*(-FS[:3, 1])), 11, 10, 13, D=5); W(k, [*q, tuple(A(*q[1]) + A(-6, -4, -20)), tuple(A(*q[1]) + A(-14, 16, -52)), *join(NV)], 5)
    # rear: starter, oil pressure switch, alternator
    S_ = lambda *a: e(*(mm.STF @ A(*a, 1))[:3]); sd = ed(*mm.STF[:3, 2]); q = plug(S_(67.1, -26, 90), ed(*mm.STF[:3, 0]), 9, 7, 12, x=tuple(sd), D=5); W('start', [*q, mv(54, -20, 268), *join(NR)], 5)
    oc = e(-130, 27, 100); od = ed(-1, 0, 0); PL.append(cyl(12, 14, tuple(oc), tuple(od), c=1) - cyl(8.2, 6.2, tuple(oc - od * .1), tuple(od))); W('oil', [oc + od * 13, oc + od * 24, mv(22, -106, 212), *join(NL)], 5)
    FA = frame('-y', 'x', (mt.ALT[0], mt.Y1 + 9, mt.ALT[1])); a_ = lambda *k: e(*(FA @ A(*k, 1))[:3]); ad = ed(*(-FA[:3, 2])); q = plug(a_(40, 22, -129), ad, 20, 13, 17, D=6); W('alt', [*q, mv(58, -232, 240), *join(NV)], 6)
    sp = a_(-20, 40, -136); RED.append(cyl(14, 17, tuple(sp - ad * 14), tuple(ad), c=2) - cyl(6.05, 14.2, tuple(sp - ad * 14.2), tuple(ad))); W('altb', [sp + ad * 2.6, sp + ad * 16, mv(24, -226, 262), *join(NV)], 7.5)
    part('ele.ect', 'Coolant temperature sensor', [(hexa(19, 9, tuple(pe + de * 1.2), tuple(de)) + cyl(12, 22, tuple(pe - de * 20), tuple(de)) + tub(18, 12.2, 1.2, tuple(pe), tuple(de)), 'brass'), (cyl(15, 15, tuple(pe + de * 10), tuple(de), c=1), 'plastic_green')], 'Cooling/Thermostat and pipes', mot='eng', src='M/E', pg=[269, 282], tq=[16, 23], note='Tells the engine computer the coolant temperature. Position on the head from the overview drawing in the manual.')
    # ---- belt end: two plugs in front of the belt cover, cable loop to the magnetic clutch of the A/C compressor, pressure switch of the steering pump
    b1, b2 = A(364, -441, 419), A(393, -426, 391); bd = unit(b2 - b1); PL.append(box(24, 14, 50, tuple(b1 + bd * 21), 2, a=tuple(bd), x=(.3, .9, .3)) + box(28, 16, 20, tuple(b1 + bd * 34), 2, a=tuple(bd), x=(.3, .9, .3))); w1, w2 = A(362, -428, 360), A(386, -424, 334); wd = unit(w2 - w1); WH.append(box(19, 12, 24, tuple(w1 + wd * 8), 1.5, a=tuple(wd), x=(.2, 1, .1)) + box(16, 10, 22, tuple(w1 + wd * 28), 1.5, a=tuple(wd), x=(.2, 1, .1)))
    lp = L.own('loom.loop', 30, 0, 14); ce = e(184, -262, 88); W('clutch', [w2 + wd * 2, w2 + wd * 12, *lp, (404, -338, 346), (400, -326, 300), (398, -330, 230), (396, -372, 196), ce + ed(0, 0, 1) * 16, ce + ed(0, 0, 1) * 1], 6)
    NW = node((258, -558, 296), (.6, -.12, .03), 17); W('belt1', [b1 - bd * 3, b1 - bd * 8 + A(-1, 5, -4), (340, -430, 412), (322, -446, 408), (306, -466, 400), (284, -512, 344), (252, -536, 312), *join(NW, -1)], 6); W('belt2', [w1 - wd * 3, w1 - wd * 14, (330, -446, 366), (300, -474, 350), (272, -510, 322), (246, -540, 304), *join(NW, -1)], 6)
    # ---- air meter: along the front of the battery and behind the coolant tank to the fuse box
    FM = frame(tuple(-mc.MAF[1]), 'z', tuple(mc.MAF[0])); q = plug((FM @ A(26, 58, 24, 1))[:3], FM[:3, 1], 22, 13, 16, x=tuple(FM[:3, 0]), D=8); fb = A(*L.FUSEB); W('maf', [*q, *L.own('loom.maf', 16, 0, 20), (212, 440, 392), (204, 464, 380), (203, 486, 376), (204, 502, 384), (205, 509.5, 390)], 8)
    # ---- body loom: fuse box, front left corner with the headlamp, left wing, firewall (black cover), relays, right wing, right headlamp, fans
    NF = node((332, 616, 314), (.62, .5, .6), 26); W('fuse', [(254, 594, 392), (260, 594, 380), *L.own('loom.fuse', 14, 14, 18), *join(NF, -1)], 21)
    W('side', [NF[0], NF[0] + A(0, 1, 16), *L.own('loom.fuse2', 96, 4, 18), (301, 652, 383), (301, 670, 392), (301, 692, 397)], 14, 2, 2); PL.append(cyl(26, 7, (301, 680.5, 394), (0, .97, .25), c=2))
    NM = node((254, 584, 326), (.25, .2, -.6), 23); W('left', [NM[0], NM[0] - NM[1] * 18, (214, 560, 345), (178, 537, 351), (142, 514, 356), *[(x, y + 4.5, z) for x, y, z in L.own('loom.batt', 34, 0, 16, rev=True)], (24, 475, 367), (-8, 469.5, 369), (-34, 470, 371), (-64, 474, 374), (-108, 474, 384), (-150, 456, 400), (-184, 420, 414), (-200, 388, 424), (-199, 360, 432), (-190, 345, 444)], 17, 2, 3)
    W('cover', [(-199, 360, 432), (-190, 345, 444), (-176, 330, 460), (-162, 308, 480), (-148.5, 281, 500), (-142, 262, 506), (-136, 235, 508), (-130.5, 200, 507), (-127.5, 160, 503), (-128, 130, 495.5), (-134, 94, 480), (-141, 70, 474), (-149, 50, 468)], 11.5, 11, 2)
    lb = lambda s: A(505.6, s * 511, 314.5)
    for s, k in ((1, 'L'), (-1, 'R')): plug(lb(s), (-1, 0, 0), 27, 25, 20, x=(0, 1, 0), D=9)
    W('lampL', [NF[0], NF[0] + A(14, 4, 0), (366, 628, 316), (410, 616, 326), (446, 552, 322), tuple(lb(1) - A(35, 0, 0)), tuple(lb(1) - A(23, 0, 0))], 9)
    ND = node((-176, -520, 432), (.25, -.6, -.3), 17); W('dash', [(-141, 70, 474), (-149, 50, 468), (-162, 18, 452), (-164, -14, 428), *L.own('loom.fwleft', 0, 0, 24, rev=True), (-186, -176, 432), (-196, -240, 434), (-206, -310, 434), (-222, -372, 440), (-224, -430, 440), (-206, -488, 440), *join(ND, -1)], 14)
    W('right', [ND[0], ND[0] + ND[1] * 20, (-154, -540, 386), (-128, -533, 338), (-84, -492, 319), (-40, -474, 318), (10, -469, 318), (54, -480, 319), (90, -488, 322), (124, -513, 325), (164, -537, 328), (206, -552, 322), (228, -556, 308), *join(NW, -1)], 14)
    NP = node((325, -551, 373), (.5, .75, .1), 15); W('right2', [NW[0], NW[0] + NW[1] * 18, (284, -563, 300), *L.own('loom.wash', 50, 96, 18), *join(NP, -1)], 13)
    W('lampR', [NP[0] + A(0, 0, -4), *L.own('loom.wash', 122, 0, 16), (350, -590, 302), (392, -604, 312), (440, -562, 322), tuple(lb(-1) - A(36, 0, 0)), tuple(lb(-1) - A(23, 0, 0))], 9)
    # radiator fans: plug on top of each motor (the exhaust shield is only 10 mm behind the right one)
    fq = [A(484, y, 212) for y in (176, -166)]; PL.append(U([box(15, 13, 16, tuple(q + A(0, 0, 4)), 1.5) + cyl(9, 6, tuple(q + A(0, 0, 11)), c=1) for q in fq])); q1, q2 = [[tuple(q + A(0, 0, 40)), tuple(q + A(0, 0, 28)), tuple(q + A(0, 0, 14))] for q in fq]
    NG = node((448, -250, 352), (0, 1, -.1), 13); W('fans', [NP[0], NP[0] + NP[1] * 16, (360, -541, 397), (386, -540, 402), (430, -466, 402), (446, -420, 398), (450, -330, 372), *join(NG, -1)], 9); W('fan2', [NG[0], NG[0] + A(2, 16, -14), (466, -206, 306), (480, -178, 270), *q2], 6); W('fan1', [NG[0], NG[0] + NG[1] * 18, (452, -60, 336), (456, 60, 312), (472, 140, 282), *q1], 6)
    for (a, b) in (((388, -542.5, 411), (406.3, -551.7, 422.6)), ((432, -466, 411), (448.6, -474.4, 420.7))):  # cable ties through the holes of the upper panel
        a, b = A(*a), A(*b); u = unit(b - a); TIES.append(pipe([tuple(a + A(-2, 0, -17)), tuple(a + A(-6, 1, -8)), tuple(a + A(-3, 0, 5)), tuple(b + A(-4, 1, 6)), tuple(b + A(0, 0, 3)), tuple(b + A(0, 0, -5))], 3.6, sp=True))
    # purge valve
    pv = A(L.fw(420) + 30, -20, 420); q = plug(pv + A(28, 0, 0), (1, 0, 0), 13, 11, 15); W('purge', [*q, (-158, -14, 412), (-158, -28, 412)], 5)
    wiper()
    part('ele.harness', 'Engine bay wiring', U(C), SW, 'rubber', mot='body', src='P/E', note='What can be seen on photos of your car was measured there: the loom behind the intake manifold and on the firewall, the plug at the gearbox end, the loops at the distributor and at the belt end, the cable of the air meter and the looms in both front corners. The hidden stretches in between are estimated.')
    part('ele.plugs', 'Plugs of the engine bay wiring', [(U(PL), 'plastic_black'), (U(GR), 'plastic_grey'), (U(RED), 'rubber_red'), (U(WH), 'plastic_white'), (U(YE), 'plastic_yellow'), (U(GN), 'plastic_green')], SW, mot='body', src='P/E'); part('ele.ties', 'Cable ties on the upper front panel', U(TIES), SW, 'plastic_black', mot='body', src='P')
    relays(); boxcover(); washer()


def relays():
    """two relays on a bracket held by the two rear nuts of the right strut mount (measured on photos of the owner's car)"""
    zt = L.TOPM[2] + 4.1; st = [(L.TOPM[0] + x, -(L.TOPM[1] + y)) for x, y in L.ST3[1:]]; xb = -111.6
    pl = ext(prof([(-44, -491, 5), (-46, -514, 6), (-64, -526, 8), (-71, -545, 10), (-71, -566, 10), (-62, -588, 8), (-50, -599, 6), (-50, -617, 8), (xb, -617, 3), (xb, -491, 3)][::-1])[0], 1.6, (0, 0, zt)) - [cyl(11, 20, (x, y, zt - 8)) for x, y in st] - cyl(9, 20, (-91, -567, zt - 8))
    fl = box(1.6, 126, 30, (xb - .7, -554, zt - 13.4)); fl = fl - [cyl(5.4, 12, (xb - 6, y, zt - 17), 'x', lab='M5') for y in (-521, -613)]
    part('ele.relaybracket', 'Relay bracket on the right strut mount', pl + fl, SW, 'paint_black', mot='body', src='P', note='Held by the two rear nuts of the strut mount.')
    for k, (y, z) in enumerate(((-521, zt - 14), (-613, zt - 5))):
        part(f'ele.relay{k + 1}', f'Relay {k + 1} behind the right strut mount', [(box(33, 35, 37, (xb - 18.2, y, z - 18.5), 6) + box(26, 28, 12, (xb - 18.2, y, z - 41), 2), 'plastic_black')], SW, mot='body', src='P', note='Position measured on photos of your car. What it switches is not certain (probably fan and A/C).')


CV = np.array([(64, -133, 455, 498), (90, -126, 455, 503), (104, -124, 462, 505), (114, -122, 471, 507), (126, -119, 477, 515), (143, -117, 480, 523), (160, -117, 485, 523), (173, -118, 489, 522), (200, -120, 498, 521), (230, -125, 503.5, 521), (245, -128, 503.5, 521), (270, -134, 496, 517), (281, -138, 492, 512), (305, -150, 472, 491), (334, -165, 436, 462), (356, -172, 424, 446)], float)  # black cover: y, front x, lower and upper edge (read off photos of the owner's car)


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
    cov = cyl(76, 7, (0, 0, -25), r=1.5) + tub(76, 66, 3, (0, 0, -28)) + cyl(27, 6, (1, 2, -31), c=2) + box(26, 16, 13, (17, -21, -29), 2); fw_ = lambda *q: tuple((F @ A(*q, 1))[:3]); wire = [[fw_(12 + k_, -22, -33), fw_(2 + k_, -12, -42 - k_), fw_(-12, -8 + k_, -47 - k_), fw_(-20 - k_, -20, -48), fw_(-9 + k_ * .6, -31, -45)] for k_ in (0, 3)]
    part('ele.wipermotor', 'Wiper motor', [(b.xf(F), 'alu_cast'), (mot.xf(F), 'paint_black'), (cov.xf(F), 'plastic_black'), (U(dc).xf(F), 'steel_zinc'), (U([tub(21, 12, 5.4, (x, z, D - 5.5)) + tub(12, 6.6, 14, (x, z, D - 14.1)) for x, z, D in lg]).xf(F), 'rubber'), (box(19, 26, 13, (-6, -44, -43), 1.5).xf(F), 'plastic_cream'), (pipe(wire[0], 2.4, sp=True), 'cable_blue'), (pipe(wire[1], 2.4, sp=True), 'rubber_red')], SP_, mot='body', src='P/M', pg=[818, 819, 820], note='Between brake booster and strut tower. Motor and gear measured on five photos of your car, about 3 mm; the lower foot is estimated.')
    bolt('FB6x20', [fw_(x, z, D - 14.7) for x, z, D in lg], tuple(n), (6.9, 9.8), SP_, 'body', n='Wiper motor bolt', pg=818)
    pw = A(*fw_(-6, -58, -43)); pd = unit(A(*fw_(-6, -70, -43)) - pw); W('wiper', [tuple(pw + pd * -1), tuple(pw + pd * 12), (-128, 436, 428), (-158, 430, 418), (-184, 420, 414)], 6)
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
    """washer hose: pump, right apron, bonnet hinge, nozzles"""
    N = [A(-62, s * 147.5, 606.) for s in (-1, 1)]; ps = A(440, -543, 154)
    h = route('ele.washhose', [tuple(ps - A(0, 0, 6)), tuple(ps + A(0, 0, 18)), (466, -552, 212), (474, -586, 262), (458, -618, 300), (420, -634, 306), (360, -640, 306), (304, -630, 307), (262, -604, 312), (226, -584, 315), (194, -568, 313), (162, -541, 308), (124, -516, 302), (92, -490, 298), (56, -479, 299), (28, -472, 299), (0, -470, 299), (-40, -474, 300), (-84, -493, 302), (-122, -518, 322), (-136, -515, 366), (-145, -509, 408), *L.chain(L.own('wash.low', 0, 0, 16, rev=True), L.own('wash.up', 0, 0, 16, rev=True)), (-134, -452, 570), (-124, -430, 590), (-110, -388, 604), (-90, -190, 602), tuple(N[0] - A(0, 0, 16)), tuple(N[0] + A(0, 0, 8))], 8, 2, 2)
    Hh = np.array(h); cl = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Hh, axis=0), axis=1))]; at = lambda *p: float(cl[np.linalg.norm(Hh - A(*p), axis=1).argmin()] / cl[-1])
    part('ele.washhose', 'Windscreen washer hose', pipe(h, 8, 4.9, sp=True), SP_, 'rubber', mot='body', flex=('hood', [tuple(p) for p in h], (at(-146, -468, 548), at(-110, -388, 604))), src='P/E', pg=[817, 826], note='Comes up behind the right strut tower, through a clip on the cowl and over the seal to the bonnet, as on your car. The part from the pump to the rear is hidden and estimated.')
    part('ele.washclip', 'Clip of the washer hose on the cowl', tub(12.6, 8.1, 9, (-170, -503.5, 491), (.2, 0, 1)) + box(26, 8, 7, (-184, -503.5, 494), 1.5), SP_, 'plastic_white', mot='body', src='P')
    h = route('ele.washhose2', [tuple(N[0] - A(0, 0, 7) + A(-3.8, 0, 0)), tuple(N[0] - A(0, 0, 7) + A(-18, 6, 0)), (-104, -60, 604), (-104, 60, 604), tuple(N[1] - A(0, 0, 18)), tuple(N[1] + A(0, 0, 8))], 8, 2, 2)
    part('ele.washhose2', 'Washer hose between the nozzles', pipe(h, 8, 4.9, sp=True), SP_, 'rubber', mot='hood', src='M/E', pg=[817, 826])


if __name__ == '__main__':
    import sys, time, preview; t = time.time(); build(); print('built', len(REG.parts), 'parts', round(time.time() - t, 1), 's')
