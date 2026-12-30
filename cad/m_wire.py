"""simplified engine wiring: main harness from the firewall with a plug on every sensor of the engine; wiper motor and link; washer hose.
Plug positions belong to the sensors, the course of the cables in between is a sensible guess (the manual shows no harness drawing)."""
import numpy as np, layout as L, m_intake as mi, m_timing as mt, m_manifold as mm, m_gearbox as mg
from core import *; from math import pi
SW, SP_, SH = 'Electrical/Engine wiring', 'Electrical/Wiper and washer', 'Cooling/Hoses and reservoir'
e = lambda *p: A(*L.e2v(*p)); ed = lambda *d: unit(A(*L.e2d(*d))); C, PL, GR, RED = [], [], [], []  # cables, plugs


def W(n, pts, D=6.5, a=2, b=2):
    """one branch of the harness"""
    C.append(pipe(route('ele.harness.' + n, [tuple(map(float, p)) for p in pts], D, a, b), D, sp=True))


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
    G = A(L.fw(470) + 5, 60, 470); o = unit(A(1, 0, -.352)); T0 = node(G + o * 44, o); T1 = node((-128, 72, 396), (.2, .1, -.97)); NA = node((62, 100, 299), (1, .1, 0), 22); NB = node((152, 110, 298), (1, 0, -.05)); NR = node((24, 14, 246), (.05, -1, .02), 18)
    p0, t0 = T0; p1, t1 = T1; pa, ta = NA; pb, tb = NB; pr, tr = NR
    W('main1', [G + o * .1, G + o * 14, p0, p0 + o * 16, p1 - t1 * 16, p1], 16, 4, 2); W('main2', [p1, p1 + t1 * 18, (-112, 80, 322), (-30, 98, 306), pa - ta * 18, pa], 16); W('front', [pa, pa + ta * 18, pb - tb * 18, pb], 13); W('rear', [pa, pa + ta * 14, (84, 84, 296), (44, 52, 276), pr - tr * 16, pr], 12, 2, 2)
    # throttle body: position sensor, idle valve; injectors; purge valve
    F = frame('-x', (0, .82, .57), (mi.THX - 60.6, mi.YT + 36.8, mi.THZ)); q = plug(e(*(F @ A(52, 0, 9, 1))[:3]), ed(*F[:3, 0]), 20, 13, x=tuple(ed(1, 0, 0))); W('tps', [*q, (-94, 176, 520), (-122, 140, 470), *join(T1, -1)])
    q = plug(e(*(mi.BAC + A(88, 30.5, -2))), ed(0, 1, 0), 14, 12); W('iac', [*q, (70, 176, 380), (76, 160, 330), *join(NA)])
    q = [e(-164, 196, 312), e(-161, 208, 309)]; W('inj', [q[0], q[1], (74, 86, 392), (80, 92, 340), *join(NA)], 10)
    pv = A(L.fw(420) + 30, -20, 420); q = plug(pv + A(28, 0, 0), (1, 0, 0), 13, 11, 15); W('purge', [*q, (-168, 10, 440), *join(T0)], 5)
    # VICS and PRC valves: from the rear cable
    NV = node((48, -196, 272), (.1, -1, 0), 15); sb = [(-199, -136), (-160, -147)]; m = A(np.mean(sb, 0).tolist() + [272.]); FS = frame('z', tuple(unit(A(39, -11, 0))), tuple(m))
    for k, s in (('vics', -12), ('prc', 12)): q = plug(e(*(FS @ A(s, -50.55, 24, 1))[:3]), ed(*(-FS[:3, 1])), 11, 10, 13, D=5); W(k, [*q, e(-172 + s, -216, 256), e(-158 + s, -190, 208), *join(NV)], 5)
    # distributor, coolant sensor, oxygen sensor, reversing light switch, speed sensor, air meter
    import m_head as mh; q = plug(e(mh.CX - 50, 237, mh.CZ + 38), ed(-1, 0, 0), 22, 16, 20, x=(0, 1, 0), D=9); W('dist', [*q, (226, 104, 404), (220, 108, 350), (219, 112, 316), (206, 111, 298), *join(NB)], 9)
    pe = e(-45, 199, 285); de = ed(0, 1, 0); q = plug(pe + de * 25, de, 13, 11, 16); W('ect', [*q, (173, 99, 340), (172.5, 99, 320), (174, 107, 300), join(NB)[1]], 5.5, 2, 3)
    q = plug(e(60, 277.6, 218), ed(-1, 0, 0), 19, 14, 18, grey=True); W('o2', [*q, (206, 140, 286), *join(NB)])
    FR_ = frame('z', None, (36, mg.Y(196), 62)); p = e(*(FR_ @ A(30, 0, 70, 1))[:3]); d = unit(e(*(FR_ @ A(34, 0, 74, 1))[:3]) - p); W('rev', [p + d * .05, p + d * 14, (268, 236, 244), (216, 176, 288), *join(NB)], 6)
    q = plug(e(-172.6, mg.Y(136), 56), ed(1, 0, 0), 14, 12, 17); W('vss', [*q, (52, 190, 190), (70, 170, 250), (80, 130, 288), *join(NA)], 6)
    import m_cooling as mc; FM = frame(tuple(-mc.MAF[1]), 'z', tuple(mc.MAF[0])); fb = A(*L.FUSEB); q = plug((FM @ A(44, 51, 33, 1))[:3], FM[:3, 1], 22, 13, 18, x=tuple(FM[:3, 0]), D=8); W('maf', [*q, (166, 420, 464), (166, 480, 452), (166, 520, 424), tuple(A(166, fb[1] - 78, fb[2] + 26)), tuple(A(166, fb[1] - 58.5, fb[2] + 26))], 8)
    # rear: starter, oil pressure switch, alternator
    S_ = lambda *a: e(*(mm.STF @ A(*a, 1))[:3]); sd = ed(*mm.STF[:3, 2]); q = plug(S_(67.1, -26, 90), ed(*mm.STF[:3, 0]), 9, 7, 12, x=tuple(sd), D=5); W('start', [*q, (54, -20, 268), *join(NR)], 5)
    oc = e(-130, 27, 100); od = ed(-1, 0, 0); PL.append(cyl(12, 14, tuple(oc), tuple(od), c=1) - cyl(8.2, 6.2, tuple(oc - od * .1), tuple(od))); p2, t2 = pr, tr
    NL = node((26, -90, 252), (.02, -1, 0), 17); pl, tl = NL; W('rear2', [pr, pr + tr * 16, pl - tl * 16, pl], 11); W('rear3', [pl, pl + tl * 16, NV[0] - NV[1] * 16, NV[0]], 9); W('oil', [oc + od * 13, oc + od * 24, (22, -106, 212), *join(NL)], 5)
    FA = frame('-y', 'x', (mt.ALT[0], mt.Y1 + 9, mt.ALT[1])); a_ = lambda *k: e(*(FA @ A(*k, 1))[:3]); ad = ed(*(-FA[:3, 2])); q = plug(a_(40, 22, -129), ad, 20, 13, 17, D=6); W('alt', [*q, (58, -232, 240), *join(NV)], 6)
    sp = a_(-20, 40, -136); RED.append(cyl(14, 17, tuple(sp - ad * 14), tuple(ad), c=2) - cyl(6.05, 14.2, tuple(sp - ad * 14.2), tuple(ad))); W('altb', [sp + ad * 2.6, sp + ad * 16, (24, -226, 262), *join(NV)], 7.5)
    part('ele.harness', 'Engine wiring harness', U(C), SW, 'rubber', mot='body', src='E', note='Simplified. The plugs sit where the sensors are; the course of the cables in between is estimated.'); part('ele.plugs', 'Plugs of the engine wiring', [(U(PL), 'plastic_black'), (U(GR), 'plastic_grey'), (U(RED), 'rubber_red')], SW, mot='body', src='E')
    part('ele.ect', 'Coolant temperature sensor', [(hexa(19, 9, tuple(pe + de * 1.2), tuple(de)) + cyl(12, 22, tuple(pe - de * 20), tuple(de)) + tub(18, 12.2, 1.2, tuple(pe), tuple(de)), 'brass'), (cyl(15, 15, tuple(pe + de * 10), tuple(de), c=1), 'plastic_green')], 'Cooling/Thermostat and pipes', mot='eng', src='M/E', pg=[269, 282], tq=[16, 23], note='Tells the engine computer the coolant temperature. Position on the head from the overview drawing in the manual.')
    wiper(); washer()


def wiper():
    """motor on the firewall behind the battery (position measured in a photo of a 1.8 with a solved camera), link in the cowl tray"""
    n = unit(A(-1, 0, .352)); up = unit(A(.352, 0, 1)); g = A(-143., 449., 528.); a = unit(A(-140, 305, 551) - A(-159, 408, 495)); a = unit(a - n * float(a @ n)); y = np.cross(n, a); F = np.eye(4); F[:3, 0], F[:3, 1], F[:3, 2], F[:3, 3] = a, y, n, g  # x along the motor, z through the firewall
    fz = float((A(-195, 0, 560.) - g) @ n)  # distance from the gear housing centre to the firewall sheet
    lg = [(-40., 34., 1.72), (-34., -44., 0.), (34., 46., 1.72)]; c = Cast((-70, -70, -34), (74, 70, fz + 2), 1.5); c.cyl(92, 34, (0, 0, -18), r=6).cyl(40, 60, (30, -20, -2), 'x', r=4, k=8).cyl(30, fz - 14, (0, 0, 14), r=2, k=5)
    for x, z, q in lg: c.cap((x * .7, z * .7, 6), (x, z, fz - 12 - q), 13, 13, k=8).cyl(22, 9, (x, z, fz - 14.6 - q), r=1.5, k=4)  # two feet stand on the upper panel, one on the firewall
    b = c.mesh(tol=.12) - [cyl(12.2, 30, (x, z, fz - 25)) for x, z, q in lg] - [cyl(24, 20, (x, z, fz - 5.6 - q)) for x, z, q in lg] - cyl(11.1, 90, (0, 0, 11.8)); mot = cyl(64, 98, (34, -20, -2), 'x', r=9) + tub(68, 60, 4, (34, -20, -2), 'x') + cyl(22, 8, (131, -20, -2), 'x', r=2)
    cr = unit(A(.352, 0, 1.) @ F[:3, :3]); shaft = cyl(11, 30 + fz, (0, 0, 12)); pin = cr * 44
    part('ele.wipermotor', 'Wiper motor', [(b.xf(F), 'alu_cast'), (mot.xf(F), 'paint_black'), ((box(50, 34, 12, (-6, 4, -24), 5) + box(24, 16, 14, (-22, 34, -10), 3)).xf(F), 'plastic_black'), (U([tub(21, 12, 5.4, (x, z, fz - 5.5 - q)) + tub(12, 6.6, 14, (x, z, fz - 14.1 - q)) for x, z, q in lg]).xf(F), 'rubber')], SP_, mot='body', src='M/P', pg=[818, 819, 820], note='Between brake booster and strut tower. Position measured in a photo, about ±15 mm.')
    bolt('FB6x20', [tuple((F @ A(x, z, fz - 14.7 - q, 1))[:3]) for x, z, q in lg], tuple(n), (6.9, 9.8), SP_, 'body', n='Wiper motor bolt', pg=818)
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
    h = route('ele.washhose', [tuple(ps - A(0, 0, 6)), tuple(ps + A(0, 0, 18)), (464, -556, 216), (482, -568, 252), (462, -558, 312), (438, -572, 356), (392, -616, 414), (290, -648, 448), (170, -646, 492), (100, -640, 526), (50, -634, 546), (-80, -632, 556), (-138, -630, 566), (-160, -622, 588), (-160, -590, 604), (-142, -500, 606), (-112, -390, 606), (-90, -190, 602), tuple(N[0] - A(0, 0, 16)), tuple(N[0] + A(0, 0, 8))], 8, 2, 2)
    Hh = np.array(h); cl = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Hh, axis=0), axis=1))]; at = lambda *p: float(cl[np.linalg.norm(Hh - A(*p), axis=1).argmin()] / cl[-1])
    part('ele.washhose', 'Windscreen washer hose', pipe(h, 8, 4.9, sp=True), SP_, 'rubber', mot='body', flex=('hood', [tuple(p) for p in h], (at(-130, -630, 565), at(-130, -450, 606))), src='M/E', pg=[817, 826], note='From the pump along the right side to the bonnet.')
    h = route('ele.washhose2', [tuple(N[0] - A(0, 0, 7) + A(-3.8, 0, 0)), tuple(N[0] - A(0, 0, 7) + A(-18, 6, 0)), (-104, -60, 604), (-104, 60, 604), tuple(N[1] - A(0, 0, 18)), tuple(N[1] + A(0, 0, 8))], 8, 2, 2)
    part('ele.washhose2', 'Washer hose between the nozzles', pipe(h, 8, 4.9, sp=True), SP_, 'rubber', mot='hood', src='M/E', pg=[817, 826])


if __name__ == '__main__':
    import sys, time, preview; t = time.time(); build(); print('built', len(REG.parts), 'parts', round(time.time() - t, 1), 's')
