"""Exhaust manifold, starter, thermostat, coolant pipes, lifting eyes, dipstick.  Engine frame."""
from core import *
from dims import d
from m_bottom import CY, DK, YF, YR, PF
from bellgeo import STC
from m_head import HZ, TZ, CZ, EST, INP, EPZ, XE
from m_intake import port_flange
SX, SC, SE = 'Exhaust/Manifold', 'Cooling/Thermostat and pipes', 'Electrical/Starter'
BPE = [(20, 300, 181), (-3, 299.6, 180.6), (-28, 297, 180)]; BPD = (0, -.15, 1); BPT = tuple(A(8, 299.8, 180.8) + unit(A(*BPD)) * 7.6)  # end of the steel heater pipe, branch for the idle valve
STF = frame('-y', (STC[0], 0, STC[1]), (STC[0], YR - 1, STC[1]))  # starter: local x points away from the crank
STT = tuple((STF @ A(50, -20, 122, 1))[:3])  # terminal B


_n = A(.735, 0, .678); SHB = [(A(142, -120, 276), _n), (A(143, 118, 277), _n), (A(189.5, -141, 218), A(1, 0, 0)), (A(189.5, 120, 218), A(1, 0, 0))]  # heat shield bolts: point, direction to the outside


def shield():
    """wide upper part with two ears, dome over the collector, raised field in the middle, open at the back and below"""
    import core; lo, hi = (XE + 4, -196, 56), (250, 196, 316)
    def solid(ol, sec, k):  # front outline (y, z) and side section (x, z), edges rounded
        a, b = Cast(lo, hi, 2.), Cast(lo, hi, 2.); a.ext(ol, 220, (60, 0, 0), 'x', x='y', r=1); b.ext(sec, 420, (0, 210, 0), '-y', x='x', r=1); a.D = -core._join(-a.D, -b.D, float(k)); return a
    s = solid([(-150, 303, 16), (152, 303, 16), (172, 284, 20), (177, 240, 30), (160, 203, 12), (102, 203, 8), (-120, 203, 8), (-160, 203, 12), (-177, 240, 30), (-170, 284, 20)], [(60, 304), (121, 304), (142, 278, 16), (189, 228, 14), (190, 200), (60, 200)], 14)
    s.join(solid([(-98, 288, 30), (92, 288, 30), (100, 236, 40), (86, 170, 40), (80, 120, 30), (78, 60), (-12, 60), (-16, 120, 30), (-60, 172, 40), (-108, 236, 40)], [(60, 291), (124, 291), (150, 269, 30), (194, 240, 26), (211, 198, 40), (215, 150), (213, 58), (60, 58)], 24), 14)
    s.join(solid([(-47, 312), (46, 312), (46, 262, 12), (35, 244, 8), (-36, 244, 8), (-47, 262, 12)], [(60, 312), (124, 312), (158, 275, 20), (196, 246), (60, 246)], 7), 4)
    for p, n in SHB: s.cyl(30, 34, tuple(p - n * 32), tuple(n), r=3, k=6)
    o = s.copy(); o.D = o.D + 1.4; b = s.mesh(tol=.1) - o.mesh(tol=.1) - [box(120, 440, 440, (XE + 14 - 60, 0, 180)), box(120, 440, 220, (146 - 60, 0, 208 - 110)), box(400, 440, 60, (180, 0, 66 - 30))]
    return main_part(b - [cyl(6.8, 80, tuple(p - n * 40), tuple(n), lab='M6') for p, n in SHB] - cyl(33, 70, (EXO[0] + 33, EXO[1] + 8, EXO[2] + 80), (.8, .3, .52)), .2)


def exhaust_manifold():
    """4 ports merge to one 3-bolt flange, low at the front of the engine (gearbox side of the middle)"""
    lo, hi = (XE - 2, -190, 20), (236, 190, 292); c = Cast(lo, hi, 1.7); v = Cast(lo, hi, 1.7); C2 = [(EXO[0] - 14, EXO[1] - 13, EXO[2] + 70), (EXO[0] - 14, EXO[1] + 13, EXO[2] + 70)]
    for i, y in enumerate(CY):
        e = C2[0] if i in (0, 3) else C2[1]; m = .55 * y + .45 * e[1]
        q = [(XE, y, EPZ), (XE + 22, y, EPZ - 3), (XE + 41, y * .92 + e[1] * .08, EPZ - 18), (XE + 58, m, 182), (e[0] + 6, e[1] + (12 if y > e[1] else -12) * .5, e[2] + 34), tuple(e)]
        c.pipe(q, 1, dd=[45, 44, 43, 43, 43, 42], sp=True, k=7); v.pipe([(XE - 8, y, EPZ)] + q[1:], 1, dd=[35, 34, 34, 34, 34, 34], sp=True)
    c.pipe([C2[0], EXO + A(-8, -5, 30), EXO], 50, k=14); c.pipe([C2[1], EXO + A(-8, 5, 30), EXO], 50, k=14); v.pipe([C2[0], EXO + A(-8, -5, 30), EXO - A(0, 0, 8)], 40); v.pipe([C2[1], EXO + A(-8, 5, 30), EXO - A(0, 0, 8)], 40)
    c.cyl(28, 26, (EXO[0] + 12, EXO[1], EXO[2] + 66), (.8, .3, .52), r=2, k=6)
    for (p, n), u in zip(SHB, ((126, -132, 246), (126, 132, 246), (152, -104, 222), (154, 112, 220))): c.cyl(17, 13, tuple(p - n * 15), tuple(n), r=1, k=5).cap(u, tuple(p - n * 12), 20, 15, k=7)  # feet for the heat shield
    f = port_flange(EST, INP, 66, 46, 11.5, 14); fl = S(MF.extrude(f, 12)).xf(frame('x', 'y', (XE + 1.2, 0, EPZ)))
    tri = ext([(EXO[0] + 44 * cosd(a), EXO[1] + 44 * sind(a), 15) for a in (90, 210, 330)], 12, (0, 0, EXO[2] - 4), 'z', x='x')
    tri = S(MF.extrude(CS.batch_hull([CS([circ(26, 43 * cosd(a), 43 * sind(a))]) for a in (90, 210, 330)] + [CS([circ(70)])]), 12)).at(*EXO).at(0, 0, -4)
    return (c.mesh(tol=.15).cut('-z', -(EXO[2] - 4)).cut('-x', -(XE + 1.2)) + fl + tri) - [cyl(5, 18, tuple(p - n * 1.5), tuple(-n), lab='M6x1.0') for p, n in SHB] - [v.mesh(tol=.15), cyl(41, 40, EXO - A(0, 0, 10), lab='outlet 41')] - [cyl(10.8, 40, (XE - 1, y, EPZ + z), 'x', lab='stud hole M10') for y, z in EST] - [cyl(10.6, 40, (EXO[0] + 43 * cosd(a), EXO[1] + 43 * sind(a), EXO[2] - 10), lab='M10') for a in (90, 210, 330)] - [cyl(18, 60, (EXO[0] + 42, EXO[1] + 11, EXO[2] + 86), (-.8, -.3, -.52), lab='M18x1.5 oxygen sensor')]


EXO = A(172, 34, 62)  # manifold outlet


def build():
    # exhaust manifold
    part('exh.manifold', 'Exhaust manifold', exhaust_manifold(), SX, 'iron_exh', mach=[((-1, 0, 0), -(XE + 1.2)), ((0, 0, -1), -(EXO[2] - 4))], mot='eng', src='P', pg=[260, 261], note='9 studs and port shape measured from the gasket. Runner paths follow photos (4 into 2 into 1).')
    g = region(*[slot(68, 48, y, z)[0] for y, z in INP], *[circ(25, y, z) for y, z in EST], rrect(278, 20)[0], rrect(37, 43, 5, 92.7, 0)[0], rrect(37, 43, 5, -92.7, 0)[0]) + CS.batch_boolean([CS.batch_hull([CS([circ(24, y, z)]), CS([circ(24, *min((((1 - .55) * y + .55 * a, (1 - .55) * z + .55 * b) for a, b in INP), key=lambda q: (q[0] - y) ** 2 + (q[1] - z) ** 2))])]) for y, z in EST], m3.OpType.Add) - region(*[slot(50, 30.5, y, z)[0] for y, z in INP], *[circ(11.8, y, z) for y, z in EST], rrect(22.6, 30.5, 3, 92.7, 0)[0], rrect(22.6, 30.5, 3, -92.7, 0)[0]); part('exh.gasket', 'Exhaust manifold gasket', S(MF.extrude(g, 1.2)).xf(frame('x', 'y', (XE, 0, EPZ))), SX, 'gasket_steel', mot='eng', src='P', pg=[260])
    bolt('ST10x48r', [(XE - 18, y, EPZ + z) for y, z in EST], 'x', None, SX, 'eng', n='Exhaust manifold stud'); bolt('N10r', [(XE + 13.2, y, EPZ + z) for y, z in EST], '-x', (39, 47), SX, 'eng', n='Exhaust manifold nut', pg=260)
    hb = shield(); part('exh.shield', 'Exhaust manifold insulator (heat shield)', hb, SX, 'steel_alum', mot='eng', src='P', pg=[260], note='Shape measured in photos of 323 BA 1.8 engines: four bolts, two on top and two on the lower ears.')
    for p, n in SHB:
        w = A(0, 6.2, 0); h = hb.m.ray_cast(tuple(p + w + n * 40), tuple(p + w - n * 40)); q = p + n * (40 - 80 * h[0].distance); bolt('FB6x16', tuple(q + n * .3), tuple(-n), (7.9, 10.7), SX, 'eng', n='Insulator bolt', pg=260)
    part('exh.o2', 'Oxygen sensor', [(hexa(22, 10, (0, 0, 0)) + cyl(17, 10, (0, 0, -9)) + cyl(12, 26, (0, 0, -30), c=2) + cyl(15, 30, (0, 0, 9), c=1), 'steel'), (cyl(9, 14, (0, 0, 38), c=1), 'rubber')], SX, at=frame((.8, .3, .52), None, (EXO[0] + 33, EXO[1] + 8, EXO[2] + 80)), mot='eng', src='E', tq=[29, 49], note='M18x1.5, 22 mm spanner.')
    F = frame((.8, .3, .52), None, (EXO[0] + 33, EXO[1] + 8, EXO[2] + 80)); w0, w1 = [tuple((F @ A(0, 0, t, 1))[:3]) for t in (50, 72)]; cn = A(98, 277.6, 218)  # connector on the bracket at the thermostat end
    part('exh.o2wire', 'Oxygen sensor wire and connector', [(pipe(route('exh.o2wire', [w0, w1, (262, 86, 150), (258, 130, 160), (238, 176, 182), (196, 226, 186), (158, 268, 196), tuple(cn + A(38, 0, -4)), tuple(cn + A(16, 0, 0))], 6.5), 6.5, sp=True), 'rubber'), (box(34, 18, 22, tuple(cn), 3) + box(24, 14, 17, tuple(cn - A(26, 0, 0)), 2), 'plastic_grey')], SX, mot='eng', src='P', pg=[260], note='Unplug here before removing the exhaust manifold.')
    # thermostat
    from m_head import TB, TSY
    yt_ = YR + TSY; xt, zt = 52, HZ + 62; TX = (TB[0][0], 0, TB[0][1]); fl_ = [(-46, -11.5, 11), (46, -11.5, 11), (46, 11.5, 11), (-46, 11.5, 11)]  # flange along the two bolts
    c = Cast((-10, yt_ - 1, zt - 62), (124, yt_ + 66, zt + 62), 1.3); c.ext(fl_, 10, (xt, yt_, zt), 'y', x=TX, r=2).cyl(62, 26, (xt, yt_, zt), 'y', r=9, k=4).pipe([(xt, yt_ + 10, zt), (xt + 16, yt_ + 21, zt - 1), (xt + 48, yt_ + 22, zt - 10)], 33.4, k=8).cyl(20, 37, (xt + TB[1][0], yt_, zt + TB[1][1]), 'y', r=1, k=5)
    part('cool.thermocover', 'Thermostat cover', c.mesh(tol=.09).cut('-y', -(yt_ + .8)).cut('y', yt_ + 100) - [pipe([(xt, yt_ - 4, zt), (xt, yt_ + 9, zt), (xt + 16, yt_ + 21, zt - 1), (xt + 80, yt_ + 23, zt - 19)], 27, Rb=13, log=False), cyl(54.6, 1.4, (xt, yt_ - .1, zt), 'y'), rev([(0, 0), (23, 0), (23, 5), (20, 10), (13.5, 16), (0, 16)], (xt, yt_, zt), 'y')] - [cyl(8.6, 60, (xt + a, yt_ - 2, zt + b), 'y', lab='M8') for a, b in TB] - cyl(30, 20, (xt + TB[1][0], yt_ + 36, zt + TB[1][1]), 'y'), SC, 'alu_cast', mot='eng', pg=[98, 99], src='M/P')
    bx, by, bz = xt + TB[1][0], yt_ + 36.8, zt + TB[1][1]
    part('exh.o2bracket', 'Bracket for the oxygen sensor plug', (ext(prof([(bx - 10, bz + 10, 9), (bx + 10, bz + 10, 9), (bx + 28, bz - 14, 6), (bx + 28, bz - 35, 4), (bx - 4, bz - 35, 4), (bx - 6, bz - 18, 6)])[0], 1.5, (0, by + .75, 0), '-y', x='x')) - [cyl(8.6, 20, (bx, by - 6, bz), 'y')], SC, 'steel_zinc', mot='eng', src='M/E', pg=[98])
    bolt('FB8x25', (xt + TB[0][0], yt_ + 10.05, zt + TB[0][1]), '-y', (19, 25), SC, 'eng', n='Thermostat cover bolt', pg=98); bolt('FB8x55', (bx, by + .8, bz), '-y', (19, 25), SC, 'eng', n='Thermostat cover bolt (long, with sensor bracket)', pg=98)
    part('cool.thermostat', 'Thermostat', [(rev([(0, 0), (26.8, 0), (26.8, 1.6), (19, 1.6), (16, 8), (0, 10)], (xt, yt_ - 1.7, zt), 'y') + tub(38, 35, 1.5, (xt, yt_ - 22, zt), 'y') + U([box(3, 24, 7, (xt + s * 17.5, yt_ - 11, zt)) for s in (-1, 1)]) + cyl(4, 4, (xt, yt_ - 1, zt + 20), 'y'), 'brass'), (cyl(14, 28.6, (xt, yt_ - 30, zt), 'y', c=2), 'copper'), (spring(2, 26, 19, 5, n=20, k=6).xf(frame('-y', 'x', (xt, yt_ - 2, zt))), 'steel_spring')], SC, mot='eng', src='M', pg=[98, 99], note='Opens 83.5-89.5 °C, fully open at 100 °C, lift 8 mm or more. Jiggle pin at the top.')
    part('cool.thermogasket', 'Thermostat gasket', ext(region(prof(fl_)[0], circ(62)) - region(circ(46), circ(9, 36.07, 0), circ(9, -36.07, 0)), .8, (xt, yt_, zt), 'y', x=TX), SC, 'gasket', mot='eng', pg=[98])
    # water inlet + bypass pipe on the front of the block
    c = Cast((92, -262, 96), (166, -180, 156), 1.2); c.ext([(-12, -24, 10), (12, -24, 10), (12, 24, 10), (-12, 24, 10)], 9, (90, YF - 12, 122), 'x', x='y', r=2).pipe([(94, YF - 12, 122), (112, YF - 12, 121.5), (148, YF - 10, 120.5)], 33, k=6)
    ni = A(127, -201, 128)  # nipple for the bypass pipe on the inlet
    part('cool.inlet', 'Water inlet pipe', c.mesh(tol=.08).cut('-x', -90.2) + cyl(25, 14, tuple(ni - A(0, 2, 0)), 'y', c=1) - [cyl(18.1, 20, tuple(ni + A(0, 3, 0)), 'y', lab='bypass pipe 18')] - [cyl(15.5, 20, tuple(ni - A(0, 8, 0)), 'y')] - [pipe([(80, YF - 12, 122), (112, YF - 12, 121.5), (156, YF - 9.6, 120.3)], 26, log=False)] - [cyl(8.6, 30, (88, YF - 12, 122 + s * 24 * 0 + s * 17), 'x', lab='M8') for s in ()], SC, 'alu_cast', mot='eng', pg=[83, 100], src='P'); bolt('FB8x20', [(99.4, YF - 12, 122 + s * 20.5) for s in (-1, 1)], '-x', (19, 25), SC, 'eng', n='Water inlet pipe bolt', pg=83)
    bq = route('cool.bypass', [tuple(ni + A(0, 3, 0)), tuple(ni + A(0, 20, 1)), (128, -150, 140), (120, -90, 150), (116, 40, 152), (118, 60, 152), (124, 150, 172), (126, 190, 186), (119.5, 222, 197), (111, 256, 194), (88, 284, 187), (48, 299, 183), *BPE], 18, 2, 3)
    part('cool.bypass', 'Water bypass and heater return pipe', pipe(bq, 18, 15.5, sp=True) + tub(9.6, 6.6, 26, BPT, BPD) - cyl(6.6, 20, tuple(A(*BPT) - unit(A(*BPD)) * 9), BPD), SC, 'steel_zinc', mot='eng', src='M/E', pg=[83])
    u5 = min(range(len(bq)), key=lambda k: abs(bq[k][1] - 60)); pb = A(*bq[u5]); zt_ = pb[2] - 8.9; part('cool.bypassbr', 'Bracket of the bypass pipe', box(3, 26, zt_ - 111, (101.7, 60, (zt_ + 111) / 2)) + box(max(pb[0] - 100.2, 6) + 5, 26, 3, ((pb[0] + 5 + 100.2) / 2, 60, zt_ - 1.5)) - cyl(12.7, 20, (92, 60, 125), 'x'), SC, 'steel_zinc', mot='eng', src='E'); bolt('FB12x25', (103.3, 60, 125), '-x', (64, 89), SC, 'eng', n='Water bypass pipe bolt', pg=83)
    # starter (rear side, on the bell housing)
    F = STF
    with place(F):
        part('ele.starter', 'Starter motor', [(cyl(74, 104, (0, 0, 40), c=2) + cyl(70, 14, (0, 0, 144), r=5), 'paint_black'), (rev([(0, -14), (27, -14), (34, -2), (40, 6), (40, 40), (0, 40)]) + cyl(52, 40, (0, -46, 0) if False else (42, -26, 0), r=3) + S(MF.extrude(CS.batch_hull([CS([circ(84)]), CS([circ(26, 0, -56)]), CS([circ(26, 0, 56)])]), 11)) - [cyl(10.6, 40, (0, s * 56, -5), lab='M10') for s in (-1, 1)], 'alu_cast'), (cyl(50, 66, (42, -26, 34), c=2), 'zinc'), (cyl(30, 12, (42, -26, 100), c=1) + cyl(8, 20, (50, -20, 104)) + cyl(8, 20, (34, -34, 104)), 'plastic_black'), (tub(15, 8.1, 2.4, (34, -34, 117.4)) + pipe([(29, -29, 118.6), (22, -22, 118.6), (18, -18, 130)], 5.4, 0, 6) + hexa(12, 5, (34, -34, 119.8)) - cyl(8.1, 30, (34, -34, 100)), 'copper')], SE, mot='eng', src='P', pg=[378], note='Size from photos.')
        part('ele.pinion', 'Starter pinion', gear(9, 2.5, 18, x=.3) - cyl(12, 40, (0, 0, -5)) , SE, 'steel', at=T(0, 0, -28), mot='eng'); bolt('FB10x45', [(0, s * 56, 11) for s in (-1, 1)], '-z', (32, 46), SE, 'eng', n='Starter bolt', pg=378); bolt('N8', (50, -20, 116), '-z', (9.8, 11.7), SE, 'eng', n='Starter terminal B nut', pg=378)
        hq = A(141.1, -177.5, 366.7); hm = A(-.772, 0, .635); hf = sheet([(129, 300), (129, 352, 6), (155.7, 384.5)], 45, 4, 6, a='-y', x='x', p=(0, -177.5, 0)) & ext(rrect(45, 100, 14, 0, 29)[0], 110, tuple(hq - hm * 80), tuple(hm), x=(0, 1, 0)); hf = hf - [cyl(23.6, 40, tuple(hq - hm * 20), tuple(hm), lab='eye 23.6'), cyl(8.6, 30, (115, -181, 314), 'x', lab='M8')]  # front eye: flat plate leaning 39 degrees forward (hole and outline from four photos of the owner's car)
    # rear eye: upright plate on the gearbox end of the head, leaning outwards (hole measured on photos of the owner's car)
    hn = unit(A(0, .962, -.271)); hc = A(-112, 218.9, 373.1); up_ = unit(A(-.24, .25, .94) - hn * float(A(-.24, .25, .94) @ hn)); hr = sheet([(202.15, 276), (202.15, 313.4, 14), (228.4, 407)], 60, 6, 10, a='x', x='y', p=(-111, 0, 0)) & (ext(slot(72, 41)[0], 140, tuple(hc - A(2.7, 0, 0) - up_ * 9 - hn * 70), tuple(hn), x=tuple(up_)) + ext(rrect(41, 66, 8, -110, 306)[0], 60, (0, 240, 0), '-y', x=(1, 0, 0))); hr = hr - ext(slot(35, 18)[0], 60, tuple(hc - A(1.1, 0, 0) - hn * 30), tuple(hn), x=tuple(up_)) - cyl(8.6, 40, (-110, 185, 291.7), 'y', lab='M8')
    part('eng.hook_f', 'Engine lifting eye, front', hf, 'Engine/Cylinder head', 'steel_zinc', mot='eng', src='P'); part('eng.hook_r', 'Engine lifting eye, rear', hr, 'Engine/Cylinder head', 'steel_zinc', mot='eng', src='P'); bolt('FB8x20', (131, -181, 314), '-x', (19, 25), 'Engine/Cylinder head', 'eng', n='Lifting eye bolt'); bolt('FB8x20', (-110, 205.2, 291.7), '-y', (19, 25), 'Engine/Cylinder head', 'eng', n='Lifting eye bolt')
    dp = A(105.4, -296, 236); da = unit(A(-.12, -.12, .985)); dq = dp - da * 9  # handle measured on photos of the owner's car; the tube to it is estimated: up between water pump and steering pump, just above the belt, as on other BP engines
    part('eng.dipstick', 'Oil dipstick and tube', [(pipe([(98, -186, 2), (108.8, -186, 28), (108.8, -186, 126), (121, -262, 142), (114, -266, 186), (107.5, -271, 211), tuple(dq - da * 9), tuple(dq)], 9, 7, 12) + pipe([tuple(dp + da * 8), tuple(dp + da * 12)], 4) + tor(14, 2.6, tuple(dp + da * 18), (1, 0, .15)), 'steel_zinc'), (box(12, 34, 10, tuple(dp + da * 5), 4, a=tuple(da), x=(1, 0, 0)) + cyl(13.5, 13, tuple(dp - da * 11.5), tuple(da), c=1) - cyl(9.02, 12, tuple(dp - da * 12), tuple(da)), 'plastic_yellow')], 'Engine/Lubrication', mot='eng', src='P/E', pg=[62])


if __name__ == '__main__':
    import sys, time, preview; t = time.time(); build(); print('built', len(REG.parts), 'parts', len(REG.bolts), 'bolts', round(time.time() - t, 1), 's'); tot = {}
    for p in REG.parts: tot[p['geo']] = sum(s.m.num_tri() for s, _ in p['bodies'])
    print(sorted(tot.items(), key=lambda x: -x[1])[:10], sum(tot.values())); o = sys.argv[1]
    preview.show(REG.parts, [(35, 25), (200, 25), (160, 40)], o, REG.bolts, size=(700, 560)); preview.show([p for p in REG.parts if p['id'] not in ('exh.shield',)], [(20, 10), (90, 0), (270, 50)], o.replace('.', '_b.'), REG.bolts, size=(700, 560))
