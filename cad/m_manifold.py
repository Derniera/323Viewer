"""Intake (tube type chamber of the European 1.8), throttle body, fuel rail, exhaust manifold, starter, thermostat, coolant pipes.  Engine frame."""
from core import *
from dims import d
from m_bottom import CY, DK, YF, YR, PF
from bellgeo import STC
from m_head import HZ, TZ, CZ, IST, EST, INP, IPZ, EPZ, XI, XE
SI_, SF, SX, SC, SE = 'Intake/Manifold', 'Fuel/Injection', 'Exhaust/Manifold', 'Cooling/Thermostat and pipes', 'Electrical/Starter'
PC = A(-232, 20, 330)  # reference point of the chamber (throttle flange at y = PC + 143.8)
CHX = -193.  # throttle bore axis x
ZJ, XJ, YJ = 296., -210., (-102., -36., 30., 96.)  # joint between lower manifold and chamber
JB = [(-174, -69), (-246, -69), (-174, 63), (-246, 63), (-210, -143), (-210, 137)]  # joint bolts
VPORT = A(-232, 146, 410)  # vacuum port for the brake booster
STF = frame('-y', (STC[0], 0, STC[1]), (STC[0], YR - 1, STC[1]))  # starter: local x points away from the crank
STT = tuple((STF @ A(50, -20, 122, 1))[:3])  # terminal B


def flange2(pts, r): return CS.batch_hull([CS([circ(2 * r, *p)]) for p in pts])


def port_flange(st, ports, L, H, rs, web):
    b = [slot(L, H, y, z)[0] for y, z in ports] + [circ(2 * rs, y, z) for y, z in st]; r = region(*b)
    for y, z in st:
        j = min(ports, key=lambda q: abs(q[0] - y)); r = r + CS.batch_hull([CS([circ(2 * rs * .92, y, z)]), CS([circ(H * .8, j[0] + np.sign(y - j[0]) * min(abs(y - j[0]), L * .3), j[1])])])
    return r + region(rrect(2 * abs(ports[-1][0]), web, 0)[0])


def intake():
    """lower manifold with four runners, chamber: drum at the throttle end with four curved tubes (shape from photos of BA 1.8 cars)"""
    y4 = sorted(q[0] for q in INP); lo, hi = (-310, -205, 200), (XI + 2, 212, 330); c = Cast(lo, hi, 1.8); v = Cast(lo, hi, 1.8); zj = ZJ
    for y, u in zip(y4, YJ):
        P = [(XI + 2, y, IPZ), (XI - 26, y, IPZ - 1), (-150, .85 * y + .15 * u, IPZ - 5), (-190, .4 * y + .6 * u, 256), (XJ, u, 278), (XJ, u, zj + 2)]; dd = [38, 40, 42, 42, 42, 41]
        c.pipe(P, 1, dd=[q + 9 for q in dd], sp=True, k=7); v.pipe([tuple(A(P[0]) + A(8, 0, 0))] + P[1:-1] + [(XJ, u, zj + 9)], 1, dd=dd, sp=True)
    c.box(80, 272, 13, (XJ, -3, zj - 6.5), 5, k=6)
    for x, y in JB: c.cyl(21, 26, (x, y, zj - 26), r=2, k=5)
    c.cyl(24, 24, (-176, 3, 238), r=2, k=6)  # foot for the stay
    f = port_flange(IST, INP, 72, 54, 10.5, 18); b = c.mesh(tol=.16).cut('z', zj).cut('x', XI - .8)
    fl = S(MF.extrude(f.mirror((0, 1)), 13)).xf(frame('-x', 'y', (XI - .8, 0, IPZ)))  # polygon is (y, z); frame('-x', 'y') has local y = -z
    X = [v.mesh(tol=.16), cyl(6.8, 14, (-176, 3, 237), lab='M8x1.25 stay')] + [cyl(8.6, 40, (XI + 2, y, IPZ + z), '-x', lab='stud hole M8') for y, z in IST] + [cyl(6.8, 40, (x, y, zj + 1), '-z', lab='M8x1.25') for x, y in JB] + [cyl(14, 50, (-126.5, y, 292), (.12, 0, -.99), lab='injector bore 14') for y in y4]
    inj = U([cyl(24, 34, (-127, y, 291.5), (.12, 0, -.99)) for y in y4]); lower = (b + fl + inj) - X
    # chamber
    zc = 368; y0 = PC[1] + 143; lo, hi = (-300, -150, 290), (-128, 206, 436); U_ = Cast(lo, hi, 1.7); W = Cast(lo, hi, 1.7)
    U_.box(80, 272, 13, (XJ, -3, zj + 6.5), 5); U_.cyl(112, y0 - 76, (-204, 76, 362), 'y', r=16, k=6); W.cyl(103, y0 - 92, (-204, 82, 362), 'y', r=13); W.cyl(74, 60, (CHX, y0 - 40, zc - 8), 'y')
    T4 = [[(XJ, YJ[0], zj - 4), (XJ, YJ[0] - 1, zj + 26), (-204, YJ[0] - 2, 352), (-190, YJ[0] + 14, 382), (-180, YJ[0] + 48, 391), (-180, 40, 391), (-180, 92, 389)], [(XJ, YJ[1], zj - 4), (XJ - 1, YJ[1], zj + 24), (-216, YJ[1] - 1, 350), (-226, YJ[1] + 14, 378), (-230, YJ[1] + 46, 386), (-230, 92, 385)],
          [(XJ, YJ[2], zj - 4), (XJ + 1, YJ[2], zj + 10), (-200, YJ[2] + 5, 322), (-188, YJ[2] + 22, 336), (-182, 94, 340)], [(XJ, YJ[3], zj - 4), (XJ, YJ[3], zj + 14), (-208, 102, 336)]]
    for q in T4: U_.pipe(q, 47, sp=True, k=8); W.pipe(q, 40.5, sp=True)
    for x, y in JB: U_.cyl(20, 14, (x, y, zj), r=2, k=5)
    U_.box(96, 14, 96, (CHX, y0 - 7, zc - 8), 7, k=8).cyl(24, 26, tuple(VPORT - A(0, 0, 14)), (0, .25, 1), r=2, k=6)
    ub = U_.mesh(tol=.15).cut('-z', -(zj + .8)).cut('y', y0) - [W.mesh(tol=.16), cyl(11, 60, tuple(VPORT - A(0, 8, 32)), (0, .25, 1))] - [cyl(8.6, 40, (x, y, zj - 5), lab='M8') for x, y in JB] - [cyl(18, 90, (x, y, zj + 14)) for x, y in JB]
    ub = ub - [cyl(6.8, 30, (CHX + sx * 36, y0 + 1, zc - 8 + sz * 36), '-y', lab='M8x1.25 throttle body') for sx in (-1, 1) for sz in (-1, 1)] - [cyl(5, 14, (-148.6, y, 372), '-x', lab='M6') for y in (112, 136)]
    ub = ub + tub(13, 9, 26, tuple(VPORT + A(0, 2.5, 10)), (0, .25, 1))
    return lower, ub, zj, zc, y4, YJ


def exhaust_manifold():
    """4 ports merge to one 3-bolt flange, low at the front of the engine (gearbox side of the middle)"""
    lo, hi = (XE - 2, -190, 20), (236, 190, 292); c = Cast(lo, hi, 1.7); v = Cast(lo, hi, 1.7); C2 = [(EXO[0] - 14, EXO[1] - 13, EXO[2] + 70), (EXO[0] - 14, EXO[1] + 13, EXO[2] + 70)]
    for i, y in enumerate(CY):
        e = C2[0] if i in (0, 3) else C2[1]; m = .55 * y + .45 * e[1]
        q = [(XE, y, EPZ), (XE + 26, y, EPZ - 1), (XE + 62, y * .93 + e[1] * .07, EPZ - 18), (XE + 76, m, 180), (e[0] + 6, e[1] + (12 if y > e[1] else -12) * .5, e[2] + 34), tuple(e)]
        c.pipe(q, 1, dd=[45, 44, 43, 43, 43, 42], sp=True, k=7); v.pipe([(XE - 8, y, EPZ)] + q[1:], 1, dd=[35, 34, 34, 34, 34, 34], sp=True)
    c.pipe([C2[0], EXO + A(-8, -5, 30), EXO], 50, k=14); c.pipe([C2[1], EXO + A(-8, 5, 30), EXO], 50, k=14); v.pipe([C2[0], EXO + A(-8, -5, 30), EXO - A(0, 0, 8)], 40); v.pipe([C2[1], EXO + A(-8, 5, 30), EXO - A(0, 0, 8)], 40)
    c.cyl(28, 26, (EXO[0] + 12, EXO[1], EXO[2] + 66), (.8, .3, .52), r=2, k=6)
    f = port_flange(EST, INP, 66, 46, 11.5, 14); fl = S(MF.extrude(f, 12)).xf(frame('x', 'y', (XE + 1.2, 0, EPZ)))
    tri = ext([(EXO[0] + 44 * cosd(a), EXO[1] + 44 * sind(a), 15) for a in (90, 210, 330)], 12, (0, 0, EXO[2] - 4), 'z', x='x')
    tri = S(MF.extrude(CS.batch_hull([CS([circ(26, 43 * cosd(a), 43 * sind(a))]) for a in (90, 210, 330)] + [CS([circ(70)])]), 12)).at(*EXO).at(0, 0, -4)
    return (c.mesh(tol=.15).cut('-z', -(EXO[2] - 4)).cut('-x', -(XE + 1.2)) + fl + tri) - [v.mesh(tol=.15), cyl(41, 40, EXO - A(0, 0, 10), lab='outlet 41')] - [cyl(10.8, 40, (XE - 1, y, EPZ + z), 'x', lab='stud hole M10') for y, z in EST] - [cyl(10.6, 40, (EXO[0] + 43 * cosd(a), EXO[1] + 43 * sind(a), EXO[2] - 10), lab='M10') for a in (90, 210, 330)] - [cyl(18, 60, (EXO[0] + 42, EXO[1] + 11, EXO[2] + 86), (-.8, -.3, -.52), lab='M18x1.5 oxygen sensor')]


EXO = A(172, 34, 62)  # manifold outlet


def build():
    lo, up, zj, zc, y4, yt = intake()
    part('int.manifold', 'Intake manifold (lower part)', lo, SI_, 'alu_cast', mach=[((0, 0, 1), zj), ((1, 0, 0), XI - .8)], mot='eng', src='P', pg=[241], dims=['bore_pitch'], note='Port flange and stud pattern measured from the gasket; runner paths estimated.'); part('int.chamber', 'Intake chamber with four tubes (upper manifold)', up, SI_, 'alu_cast', mach=[((0, 0, -1), -(zj + .8)), ((0, 1, 0), PC[1] + 143)], mot='eng', src='P', pg=[241], note='Tube type seen on every European BA 1.8 photo found; the US manual shows a box type with VICS shutters.')
    g = region(*[slot(70, 52, y, z)[0] for y, z in INP], *[circ(21, y, z) for y, z in IST], rrect(278, 16)[0]) + CS.batch_boolean([CS.batch_hull([CS([circ(20, y, z)]), CS([circ(20, *min((((1 - .55) * y + .55 * a, (1 - .55) * z + .55 * b) for a, b in INP), key=lambda q: (q[0] - y) ** 2 + (q[1] - z) ** 2))])]) for y, z in IST], m3.OpType.Add) - region(*[slot(52, 34, y, z)[0] for y, z in INP], *[circ(9, y, z) for y, z in IST])
    part('int.gasket', 'Intake manifold gasket', S(MF.extrude(g, .8)).xf(frame('x', 'y', (XI - .8, 0, IPZ))), SI_, 'gasket_steel', mot='eng', src='P'); bolt('ST8x45', [(XI + 18, y, IPZ + z) for y, z in IST], '-x', None, SI_, 'eng', n='Intake manifold stud'); bolt('N8', [(XI - 13.8, y, IPZ + z) for y, z in IST], 'x', (19, 25), SI_, 'eng', n='Intake manifold nut', pg=241)
    g = region(rrect(78, 270, 12, XJ, -3)[0]) - region(*[circ(42, XJ, u) for u in yt], *[circ(9, x, y) for x, y in JB]); part('int.gasket2', 'Chamber gasket', ext(g, .8, (0, 0, zj)), SI_, 'gasket', mot='eng', src='P')
    bolt('FB8x35', [(x, y, zj + 14) for x, y in JB], '-z', (19, 25), SI_, 'eng', n='Intake chamber bolt', pg=241)
    # throttle body (gearbox end of the chamber)
    y0 = PC[1] + 143.8; x0, z0 = CHX, zc - 8; T_ = Cast((x0 - 74, y0 - 2, z0 - 70), (x0 + 66, y0 + 92, z0 + 60), 1.4); T_.box(94, 12, 94, (x0, y0 + 6, z0), 6).cyl(80, 74, (x0, y0, z0), 'y', r=3, k=6).cyl(28, 104, (x0 - 52, y0 + 34, z0), 'x', r=2, k=6).box(66, 46, 40, (x0, y0 + 32, z0 - 48), 5, k=6)
    part('int.throttle', 'Throttle body', [(T_.mesh(tol=.09).cut('-y', -y0) - [cyl(60, 200, (x0, y0 - 20, z0), 'y', lab='throttle bore 60'), cyl(9, 200, (x0 - 100, y0 + 34, z0), 'x', lab='shaft 9')] - [cyl(8.6, 60, (x0 + sx * 36, y0 - 5, z0 + sz * 36), 'y', lab='M8') for sx in (-1, 1) for sz in (-1, 1)], 'alu_cast')], SI_, mot='eng', src='P', pg=[241], note='Bore 60 mm estimated.')
    part('int.butterfly', 'Throttle valve and shaft', [(cyl(8.8, 122, (x0 - 60, y0 + 34, z0), 'x') + cyl(59.6, 2, (x0, y0 + 33, z0), (0, .985, .17)), 'brass'), (cyl(58, 7, (x0 + 58, y0 + 34, z0), 'x', c=1) - tor(58, 4.5, (x0 + 61.5, y0 + 34, z0), 'x') - box(30, 30, 40, (x0 + 60, y0 + 62, z0 - 20)), 'steel_zinc')], SI_, mot='throttle', src='P'); bolt('FB8x30', [(x0 + sx * 36, y0 + 12, z0 + sz * 36) for sx in (-1, 1) for sz in (-1, 1)], '-y', (19, 25), SI_, 'eng', n='Throttle body bolt', pg=241)
    part('int.tps', 'Throttle position sensor', box(16, 44, 34, (x0 - 60, y0 + 34, z0), 5) + box(18, 18, 14, (x0 - 60, y0 + 58, z0 - 14)), SI_, 'plastic_black', mot='eng', pg=[241]); part('int.iac', 'Idle air control (BAC) valve', [(box(64, 44, 26, (x0, y0 + 32, z0 - 82), 5), 'alu_cast'), (cyl(30, 46, (x0 + 8, y0 + 35, z0 - 93), '-x', c=2) + box(20, 16, 14, (x0 - 30, y0 + 32, z0 - 78)), 'plastic_black')], SI_, mot='eng', pg=[241]); bolt('SC5x20', [(x0 + a, y0 + 32 + b, z0 - 95) for a, b in ((-26, -16), (26, 16), (26, -16), (-26, 16))][:0] or [(x0 + 26, y0 + 47, z0 - 95.5), (x0 - 26, y0 + 14.4, z0 - 95.5)], 'z', (2.9, 4.0), SI_, 'eng', n='BAC valve screw', pg=241)
    stay = sheet([(-190, 236), (-160, 236), (-112, 122), (-106.2, 100), (-106.2, 46)], 22, 4, 12, p=(0, 3, 0), a='-y', x='x') - [cyl(10.5, 30, (-120, 3, 58), 'x', lab='M10'), cyl(8.6, 20, (-176, 3, 228), lab='M8')]; part('int.stay', 'Intake manifold stay', stay, SI_, 'steel_zinc', mot='eng', pg=[68, 241]); bolt('FB10x20', (-108.3, 3, 58), 'x', (38, 51), SI_, 'eng', n='Intake manifold stay bolt', pg=68); bolt('FB8x16', (-176, 3, 233.9), 'z', (19, 25), SI_, 'eng', n='Intake manifold stay bolt, upper', pg=68)
    # fuel rail and injectors
    ia = unit(A(.12, 0, -.99)); base = lambda y: A(-126.5, y, 292)
    rl = A(-126.5, 0, 292) - ia * 62
    part('fuel.rail', 'Fuel rail', cyl(22, 309, (rl[0], -149, rl[2]), 'y', c=2) + U([cyl(20, 18, base(y) - ia * 60, ia, c=1) for y in y4]) - [cyl(15, 340, (rl[0], -160, rl[2]), 'y')] - [cyl(13.8, 30, base(y) - ia * 50.3, ia, lab='injector seat 13.8') for y in y4], SF, 'alu_cast', mot='eng', pg=[253, 254], src='E')
    ij = [(rev([(0, 0), (4, 0), (4, 6), (6.4, 6), (6.4, 16), (10.5, 17), (10.5, 38), (6, 39), (6, 56), (0, 56)]), 'steel_zinc'), (cyl(23, 18, (0, 0, 19), c=2) + box(24, 13, 16, (15, 0, 30), 2), 'plastic_green'), (tor(12, 3, (0, 0, 10)) + tor(11, 3.2, (0, 0, 51)), 'rubber')]
    part('fuel.injector', 'Fuel injector', ij, SF, at=[frame(-ia, '-x', base(y) + ia * 6) for y in y4], mot='eng', src='E', pg=[253, 254]); bs = [(-70), (70)]
    part('fuel.railstay', 'Fuel rail bracket', U([sheet([(rl[0] - 7.4, rl[2] - 6.7), (rl[0] - 20, rl[2] - 18), (rl[0] - 20, 296.8)], 20, 4, 6, p=(0, y + PC[1] * 0, 0), a='-y', x='x') for y in (-92.5, 92.5)]), SF, 'steel_zinc', mot='eng'); bolt('FB8x25', [(rl[0] - 6, y, rl[2] + 6) for y in (-92.5, 92.5)], ia, (19, 25), SF, 'eng', n='Fuel rail bolt', pg=253)
    rg = A(rl[0] - 17, 0, rl[2] + 3); part('fuel.regulator', 'Fuel pressure regulator', [(rev([(0, 0), (11, 0), (11, 5), (22, 6), (22, 10), (19, 12), (16, 27, 4), (0, 29)], (rg[0], -159, rg[2]), '-y') + cyl(5, 12, (rg[0], -187, rg[2]), '-y') + pipe([(rg[0] - 6, -154, rg[2]), (rg[0] - 6, -154, rg[2] - 34)], 9) + box(40, 9.6, 23, (rl[0] - 9, -154, rl[2] + 1.5), 4), 'zinc')], SF, mot='eng', src='E', pg=[253, 254]); bolt('FB6x16', (rl[0] + 5, -159, rl[2] - 5), 'y', (7.9, 10.7), SF, 'eng', n='Pressure regulator screw', pg=254)
    part('ele.injduct', 'Injector harness duct', box(24, 268, 9, (-139, 2, 378), r=3) - box(20, 264, 7, (-139, 2, 378.8)) + U([box(8, 14, 6, (-128, y, 372)) for y in (-92.5, 92.5)]), SF, 'plastic_black', mot='eng', src='P')
    # exhaust manifold
    part('exh.manifold', 'Exhaust manifold', exhaust_manifold(), SX, 'iron_exh', mach=[((-1, 0, 0), -(XE + 1.2)), ((0, 0, -1), -(EXO[2] - 4))], mot='eng', src='P', pg=[260, 261], note='9 studs and port shape measured from the gasket. Runner paths follow photos (4 into 2 into 1).')
    g = region(*[slot(68, 48, y, z)[0] for y, z in INP], *[circ(25, y, z) for y, z in EST], rrect(278, 20)[0], rrect(37, 43, 5, 92.7, 0)[0], rrect(37, 43, 5, -92.7, 0)[0]) + CS.batch_boolean([CS.batch_hull([CS([circ(24, y, z)]), CS([circ(24, *min((((1 - .55) * y + .55 * a, (1 - .55) * z + .55 * b) for a, b in INP), key=lambda q: (q[0] - y) ** 2 + (q[1] - z) ** 2))])]) for y, z in EST], m3.OpType.Add) - region(*[slot(50, 30.5, y, z)[0] for y, z in INP], *[circ(11.8, y, z) for y, z in EST], rrect(22.6, 30.5, 3, 92.7, 0)[0], rrect(22.6, 30.5, 3, -92.7, 0)[0]); part('exh.gasket', 'Exhaust manifold gasket', S(MF.extrude(g, 1.2)).xf(frame('x', 'y', (XE, 0, EPZ))), SX, 'gasket_steel', mot='eng', src='P', pg=[260])
    bolt('ST10x48r', [(XE - 18, y, EPZ + z) for y, z in EST], 'x', None, SX, 'eng', n='Exhaust manifold stud'); bolt('N10r', [(XE + 13.2, y, EPZ + z) for y, z in EST], '-x', (39, 47), SX, 'eng', n='Exhaust manifold nut', pg=260)
    hs = Cast((XE + 6, -190, 60), (272, 190, 300), 2.0); ol = [(-172, 292, 16), (172, 292, 16), (182, 236, 30), (140, 170, 50), (84, 128, 40), (76, 70, 10), (-8, 70, 10), (-22, 128, 40), (-110, 176, 50), (-180, 240, 30)]
    hs.ext(ol, 98, (XE + 8, 0, 0), 'x', x='y', r=36); hs.box(8, 74, 70, (XE + 106, 34, 214), 3, k=3)
    o = hs.copy(); o.D = o.D + 1.6; hb = hs.mesh(tol=.12) - o.mesh(tol=.12) - [box(120, 400, 400, (XE + 62 - 92, 0, 180)), box(300, 400, 60, (180, 0, 96 - 30))]
    hb = hb - [cyl(7, 200, (XE + 60, y, z), 'x', lab='M6') for y, z in ((-116, 246), (126, 246), (34, 122))]; hb = hb - cyl(33, 70, (EXO[0] + 33, EXO[1] + 8, EXO[2] + 80), (.8, .3, .52)); part('exh.shield', 'Exhaust manifold insulator (heat shield)', hb, SX, 'steel_alum', mot='eng', src='P', pg=[260]); 
    import numpy as _n
    for y, z in ((-116, 246), (126, 246), (34, 122)):
        r = hb.m.ray_cast((300, y + 5.5, z), (60, y + 5.5, z)); part(f'exh.shieldpost.{int(y)}.{int(z)}', 'Insulator post on the exhaust manifold', tub(13, 5.2, 34, (300 - 240 * r[0].distance - 1.9, y, z), '-x'), SX, 'iron_exh', mot='eng', src='E') if z > 160 else None; bolt('FB6x12', (300 - 240 * r[0].distance + .3, y, z), '-x', (7.9, 10.7), SX, 'eng', n='Insulator bolt', pg=260)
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
    bq = route('cool.bypass', [tuple(ni + A(0, 3, 0)), tuple(ni + A(0, 20, 1)), (128, -150, 140), (120, -90, 150), (116, 40, 152), (118, 60, 152), (124, 150, 172), (126, 190, 192), (120, 214, 206), (112, 238, 216)], 18, 2, 2)
    part('cool.bypass', 'Water bypass pipe', pipe(bq, 18, 15.5, sp=True), SC, 'steel_zinc', mot='eng', src='M/E', pg=[83])
    u5 = min(range(len(bq)), key=lambda k: abs(bq[k][1] - 60)); pb = A(*bq[u5]); zt_ = pb[2] - 8.9; part('cool.bypassbr', 'Bracket of the bypass pipe', box(3, 26, zt_ - 111, (101.7, 60, (zt_ + 111) / 2)) + box(max(pb[0] - 100.2, 6) + 5, 26, 3, ((pb[0] + 5 + 100.2) / 2, 60, zt_ - 1.5)) - cyl(12.7, 20, (92, 60, 125), 'x'), SC, 'steel_zinc', mot='eng', src='E'); bolt('FB12x25', (103.3, 60, 125), '-x', (64, 89), SC, 'eng', n='Water bypass pipe bolt', pg=83)
    # starter (rear side, on the bell housing)
    F = STF
    with place(F):
        part('ele.starter', 'Starter motor', [(cyl(74, 104, (0, 0, 40), c=2) + cyl(70, 14, (0, 0, 144), r=5), 'paint_black'), (rev([(0, -14), (27, -14), (34, -2), (40, 6), (40, 40), (0, 40)]) + cyl(52, 40, (0, -46, 0) if False else (42, -26, 0), r=3) + S(MF.extrude(CS.batch_hull([CS([circ(84)]), CS([circ(26, 0, -56)]), CS([circ(26, 0, 56)])]), 11)) - [cyl(10.6, 40, (0, s * 56, -5), lab='M10') for s in (-1, 1)], 'alu_cast'), (cyl(50, 66, (42, -26, 34), c=2), 'zinc'), (cyl(30, 12, (42, -26, 100), c=1) + cyl(8, 20, (50, -20, 104)) + cyl(8, 20, (34, -34, 104)), 'plastic_black')], SE, mot='eng', src='P', pg=[378], note='Size from photos.')
        part('ele.pinion', 'Starter pinion', gear(9, 2.5, 18, x=.3) - cyl(12, 40, (0, 0, -5)) , SE, 'steel', at=T(0, 0, -28), mot='eng'); bolt('FB10x45', [(0, s * 56, 11) for s in (-1, 1)], '-z', (32, 46), SE, 'eng', n='Starter bolt', pg=378); bolt('N8', (50, -20, 116), '-z', (9.8, 11.7), SE, 'eng', n='Starter terminal B nut', pg=378)
    hk = lambda p, x: ext([rrect(22, 64, 8), disc(13, 0, 18), disc(8.6, 0, -22)], 4, p, 'x', x=x)
    hf = sheet([(112, 282), (112, 316, 10), (128, 336, 10), (128, 384)], 30, 4, 8, a='-y', x='x', p=(0, -160, 0)) - [ext(slot(34, 15, y=0, a=90)[0] if False else slot(15, 34)[0], 40, (110, -160, 361), 'x', x='y'), cyl(8.6, 30, (100, -160, 296), 'x')]
    part('eng.hook_f', 'Engine lifting eye, front', hf, 'Engine/Cylinder head', 'steel_zinc', mot='eng', src='P'); part('eng.hook_r', 'Engine lifting eye, rear', hk((-122.3, 190.5, 312), 'y'), 'Engine/Cylinder head', 'steel_zinc', mot='eng', src='P'); bolt('FB8x20', (114, -160, 296), '-x', (19, 25), 'Engine/Cylinder head', 'eng', n='Lifting eye bolt'); bolt('FB8x20', (-122.3, 190.5, 290), 'x', (19, 25), 'Engine/Cylinder head', 'eng', n='Lifting eye bolt')
    part('eng.dipstick', 'Oil dipstick and tube', [(pipe([(98, -186, 2), (108.8, -186, 28), (108.8, -186, 246), (132, -202, 288), (158, -222, 318)], 9, 7, 26) + box(10, 16, 2, (119, -186, 262.6)), 'steel_zinc'), (tor(24, 6, (166, -227, 344), 'x') + cyl(12, 18, (158, -222, 316), (.42, -.28, .86), c=1), 'plastic_yellow')], 'Engine/Lubrication', mot='eng', src='P', pg=[62])


if __name__ == '__main__':
    import sys, time, preview; t = time.time(); build(); print('built', len(REG.parts), 'parts', len(REG.bolts), 'bolts', round(time.time() - t, 1), 's'); tot = {}
    for p in REG.parts: tot[p['geo']] = sum(s.m.num_tri() for s, _ in p['bodies'])
    print(sorted(tot.items(), key=lambda x: -x[1])[:10], sum(tot.values())); o = sys.argv[1]
    preview.show(REG.parts, [(35, 25), (200, 25), (160, 40)], o, REG.bolts, size=(700, 560)); preview.show([p for p in REG.parts if p['id'] not in ('exh.shield',)], [(20, 10), (90, 0), (270, 50)], o.replace('.', '_b.'), REG.bolts, size=(700, 560))
