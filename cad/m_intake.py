"""Intake of the BP 1.8 with VICS (variable inertia charging): lower manifold, dynamic chamber with shutter valves, throttle body, idle valve,
vacuum parts, fuel rail.  Engine frame.
Shape: exploded view F2-7 of the manual (page 241) and photos of 323 BA 1.8 engines whose cameras were solved (reference/vics, about +-8 mm).
The chamber with four separate tubes seen on many photos belongs to the 1.5."""
from core import *
from m_bottom import CY, YF, YR
from m_head import HZ, TZ, IST, INP, IPZ, XI, PCVP, PCVA
SI_, SV, SF = 'Intake/Manifold', 'Intake/VICS and vacuum', 'Fuel/Injection'
ZJ = 265.; YJ = (-84., -21., 53., 119.)  # joint plane of the two halves, runner positions in it
XR_, XP = -338., -296.  # axis of the long runners and of the shutter ports in the joint
JR = dict(R1=(-324., -123.), R2=(-355., -55.), R3=(-342., 15.), R4=(-355., 85.), R5=(-324., 153.), F1=(-270., 15.), F2=(-268., 85.), F3=(-225., -65.), F4=(-184., -22.), F5=(-250., 172.), F6=(-186., 157.))
THX, THZ, YT = -252., 371., 203.  # throttle axis and flange face
TB4 = [(THX + sx * 33, THZ + sz * 32.5) for sx in (-1, 1) for sz in (1, -1)]  # throttle body fastening 66 x 65
WIN = (-231., -24., 56., 37.)  # window between plenum and the pocket in the lower manifold
BP0, BP1 = A(-349, 177, 379), A(-339, 208, 404)  # brake booster pipe: knee and end
SZ = 292.  # shutter shaft height
ACT = A(-284., -129., 356.); POT = A(-229., -116., 380.)  # actuator diaphragm, top of the vacuum chamber
n1 = unit(A(.25, -.55, .8)); N1 = A(-206, -50, 374); NE = tuple(N1 + n1 * 20 + A(-9, -8, 5))  # vacuum nipple on the timing end: foot, direction, end
BAC = A(THX + 4, YT + 38, THZ - 66); BACD = unit(A(.5, .866, 0))  # idle valve, direction of its air pipe
CHX = THX  # used by the air hose


def y4(): return sorted(q[0] for q in INP)


def outline(g=9.):
    """common outline of the joint (x, y): two lobes for the runner pairs, window frame, triangular extension under the throttle end"""
    sl = lambda u, r: [CS([circ(2 * r, XR_, u)]), CS([circ(2 * r, XP, u)])]; c = lambda k, d=22: CS([circ(d, *JR[k])]); h = CS.batch_hull
    r = h(sl(YJ[0], 20.5 + g) + sl(YJ[1], 20.5 + g)) + h(sl(YJ[2], 20.5 + g) + sl(YJ[3], 20.5 + g)) + h([c('R3', 26), c('F1', 24)]) + h([c('R3', 24), CS([circ(40, XR_, YJ[1])]), CS([circ(40, XR_, YJ[2])])])
    r = r + h([c('R1'), CS([circ(34, -318, YJ[0])])]) + h([c('R5'), CS([circ(34, -318, YJ[3])])]) + h([c('R2'), CS([circ(30, -330, -55)])]) + h([c('R4'), CS([circ(30, -330, 85)])])
    w = CS([rrect(WIN[2] + 17, WIN[3] + 17, 7, WIN[0], WIN[1])[0]]); r = r + w + h([c('F3', 20), CS([circ(26, -238, -43)])]) + h([c('F4'), CS([circ(28, -206, -22)])]) + h([c('F3', 20), CS([circ(20, -262, -77)])])
    e = h([c('F2'), c('F5'), c('F6')]) - h([CS([circ(10, -243, 104)]), CS([circ(10, -240, 149)]), CS([circ(10, -212, 145)])]); return r + e


def main_loop(cs): return max(cs.to_polygons(), key=lambda q: abs(area2(np.asarray(q))))


def passages(v, z0, z1, dy=0.):
    for u in YJ: v.ext(np.asarray(CS.batch_hull([CS([circ(41, XR_, u)]), CS([circ(41, XP, u)])]).to_polygons()[0]), z1 - z0, (0, 0, z0), 'z', r=.1)


def lower():
    lo, hi = (-388, -204, 146), (XI + 2, 214, ZJ + 16); c, v = Cast(lo, hi, 1.7), Cast(lo, hi, 1.7); Y = y4()
    for y, u in zip(Y, YJ):
        P = [(XI + 2, y, IPZ), (XI - 24, y, IPZ - 2), (-165, .82 * y + .18 * u, 238), (-222, .4 * y + .6 * u, 215), (-276, .06 * y + .94 * u, 209), (-318, u, 220), (XR_, u, 247), (XR_, u, ZJ + 14)]; dd = [38, 40, 41, 41, 41, 41, 41, 41]
        c.pipe(P, 1, dd=[q + 9 for q in dd], sp=True, k=7); v.pipe([tuple(A(P[0]) + A(8, 0, 0))] + P[1:], 1, dd=dd, sp=True)
        Q = [(XP, u, ZJ + 14), (XP, u, ZJ - 16), (XP + 14, .03 * y + .97 * u, 224), (-262, .12 * y + .88 * u, 211)]; c.pipe(Q, 50, sp=True, k=7); v.pipe(Q, 41, sp=True)
    c.ext(np.asarray(main_loop(outline())), 12, (0, 0, ZJ - 12), 'z', r=1.5, k=5)
    for n, d, h in (('R1', 21, 26), ('R2', 21, 30), ('R3', 21, 28), ('R4', 21, 30), ('R5', 21, 26), ('F2', 18, 18), ('F4', 22, 36), ('F6', 22, 46), ('F5', 20, 26)): c.cyl(d, h, (*JR[n], ZJ - h), r=2, k=6)
    c.cap((-250, 125, 226), (-250, 172, 252), 15, k=8).cap((-190, 131, 236), (-186, 157, 250), 18, k=8).cap((-186, -38, 238), (-184, -22, 250), 18, k=6)
    c.box(WIN[2] + 10, WIN[3] + 10, 30, (WIN[0], WIN[1], ZJ - 15), 4, k=6)
    for y in (-92.5, 0, 92.5): c.box(46, 7, 30, (XI - 24, y, IPZ + 4), 2, k=5)  # ribs behind the head flange
    for y in (-92.5, 92.5): c.cyl(21, 30, (-154, y, ZJ - 28), r=1, k=7).box(12, 84, 12, (-152, y, 250), 3, k=6)  # feet of the fuel rail posts
    c.box(50, 84, 38, (-232, 166, 196), 7, k=9)  # arm for the exhaust gas recirculation valve, closed with a plate on this car
    for x, y in ((-248, 116), (-247, 64)): c.cyl(25, 44, (x, y, 160), r=2, k=8)  # feet for the stay
    c.cyl(20, 26, (-304, -83, 176), r=2, k=6)
    for x, y in ((-199, -136), (-160, -147)): c.cyl(14, 38, (x, y, 222), r=1.5, k=6)  # feet for the solenoid valves
    fl = S(MF.extrude(port_flange(IST, INP, 72, 54, 10.5, 18).mirror((0, 1)), 13)).xf(frame('-x', 'y', (XI - .8, 0, IPZ)))
    inj = U([cyl(24, 34, (-127, y, 291.5), (.12, 0, -.99)) for y in Y] + [cyl(21, 342 - ZJ + 8, (-154, y, ZJ - 8), d2=17, c=.6) for y in (-92.5, 92.5)] + [cyl(14, 18, (x, y, 254), c=.6) for x, y in ((-199, -136), (-160, -147))]); b = c.mesh(tol=.14).cut('z', ZJ).cut('x', XI - .8) + fl + inj
    v.box(WIN[2], WIN[3], 40, (WIN[0], WIN[1], ZJ - 24 + 20), 3)
    M8 = [cyl(6.8, 24, (*JR[k], ZJ + 1), '-z', lab='M8x1.25') for k in ('R1', 'R2', 'R3', 'R4', 'R5', 'F4', 'F6')]
    X = [v.mesh(tol=.14)] + M8 + [cyl(8.6, 40, (*JR[k], ZJ - 30), lab='M8') for k in ('F1', 'F3')] + [cyl(8, 9, (*JR[k], ZJ + .5), '-z', lab='dowel 8') for k in ('F2', 'F5')]
    X += [cyl(8.6, 40, (XI + 2, y, IPZ + z), '-x', lab='stud hole M8') for y, z in IST] + [cyl(14, 50, (-126.5, y, 292), (.12, 0, -.99), lab='injector bore 14') for y in Y] + [cyl(6.8, 26, (-154, y, 343), '-z', lab='M8x1.25 fuel rail') for y in (-92.5, 92.5)]
    X += [cyl(8.5, 26, (x, y, 159), 'z', lab='M10x1.5 stay') for x, y in ((-248, 116), (-247, 64))] + [cyl(6.8, 20, (-304, -83, 175), 'z', lab='M8x1.25')] + [cyl(5, 20, (x, y, 273), '-z', lab='M6x1.0') for x, y in ((-199, -136), (-160, -147))]
    X += [cyl(6.8, 20, (-232 + s * 17, 209, 196), '-y', lab='M8x1.25') for s in (-1, 1)] + [cyl(16, 26, (-232, 209, 196), '-y')] + [box(9, 13, 24, (XI - 4, y, IPZ - 6), 3) for y in (-92.5, 0, 92.5)]
    return b - X


def port_flange(st, ports, L, H, rs, web):
    b = [slot(L, H, y, z)[0] for y, z in ports] + [circ(2 * rs, y, z) for y, z in st]; r = region(*b)
    for y, z in st:
        j = min(ports, key=lambda q: abs(q[0] - y)); r = r + CS.batch_hull([CS([circ(2 * rs * .92, y, z)]), CS([circ(H * .8, j[0] + np.sign(y - j[0]) * min(abs(y - j[0]), L * .3), j[1])])])
    return r + region(rrect(2 * abs(ports[-1][0]), web, 0)[0])


def chamber():
    """dynamic chamber: plenum with four humped runners cast on, shutter ports in its floor"""
    lo, hi = (-392, -152, ZJ - 6), (-166, YT + 2, 442); c, v, p = Cast(lo, hi, 1.7), Cast(lo, hi, 1.7), Cast(lo, hi, 1.7)
    p.ext([(-317, 290, 8), (-199, 284, 10), (-201, 350, 60), (-207, 397, 26), (-226, 408, 22), (-252, 395, 34), (-317, 367, 12)], 224, (0, 160, 0), '-y', x='x', r=9)  # plenum
    p.box(62, 62, 66, (-292, -81, 322), 14, k=12).cap((-256, 120, 352), (THX, YT - 4, THZ), 88, 84, k=16)
    i = p.copy(); i.D = i.D + 4.6; c.join(p, 6)
    for u in YJ:
        P = [(XR_, u, ZJ - 6), (XR_ - 1, u, 298), (XR_ - 3, u + 1, 334), (XR_ + 7, u + 8, 364), (-303, u + 20, 384), (-266, u + 38, 387), (-228, u + 55, 382)]; c.pipe(P, 48.5, sp=True, k=5); v.pipe(P, 40, sp=True)
        c.cyl(47, 40, (XP, u, ZJ - 2), r=2, k=5); v.cyl(36, 70, (XP, u, ZJ - 6), r=1)
    v.join(i, 3); passages(v, ZJ - 6, ZJ + 12)
    c.ext(np.asarray(main_loop(outline())), 14, (0, 0, ZJ), 'z', r=1.5, k=4)
    c.cyl(21.5, 328 - ZJ, (*JR['R2'], ZJ), d2=20, r=1, k=5)  # the high bolt boss between runners 1 and 2
    for n in ('R1', 'R3', 'R4', 'R5'): c.cyl(21, 15.6, (*JR[n], ZJ), r=2, k=4)
    c.cyl(24, 17, (*JR['F4'], ZJ), r=2, k=4).box(18, 26, 62, (-197, -22, ZJ + 36), 6, k=7); c.cyl(24, 17, (*JR['F6'], ZJ), r=2, k=4).box(18, 26, 80, (-199, 157, ZJ + 45), 6, k=7)
    c.box(WIN[2] + 14, 72, 66, (WIN[0] + 2, WIN[1] - 11, ZJ + 33), 8, k=7); v.box(WIN[2], WIN[3], 50, (WIN[0], WIN[1], ZJ + 19), 3)
    c.box(10, 28, 58, (-196, 108, 356), 3, k=4)  # pad of the accelerator cable bracket
    c.box(20, 30, 12, (-197, 32, 297), 4, k=4)  # flat pad on the lower front edge
    c.ext([(-49, -34, 9), (-34, -48, 9), (22, -48, 9), (49, -24, 9), (49, 48, 9), (-49, 48, 9)], 14, (THX, YT, THZ), '-y', x='x', r=2, k=6).cyl(22, 34, (-286, 177, 379), '-x', r=2, k=7).cyl(16, 10, (-233, 161, 402), r=2, k=4).cyl(15, 14, (-206, -50, 374), (.25, -.55, .8), r=2, k=4)
    c.cyl(15, 16, (-198, -56, 312), '-y', r=2, k=4).cyl(15, 16, (-198, -56, 330), '-y', r=2, k=4).cyl(20, 32, (-246, -60, 284), '-y', r=2, k=5)
    c.box(20, 12, 34, (XP, -115, 300), 4, k=5).box(20, 12, 34, (XP, 146, 300), 4, k=5)  # bearings of the shutter shaft
    c.cyl(16, 12, (-312, -110, 321), '-y', r=1, k=4).cyl(16, 12, (-312, -110, 341), '-y', r=1, k=4).cyl(16, 13.7, (-206, -55, 352), '-y', r=1, k=4).cyl(14, 1.6, (-228, 22, 408), r=.6, k=1)
    v.cyl(62, 44, (THX, YT + 4, THZ), '-y', r=1)
    b = c.mesh(tol=.13).cut('-z', -(ZJ + .8)).cut('y', YT)
    X = [v.mesh(tol=.14)] + [cyl(8.6, 80, (*JR[k], ZJ - 2), lab='M8') for k in ('R1', 'R2', 'R3', 'R4', 'R5', 'F4', 'F6')] + [cyl(6.8, 15.5, (*JR[k], ZJ), 'z', lab='M8x1.25') for k in ('F1', 'F3')] + [cyl(8, 9, (*JR[k], ZJ), 'z', lab='dowel 8') for k in ('F2', 'F5')]
    X += [cyl(20, 40, (*JR[k], z)) for k, z in (('R1', ZJ + 15.6), ('R3', ZJ + 15.6), ('R4', ZJ + 15.6), ('R5', ZJ + 15.6), ('F4', ZJ + 17), ('F6', ZJ + 17))]
    X += [cyl(6.8, 22, (x, YT + 1, z), '-y', lab='M8x1.25 throttle body') for x, z in TB4] + [cyl(5, 13, (-190, 108, z), '-x', lab='M6x1.0') for z in (343, 369)] + [cyl(5, 13, (-313, -123, z), 'y', lab='M6x1.0') for z in (321, 341)] + [cyl(5, 13, (-206, -70, 352), 'y', lab='M6x1.0')]
    X += [cyl(8.2, 290, (XP, -126, SZ), 'y', lab='shutter shaft 8'), cyl(15.8, 34, (-322, 177, 379), 'x', lab='brake booster pipe 16'), cyl(5, 30, (-233, 161, 412), '-z'), cyl(5, 34, tuple(N1 + n1 * 16), tuple(-n1)), cyl(5, 26, (-198, -73, 312), 'y'), cyl(5, 26, (-198, -73, 330), 'y'), cyl(13, 50, (-246, -94, 284), 'y', lab='crankcase ventilation')]
    return b - X


def build():
    lo, up = lower(), chamber(); zs = ZJ + .8
    part('int.manifold', 'Intake manifold (lower part)', lo, SI_, 'alu_cast', mach=[((0, 0, 1), ZJ), ((1, 0, 0), XI - .8)], mot='eng', src='P', pg=[241, 239], dims=['bore_pitch'], note='Port flange and stud pattern measured from the gasket; runner paths and joint from photos of 1.8 engines and the exploded view (about +-8 mm).')
    part('int.chamber', 'Dynamic chamber (upper manifold, VICS)', up, SI_, 'alu_cast', mach=[((0, 0, -1), -zs), ((0, 1, 0), YT)], mot='eng', src='P', pg=[241, 242], tq=[19, 25], note='Below 4900 rpm the shutter valves are closed and every cylinder breathes through its long runner; above it they open a short way into the chamber.')
    g = region(*[slot(70, 52, y, z)[0] for y, z in INP], *[circ(21, y, z) for y, z in IST], rrect(278, 16)[0]) + CS.batch_boolean([CS.batch_hull([CS([circ(20, y, z)]), CS([circ(20, *min((((1 - .55) * y + .55 * a, (1 - .55) * z + .55 * b) for a, b in INP), key=lambda q: (q[0] - y) ** 2 + (q[1] - z) ** 2))])]) for y, z in IST], m3.OpType.Add) - region(*[slot(52, 34, y, z)[0] for y, z in INP], *[circ(9, y, z) for y, z in IST])
    part('int.gasket', 'Intake manifold gasket', S(MF.extrude(g, .8)).xf(frame('x', 'y', (XI - .8, 0, IPZ))), SI_, 'gasket_steel', mot='eng', src='P', pg=[241]); bolt('ST8x45', [(XI + 18, y, IPZ + z) for y, z in IST], '-x', None, SI_, 'eng', n='Intake manifold stud'); bolt('N8', [(XI - 13.8, y, IPZ + z) for y, z in IST], 'x', (19, 25), SI_, 'eng', n='Intake manifold nut', pg=241)
    lobe = lambda a, b: CS.batch_hull([CS([circ(41, x, YJ[a])]) for x in (XR_, XP)]) + CS.batch_hull([CS([circ(41, x, YJ[b])]) for x in (XR_, XP)]) + CS([rrect(30, YJ[b] - YJ[a], 0, (XR_ + XP) / 2, (YJ[a] + YJ[b]) / 2)[0]])
    g = outline() - lobe(0, 1) - lobe(2, 3) - CS([rrect(WIN[2], WIN[3], 3, WIN[0], WIN[1])[0]]) - region(*[circ(9, *q) for q in JR.values()])
    part('int.gasket2', 'Chamber gasket', S(MF.extrude(g, .8)).at(0, 0, ZJ), SI_, 'gasket_steel', mot='eng', src='P', pg=[241, 242], note='Two openings, one for each pair of runners. Fit it with the bead facing as shown in the manual.')
    bolt('ST8x45', [(*JR[k], ZJ - 20) for k in ('R1', 'R5')], 'z', None, SI_, 'eng', n='Chamber stud'); bolt('N8', [(*JR[k], ZJ + 15.6) for k in ('R1', 'R5')], '-z', (19, 25), SI_, 'eng', n='Chamber nut', pg=241)
    bolt('FB8x35', [(*JR[k], ZJ + 15.6) for k in ('R3', 'R4')] + [(*JR[k], ZJ + 17) for k in ('F4', 'F6')], '-z', (19, 25), SI_, 'eng', n='Chamber bolt', pg=241); bolt('FB8x80', (*JR['R2'], 328), '-z', (19, 25), SI_, 'eng', n='Chamber bolt, long', pg=241); bolt('FB8x25', [(*JR[k], ZJ - 12) for k in ('F1', 'F3')], 'z', (19, 25), SI_, 'eng', n='Chamber bolt, from below', pg=241)
    for k in ('F2', 'F5'): part(f'int.dowel.{k}', 'Locating pin of the chamber', cyl(7.98, 15, (*JR[k], ZJ - 7), c=.6), SI_, 'steel', mot='eng', src='E', note='Holes seen in the exploded view; whether they carry pins or bolts is not visible.')
    part('int.egrplate', 'Blanking plate (no EGR valve)', ext([rrect(50, 38, 7), circ(8.6, -17, 0), circ(8.6, 17, 0)], 6, (-232, 208, 196), 'y', x='x'), SI_, 'alu_cast', mot='eng', src='P', pg=[241], note='European 1.8 engines were seen both with a plate and with an EGR valve in this place. Please compare with your car.'); bolt('FB8x16', [(-232 + s * 17, 214, 196) for s in (-1, 1)], '-y', (19, 25), SI_, 'eng', n='Blanking plate bolt')
    # pipes and nipples pressed into the chamber
    part('int.boosterpipe', 'Brake booster connection pipe', pipe([(-304, 177, 379), tuple(BP0), tuple(BP1)], 15.8, 12.4, 17) + tub(17.4, 12.4, 3, tuple(BP1 - unit(BP1 - BP0) * 7), tuple(unit(BP1 - BP0))), SI_, 'steel_zinc', mot='eng', src='P', pg=[241])
    np_ = lambda a, b, d=6.4, r=6: pipe([tuple(a), tuple(b[0])] + [tuple(q) for q in b[1:]], d, 3.2, r) + tub(7.4, 3.2, 2, tuple(A(b[-1]) - unit(A(b[-1]) - A(a if len(b) == 1 else b[-2])) * 4), tuple(unit(A(b[-1]) - A(a if len(b) == 1 else b[-2]))))
    part('int.nipples', 'Vacuum nipples of the chamber', [(np_((-233, 161, 400), [(-233, 161, 422), (-245, 154, 439)]) + np_(N1, [N1 + n1 * 20, NE]) + np_((-198, -60, 312), [(-198, -92, 312)]) + np_((-198, -60, 330), [(-198, -92, 330)]) + tub(13, 10, 34, (-246, -84, 284), '-y'), 'steel_zinc')], SV, mot='eng', src='P', pg=[241])
    # shutter valves
    part('int.vicsshaft', 'Shutter shaft with four valves (VICS)', [(cyl(8, 281, (XP, -131, SZ), 'y'), 'steel'), (U([cyl(35.4, 1.6, (XP, u, SZ - .8)) for u in YJ]), 'brass'), (box(27, 3, 12, (XP + 5.7, -129, SZ + 5.7), 2, a=(-.7071, 0, .7071), x=(.7071, 0, .7071)) + cyl(6, 8, (XP + 12, -127, SZ + 12), '-y'), 'steel_zinc')], SV, mot='vics', src='M/P', pg=[241, 242], note='Drawn closed (below 4900 rpm). One valve for each cylinder.')
    part('int.vicsplug', 'End cover of the shutter shaft', cyl(15, 4, (XP, 152.2, SZ), 'y', c=1), SV, 'steel_zinc', mot='eng', src='P')
    with place(T(*ACT)):
        part('int.actuator', 'Shutter valve actuator', [(rev([(0, 24), (12, 24, 4), (19, 20, 6), (21, 6, 3), (28, 3), (28, -3), (21, -5, 3), (20, -26, 6), (8, -28), (8, -24), (0, -24)]) + pipe([(0, 0, 20), (0, 0, 33), (2, -22, 35)], 6.4, 0, 6) - cyl(4.6, 13, (0, -4.6, -29)), 'steel_zinc')], SV, mot='eng', src='M/P', pg=[241, 242], note='Test with a hand vacuum pump: the rod starts to move at 4.0 kPa and is fully pulled in at 25.3 kPa.')
        part('int.actrod', 'Rod of the shutter valve actuator', cyl(4, 34, (0, -4.6, -52)) + box(8, 5, 10, (0, -4.6, -52), 1) - cyl(6.2, 20, (0, 4, -52), '-y'), SV, 'steel', mot='vicr', src='E')
        fc = -122 - ACT[1] - .4; part('int.actbracket', 'Bracket of the shutter valve actuator', (box(58, 34, 2.6, (-9, -2, -29.4), 3) + box(20, 2.6, 42, (-29, fc - 1.3, -25), 3)) - [cyl(16.4, 9, (0, 0, -33))] - [cyl(6.6, 20, (-29, fc + 5, z - ACT[2]), '-y', lab='M6') for z in (321, 341)], SV, 'steel_zinc', mot='eng', src='P')
    bolt('FB6x14', [(-313, -122.4 - 2.6, z) for z in (321, 341)], 'y', (7.9, 10.7), SV, 'eng', n='Actuator bracket bolt')
    # vacuum chamber (reservoir with a one-way valve) in its spring clip
    with place(T(*POT)):
        part('int.vacpot', 'Vacuum chamber (VICS)', [(rev([(0, 0), (22, 0, 3), (24, -8), (24, -18), (29, -19), (29, -25), (24, -26), (23, -74, 5), (0, -76)]) + pipe([(0, 0, -4), (0, 0, 9), (-6, -4, 27)], 6.6, 0, 6) + cyl(7, 14, (14, -8, -75), '-z'), 'plastic_black')], SV, mot='eng', src='M/P', pg=[241, 243], note='Vacuum store. Blowing into port A must be blocked, port B must let air through (manual page F2-9).')
        cl = lambda z: pipe([(17, 46, z), (17, 25, z), (25.4, 12, z), (25.6, -6, z), (17, -21, z), (4, -29, z), (-2, -40, z)], 3.2, 0, 8) + pipe([(-9, 46, z), (-14, 30, z), (-25.4, 12, z), (-25.6, -6, z), (-17, -21, z), (-6, -29, z), (-4, -40, z)], 3.2, 0, 8)
        part('int.potclip', 'Spring clip of the vacuum chamber', cl(-40) + cl(-58) + box(48, 2.6, 40, (9, 46, -44), 4) - cyl(6.6, 20, (23, 54, -28), '-y', lab='M6'), SV, 'steel_spring', mot='eng', src='P')
    bolt('FB6x14', (-206, POT[1] + 44.7, 352), 'y', (7.9, 10.7), SV, 'eng', n='Vacuum chamber clip bolt')
    # VICS and PRC solenoid valves on one bracket
    sb = [(-199, -136), (-160, -147)]; m = A(np.mean(sb, 0).tolist() + [272.]); ex = unit(A(39, -11, 0)); F = frame('z', tuple(ex), tuple(m))
    part('int.solbracket', 'Bracket of the solenoid valves', (box(56, 24, 2.6, (0, -2, 1.3), 4) + box(50, 2.6, 34, (0, -13, 16), 3)).xf(F) - [cyl(6.6, 20, (x, y, 265), lab='M6') for x, y in sb], SV, 'steel_zinc', mot='eng', src='M/P', pg=[241]); bolt('FB6x14', [(x, y, 274.6) for x, y in sb], '-z', (7.9, 10.7), SV, 'eng', n='Solenoid bracket bolt', pg=241)
    for k, (n, t) in enumerate((('vics', 'VICS solenoid valve'), ('prc', 'PRC solenoid valve (fuel pressure regulator control)'))):
        s = -12 + 24 * k; part(f'ele.sol_{n}', t, [((box(21, 22, 30, (s, -25.4, 18), 3) + box(13, 15, 13, (s, -43, 24), 2)).xf(F), 'plastic_black'), ((cyl(6.4, 16, (s, -24, 32)) + cyl(6.4, 15, (s, -24, 4), '-z')).xf(F), 'plastic_black')], SV, mot='eng', src='M/P', pg=[241, 243, 276], note='Energised below 4900 rpm: vacuum closes the shutter valves.' if k == 0 else 'Cuts the vacuum to the fuel pressure regulator for a short time after a hot start.')
    vac(F)
    throttle(); rail()


RG = (-150.93, 0., 356.38)  # pressure regulator axis


def vac(F):
    """small vacuum hoses (3.5 x 7.5 mm)"""
    q = lambda x, y, z: tuple((F @ A(x, y, z, 1))[:3]); pt = lambda *a: tuple(POT + A(*a)); at = lambda *a: tuple(ACT + A(*a)); e1 = A(*NE); d1 = unit(e1 - N1 - n1 * 20)
    H = lambda id, n, pts, **k: part(id, n, pipe(route(id, pts, 7.6, **k), 7.6, 6.2, sp=True), SV, 'rubber', mot='eng', src='M/P', pg=[241])
    du = unit(A(-.7, -.62, .34)); cv = e1 + d1 * 6 + du * 34
    H('vac.1a', 'Vacuum hose, chamber to one-way valve', [tuple(e1 - d1 * 9), tuple(e1 + d1 * 2), tuple(cv - du * 26), tuple(cv - du * 11.4)], a=2, b=2)
    part('vac.check', 'One-way valve', [(cyl(17, 11, tuple(cv - du * 11), tuple(du), c=1) + cyl(5.8, 16, tuple(cv - du * 26), tuple(du)), 'plastic_white'), (cyl(17, 9, tuple(cv), tuple(du), c=1) + cyl(5.8, 15, tuple(cv + du * 9), tuple(du)), 'plastic_green')], SV, mot='eng', src='P', pg=[241], note='White side towards the chamber.')
    H('vac.1b', 'Vacuum hose, one-way valve to vacuum chamber', [tuple(cv + du * 9.5), tuple(cv + du * 24), tuple(cv + du * 34 + A(-2, -8, 6)), pt(-26, -16, 52), pt(-10, -7, 42), pt(-5.6, -3.7, 24), pt(-2.4, -1.6, 15)])
    H('vac.2', 'Vacuum hose, vacuum chamber to VICS solenoid', [pt(14, -8, -78), pt(14, -8, -96), q(-30, -30, 52), q(-13, -26, 54), q(-12, -24, 33)])
    H('vac.3', 'Vacuum hose, VICS solenoid to shutter actuator', [q(-12, -24, 3), q(-12, -24, -16), q(-44, -52, -20), at(24, -52, -30), at(10, -52, 20), at(2.6, -30, 35.4), at(1, -10, 34.2)])
    a = PCVA; part('eng.pcvhose', 'Crankcase ventilation hose (PCV valve to chamber)', pipe(route('eng.pcvhose', [tuple(PCVP + a * 26), tuple(PCVP + a * 48), tuple(PCVP + a * 66 + A(-6, -4, -6)), (-188, -176, 380), (-226, -166, 312), (-244, -144, 286), (-246, -128, 284), (-246, -108, 284), (-246, -90, 284)], 19, 2, 3), 19, 12.6, sp=True), SI_, 'rubber', mot='eng', src='P', pg=[241, 62])
    H('vac.4', 'Vacuum hose, chamber to PRC solenoid', [(-198, -78, 312), (-198, -98, 312), q(24, -2, 60), q(12, -20, 58), q(12, -24, 33)])
    H('vac.5', 'Vacuum hose, PRC solenoid to fuel pressure regulator', [q(12, -24, 3), q(12, -24, -14), (-150, -192, 252), (-141, -216, 292), (-148, -223, 338), (RG[0], -212, RG[2]), (RG[0], -188.5, RG[2])])
    part('vac.cap', 'Cap on the second vacuum nipple', cyl(10.4, 15, (-198, -80, 330), '-y', c=1) - cyl(7.5, 12.6, (-198, -79.8, 330), '-y'), SV, 'rubber', mot='eng', src='E', pg=[241], note='With EGR the hose of the EGR solenoid valves sits here.')


def throttle():
    x0, z0, y0 = THX, THZ, YT + .8; Yb = y0 + 36
    part('int.tbgasket', 'Throttle body gasket', ext([rrect(96, 94, 9), circ(61), *[circ(9, x - x0, z - z0) for x, z in TB4]], .8, (x0, y0, z0), '-y', x='x'), SI_, 'gasket_steel', mot='eng', src='M', pg=[241])
    T_ = Cast((x0 - 76, y0 - 2, z0 - 60), (x0 + 72, y0 + 80, z0 + 54), 1.35); T_.box(98, 13, 96, (x0, y0 + 6.5, z0), 9).cyl(76, 58, (x0, y0, z0), 'y', r=3, k=7).cyl(70.6, 74, (x0, y0, z0), 'y', r=1, k=2).cyl(25, 118, (x0 - 60, Yb, z0), 'x', r=2, k=7)
    T_.box(92, 60, 13, (x0 + 4, y0 + 37, z0 - 44.5), 4, k=6).box(60, 40, 40, (x0 + 4, y0 + 30, z0 - 30), 6, k=8).cap((x0 + 30, y0 + 14, z0 + 30), (x0 + 34, y0 + 40, z0 + 34), 18, 15, k=5).tor(70.6, 3, (x0, y0 + 70, z0), 'y', k=1)
    b = T_.mesh(tol=.08).cut('-y', -y0).cut('-z', -(z0 - 50)) - [cyl(60, 200, (x0, y0 - 20, z0), 'y', lab='throttle bore 60'), cyl(9, 200, (x0 - 100, Yb, z0), 'x', lab='shaft 9'), cyl(64, 12, (x0, y0 + 66, z0), 'y')] - [cyl(8.6, 60, (x, y0 - 5, z), 'y', lab='M8') for x, z in TB4] - [cyl(19, 60, (x, y0 + 13, z), 'y') for x, z in TB4] - [cyl(4.2, 16, (BAC[0] + a, BAC[1] + b_, z0 - 51), 'z', lab='M5x0.8') for a, b_ in ((-40, -24), (40, -24), (-40, 24), (40, 24))]
    part('int.throttle', 'Throttle body', b, SI_, 'alu_cast', mot='eng', src='P', pg=[241, 243], note='Bore 60 mm estimated from photos; fastening 66 x 65 mm.')
    pr = 25.; w = (cyl(2 * pr, 8, (x0 + 71, Yb, z0), 'x', c=1) - tor(2 * pr, 4.6, (x0 + 75, Yb, z0), 'x')) + cyl(16, 14, (x0 + 58, Yb, z0), 'x')
    part('int.butterfly', 'Throttle valve, shaft and cable pulley', [(cyl(8.8, 152, (x0 - 72, Yb, z0), 'x') + cyl(59.6, 2, (x0, Yb - 1, z0), (0, .985, .17)), 'brass'), (w - box(30, 34, 44, (x0 + 75, Yb + 34, z0 + 22)), 'steel_zinc')], SI_, mot='throttle', src='P', pg=[241])
    part('int.tbspring', 'Return spring', tor(29, 2, (x0 + 60, Yb, z0), 'x') + tor(29, 2, (x0 + 62.4, Yb, z0), 'x') + tor(29, 2, (x0 + 64.6, Yb, z0), 'x') + box(13, 2, 2.4, (x0 + 60, Yb, z0 + 13)), SI_, 'steel_spring', mot='eng', src='P')
    bolt('ST8x50', [(x, YT - 18, z) for x, z in TB4[::2]], 'y', None, SI_, 'eng', n='Throttle body stud'); bolt('N8', [(x, y0 + 13, z) for x, z in TB4[::2]], '-y', (19, 25), SI_, 'eng', n='Throttle body nut', pg=241); bolt('FB8x30', [(x, y0 + 13, z) for x, z in TB4[1::2]], '-y', (19, 25), SI_, 'eng', n='Throttle body bolt', pg=241)
    F = frame('-x', (0, .82, .57), (x0 - 60.6, Yb, z0)); part('int.tps', 'Throttle position sensor', [((ext(slot(58, 34)[0], 16) + box(24, 26, 17, (40, 0, 9), 3)).xf(F), 'plastic_black')], SI_, mot='eng', src='P', pg=[241]); bolt('SC4x20', [tuple((F @ A(a, 0, 16, 1))[:3]) for a in (-21, 21)], 'x', (1.6, 2.4), SI_, 'eng', n='Throttle position sensor screw')
    c = Cast(BAC - A(60, 44, 24), BAC + A(76, 72, 24), 1.3); c.box(92, 60, 26, tuple(BAC + A(0, 0, 2)), 5).box(50, 40, 30, tuple(BAC + A(-10, 0, -3)), 6, k=5).cyl(38, 26, tuple(BAC + A(40, -4, -2)), 'x', r=2, k=5).cyl(23, 34, tuple(BAC + A(18, 26, -2) - BACD * 6), tuple(BACD), r=1, k=4).cyl(12, 24, tuple(BAC + A(-38, 26, -4)), 'y', r=1, k=3).cyl(12, 24, tuple(BAC + A(-18, 26, -4)), 'y', r=1, k=3)
    b = c.mesh(tol=.08).cut('z', z0 - 51.6) - [cyl(5.4, 60, tuple(BAC + A(a, b_, -30)), lab='M5') for a, b_ in ((-40, -24), (40, -24), (-40, 24), (40, 24))] - [cyl(12, 30, tuple(BAC + A(a, b_, -8)), '-z') for a, b_ in ((-40, -24), (40, -24), (-40, 24), (40, 24))] - [cyl(16.4, 40, tuple(BAC + A(18, 26, -2) + BACD * 6), tuple(BACD))]
    nz = lambda x: tuple(BAC + A(x, 46, -4)); part('int.iac', 'Idle air control (BAC) valve', [(b + cyl(19.5, 36, tuple(BAC + A(18, 26, -2) + BACD * 26), tuple(BACD), c=1) - cyl(16.4, 70, tuple(BAC + A(18, 26, -2) + BACD * 6), tuple(BACD)) + U([cyl(9.6, 26, nz(x), 'y', c=1) for x in (-38, -18)]) - [cyl(7, 40, tuple(BAC + A(x, 36, -4)), 'y') for x in (-38, -18)], 'alu_cast'), (cyl(33, 40, tuple(BAC + A(62, -4, -2)), 'x', c=3) + box(17, 24, 15, tuple(BAC + A(88, 18.5, -2)), 2), 'plastic_black')], SI_, mot='eng', src='M/P', pg=[241], note='Bypasses the throttle valve at idle; warmed by coolant.')
    part('int.iacgasket', 'Gasket of the BAC valve', ext([rrect(90, 58, 5), rrect(40, 20, 6), *[circ(6, a, b_) for a, b_ in ((-40, -24), (40, -24), (-40, 24), (40, 24))]], .8, (BAC[0], BAC[1], z0 - 50.9), 'z', x='x'), SI_, 'gasket', mot='eng', pg=[241]); bolt('SC5x30', [tuple(BAC + A(a, b_, -8)) for a, b_ in ((-40, -24), (40, -24), (-40, 24), (40, 24))], 'z', (2.9, 4.0), SI_, 'eng', n='BAC valve screw', pg=241)
    # stay between the two feet under the manifold and the block
    s = sheet([(-272, 158), (-232, 158, 14), (-130, 24, 26), (-116.4, -14)], 78, 4, 14, p=(0, 90.5, 0), a='-y', x='x')
    s = s + U([tub(20, 10.6, 5.4, (-114.6 + 1.6, y, 0), 'x') for y in (116, 65)]) - [cyl(10.6, 30, (x, y, 145), lab='M10') for x, y in ((-248, 116), (-247, 64))] - [cyl(10.6, 60, (-150, y, 0), 'x', lab='M10') for y in (116, 65)] - [ext(slot(44, 20, ang=0)[0], 60, (-176, 90, 60), (.82, 0, .57), x='y')]
    part('int.stay', 'Intake manifold stay', s, SI_, 'paint_black', mot='eng', src='M/P', pg=[241, 68], note='Plate between the manifold and the block; remove it to reach the starter and the alternator.')
    bolt('FB10x25', [(x, y, 156) for x, y in ((-248, 116), (-247, 64))], 'z', (38, 51), SI_, 'eng', n='Intake manifold stay bolt, upper', pg=241); bolt('FB10x30', [(-119, y, 0) for y in (116, 65)], 'x', (38, 51), SI_, 'eng', n='Intake manifold stay bolt', pg=241)
    # accelerator cable bracket on the front of the chamber
    br = sheet([(-190.8, 382), (-190.8, 328)], 28, 3, p=(0, 108, 0), a='-y', x='x') + sheet([(-192.3, 94.8), (-180, 94.8), (-167, 94.8)], 34, 3, 5, a='z', x='x', p=(0, 0, 345)) - [cyl(6.6, 20, (-200, 108, z), 'x', lab='M6') for z in (343, 369)] - cyl(10.4, 20, (-177, 85, 346), 'y')
    part('int.cablebr', 'Accelerator cable bracket', br, SI_, 'steel_zinc', mot='eng', src='P', pg=[241, 244]); bolt('FB6x14', [(-189.3, 108, z) for z in (343, 369)], '-x', (7.9, 10.7), SI_, 'eng', n='Cable bracket bolt')


def rail():
    """fuel rail, injectors, pressure regulator"""
    Y = y4(); ia = unit(A(.12, 0, -.99)); base = lambda y: A(-126.5, y, 292); rl = base(0) - ia * 62
    ear = U([box(32, 24, 9, (rl[0] - 17, y, 347.5), 4) for y in (-92.5, 92.5)])
    part('fuel.rail', 'Fuel rail', cyl(22, 309, (rl[0], -149, rl[2]), 'y', c=2) + ear + U([cyl(20, 18, base(y) - ia * 60, ia, c=1) for y in Y]) - [cyl(15, 340, (rl[0], -160, rl[2]), 'y')] - [cyl(13.8, 30, base(y) - ia * 50.3, ia, lab='injector seat 13.8') for y in Y] - [cyl(8.6, 30, (-154, y, 335), lab='M8') for y in (-92.5, 92.5)], SF, 'alu_cast', mot='eng', pg=[253, 254], src='P')
    ij = [(rev([(0, 0), (4, 0), (4, 6), (6.4, 6), (6.4, 16), (10.5, 17), (10.5, 38), (6, 39), (6, 56), (0, 56)]), 'steel_zinc'), (cyl(23, 18, (0, 0, 19), c=2) + box(24, 13, 16, (15, 0, 30), 2), 'plastic_green'), (tor(12, 3, (0, 0, 10)) + tor(11, 3.2, (0, 0, 51)), 'rubber')]
    part('fuel.injector', 'Fuel injector', ij, SF, at=[frame(-ia, '-x', base(y) + ia * 6) for y in Y], mot='eng', src='E', pg=[253, 254])
    part('fuel.railspacer', 'Insulator under the fuel rail', tub(18, 8.8, 1., (-154, 0, 342)), SF, 'plastic_black', at=[T(0, y, 0) for y in (-92.5, 92.5)], mot='eng', src='E'); bolt('FB8x25', [(-154, y, 352) for y in (-92.5, 92.5)], '-z', (19, 25), SF, 'eng', n='Fuel rail bolt', pg=253)
    rg = A(*RG); part('fuel.regulator', 'Fuel pressure regulator', [(rev([(0, 0), (11, 0), (11, 5), (22, 6), (22, 10), (19, 12), (16, 27, 4), (0, 29)], (rg[0], -159, rg[2]), '-y') + cyl(5, 12, (rg[0], -187, rg[2]), '-y') + pipe([(rg[0] - 6, -154, rg[2]), (rg[0] - 6, -154, rg[2] - 34)], 9) + box(40, 9.6, 23, (rl[0] - 9, -154, rl[2] + 1.5), 4), 'zinc')], SF, mot='eng', src='E', pg=[253, 254]); bolt('FB6x16', (rl[0] + 5, -159, rl[2] - 5), 'y', (7.9, 10.7), SF, 'eng', n='Pressure regulator screw', pg=253)
    # injector harness: tube behind the rail with a plug for every injector
    hz = A(-170, 0, 318); b = pipe([(hz[0], -130, hz[2]), (hz[0], 172, hz[2]), (hz[0] + 6, 196, hz[2] - 6)], 11, 0, 20); pl = []
    for y in Y: f = frame(-ia, '-x', base(y) + ia * 6); p0 = (f @ A(27, 0, 30, 1))[:3]; pl.append(pipe([tuple(p0 + A(4, 0, 0)), tuple(p0 + A(-8, 0, 2)), (hz[0] + 2, y + 10, hz[2])], 6.4, 0, 6))
    part('ele.injharness', 'Injector wiring', [(b + U(pl), 'rubber')], SF, mot='eng', src='P', pg=[254], note='Unplug the four injector plugs before removing the rail.')


if __name__ == '__main__':
    import sys, time, preview; t = time.time(); build(); print('built', len(REG.parts), 'parts', len(REG.bolts), 'bolts', round(time.time() - t, 1), 's'); o = sys.argv[1]
    for p in REG.parts:
        n = sum(s.m.num_tri() for s, _ in p['bodies']); bad = [m for s, m in p['bodies'] if s.m.is_empty()]; print(p['id'], n, 'EMPTY' if bad else '', len(p['bodies'][0][0].m.decompose()), end=' | ')
    print(); preview.show(REG.parts, [(35, 30), (200, 20), (110, 15), (270, 10)], o, REG.bolts, size=(760, 620))
