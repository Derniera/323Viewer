"""Intake of the BP 1.8 with VICS (variable inertia charging): lower manifold, dynamic chamber with shutter valves, throttle body, idle valve,
vacuum parts, fuel rail.  Engine frame.
Shape: exploded view F2-7 of the manual (page 241) and photos of 323 BA 1.8 engines whose cameras were solved (reference/vics, about +-8 mm).
The chamber with four separate tubes seen on many photos belongs to the 1.5."""
from core import *; import layout as L_
from m_bottom import CY, YF, YR
from m_head import HZ, TZ, IST, INP, IPZ, XI, PCVP, PCVA
SI_, SV, SF = 'Intake/Manifold', 'Intake/VICS and vacuum', 'Fuel/Injection'
CH = R('y', -L_.LEAN, (-270, 0, 265)); CHI = np.linalg.inv(CH)  # frame of the chamber -> engine frame.  Chamber, throttle body and joint sit level in the car, the engine leans (photos of the owner's car)
def ce(*p): return tuple(float(v) for v in (CH @ A(*p, 1))[:3])  # chamber -> engine
def ec(*p): return tuple(float(v) for v in (CHI @ A(*p, 1))[:3])  # engine -> chamber
def dce(*v): return CH[:3, :3] @ A(*v)
def dec(*v): return CHI[:3, :3] @ A(*v)


# all coordinates down to CLP are in the chamber frame
ZJ = 265.; YJ = (-68., -18., 52., 113.)  # joint plane of the two halves, runner positions in it
XR_, XP = -338., -296.  # axis of the long runners and of the shutter ports in the joint
JR = dict(R1=(-324., -105.), R2=(-355., -42.), R3=(-342., 17.), R4=(-355., 83.), R5=(-324., 147.), F1=(-270., 17.), F2=(-268., 83.), F3=(-225., -56.), F4=(-177., -30.), F5=(-250., 154.), F6=(-171., 140.))
THX, THZ, YT = -231., 348., 188.  # throttle axis and flange face
TB4 = [(THX + sx * 33, THZ + sz * 32.5) for sx in (-1, 1) for sz in (1, -1)]  # throttle body fastening 66 x 65
SHV, SHW = 21., -3.  # throttle shaft: distance from the flange face, height against the bore
WIN = (-231., -21., 56., 33.)  # window between plenum and the pocket in the lower manifold
BPD_ = unit(A(-.42, .8, .43)); BP1 = A(-297, 178, 366) + BPD_ * 9; BP0 = BP1 - BPD_ * 30  # brake booster pipe: end, direction, knee
SZ = 292.  # shutter shaft height
YA_ = -106.  # face of the bosses for the actuator bracket
ACT = A(-265., -118., 336.); POT = A(-211., -107., 383.3)  # actuator diaphragm, top of the vacuum chamber
N1, NE = A(-205.8, -55., 378.), A(-209., -67.5, 378.5)  # vacuum nipple at the belt end: knee and end
SVA = unit(A(.22, .955, .209)); _z = unit(A(0, 0, 1) - SVA * SVA[2]); SVF = frame(tuple(_z), tuple(np.cross(SVA, _z)), (96.4, -340.7, 418.5))  # solenoid valves, car coordinates: y = axis away from the plug, origin = nipple of the upper valve (photos 4, 8, 14)
CV0, CVD = A(-231, -79.5, 380.5), unit(A(-.90, -.40, .13))  # one-way valve: green end and direction towards the white end (photos 7, 8, 14)
NP2 = A(-209., 151., 389.)  # nipple of the vapour hose
BAC = A(-255., 236., 281.)  # idle valve, middle of the body
BACA = A(-226., 272., 258.), unit(A(.97, .2, .12))  # its air pipe: foot and direction
BACN = [A(-281., 258., 275.), A(-262., 258., 275.)]  # its two coolant nipples
BACP = A(-188., 262., 279.), unit(A(.27, .72, .64))  # its plug: foot and direction
CLP, CLD = A(-146.8, 83., 355.8), unit(A(.01, .953, -.303))  # accelerator cable where the bracket holds it, direction to the throttle body
QC = A(-141.5, YT + SHV, THZ + SHW)  # middle of the cable quadrant


IJB, IJA = (-122., 266.), unit(A(.42, 0, -.9075))  # injector seat in the manifold (x, z) and its direction
RLY, RLX, RLZ = (-93.5, -.5, 93.5), -138., 317.  # bolts of the fuel rail: y, x, seat height (measured on the owner's photos)
def y4(): return sorted(q[0] for q in INP)


def outline(g=9.):
    """common outline of the joint (x, y): two lobes for the runner pairs, window frame, triangular extension under the throttle end"""
    sl = lambda u, r: [CS([circ(2 * r, XR_, u)]), CS([circ(2 * r, XP, u)])]; c = lambda k, d=22: CS([circ(d, *JR[k])]); h = CS.batch_hull
    r = h(sl(YJ[0], 20.5 + g) + sl(YJ[1], 20.5 + g)) + h(sl(YJ[2], 20.5 + g) + sl(YJ[3], 20.5 + g)) + h([c('R3', 26), c('F1', 24)]) + h([c('R3', 24), CS([circ(40, XR_, YJ[1])]), CS([circ(40, XR_, YJ[2])])])
    r = r + h([c('R1'), CS([circ(34, -318, YJ[0])])]) + h([c('R5'), CS([circ(34, -318, YJ[3])])]) + h([c('R2'), CS([circ(30, -330, JR['R2'][1])])]) + h([c('R4'), CS([circ(30, -330, JR['R4'][1])])])
    w = CS([rrect(WIN[2] + 17, WIN[3] + 17, 7, WIN[0], WIN[1])[0]]); r = r + w + h([c('F3', 20), CS([circ(26, -238, -37)])]) + h([c('F4'), CS([circ(28, -204, -27)])]) + h([c('F3', 20), CS([circ(20, -262, -68)])])
    e = h([c('F2'), c('F5'), c('F6')]) - h([CS([circ(10, -243, 100)]), CS([circ(10, -238, 135)]), CS([circ(10, -203, 130)])]); return r + e


def main_loop(cs): return max(cs.to_polygons(), key=lambda q: abs(area2(np.asarray(q))))


def passages(v, z0, z1, dy=0.):
    for u in YJ: v.ext(np.asarray(CS.batch_hull([CS([circ(41, XR_, u)]), CS([circ(41, XP, u)])]).to_polygons()[0]), z1 - z0, (0, 0, z0), 'z', r=.1)


def lower():
    """lower manifold, drawn in the chamber frame; everything that belongs to the cylinder head comes from the engine frame through ec()"""
    lo, hi = (-388, -204, 140), (XI + 46, 214, ZJ + 40); c, v = Cast(lo, hi, 1.7), Cast(lo, hi, 1.7); Y = y4(); xe, ye, ze = tuple(dec(1, 0, 0)), (0, 1, 0), tuple(dec(0, 0, 1))
    for y, u in zip(Y, YJ):
        P = [ec(XI + 2, y, IPZ), ec(XI - 24, y, IPZ - 2), ec(-165, .82 * y + .18 * u, 238), ec(-222, .4 * y + .6 * u, 213), ec(-276, .06 * y + .94 * u, 206), (-318, u, 214), (XR_, u, 243), (XR_, u, ZJ + 14)]; dd = [38, 40, 41, 41, 41, 41, 41, 41]
        c.pipe(P, 1, dd=[q + 9 for q in dd], sp=True, k=7); v.pipe([ec(XI + 10, y, IPZ)] + P[1:], 1, dd=dd, sp=True)
        Q = [(XP, u, ZJ + 14), (XP, u, ZJ - 16), (XP + 14, .03 * y + .97 * u, 224), ec(-262, .12 * y + .88 * u, 208)]; c.pipe(Q, 50, sp=True, k=7); v.pipe(Q, 41, sp=True)
    c.ext(np.asarray(main_loop(outline())), 12, (0, 0, ZJ - 12), 'z', r=1.5, k=5)
    for n, d, h in (('R1', 21, 26), ('R2', 21, 30), ('R3', 21, 28), ('R4', 21, 30), ('R5', 21, 26), ('F2', 18, 18), ('F4', 22, 40), ('F6', 22, 44), ('F5', 20, 26)): c.cyl(d, h, (*JR[n], ZJ - h), r=2, k=6)
    c.cap((-250, 118, 224), (-250, 154, 252), 15, k=8).cap(ec(-186, 118, 236), (JR['F6'][0] - 4, 138, 248), 18, k=8).cap(ec(-186, -44, 236), (JR['F4'][0], -30, 244), 18, k=6)
    c.box(WIN[2] + 10, WIN[3] + 10, 30, (WIN[0], WIN[1], ZJ - 15), 4, k=6)
    for y in (-92.5, 0, 92.5): c.box(46, 7, 30, ec(XI - 24, y, IPZ + 4), 2, k=5, a=ze, x=xe)  # ribs behind the head flange
    for y in RLY: c.cyl(21, 30, ec(RLX, y, ZJ - 28), ze, r=1, k=7)  # feet of the fuel rail posts
    c.box(50, 84, 38, ec(-232, 166, 196), 7, k=9, a=ze, x=xe)  # arm for the exhaust gas recirculation valve, closed with a plate on this car
    for x, y in ((-248, 116), (-247, 64)): c.cyl(25, 44, ec(x, y, 160), ze, r=2, k=8)  # feet for the stay
    c.cyl(20, 26, ec(-304, -83, 176), ze, r=2, k=6)
    for x, y in ((-199, -136), (-160, -147)): c.cyl(14, 38, ec(x, y, 222), ze, r=1.5, k=6)  # feet for the solenoid valves
    fl = S(MF.extrude(port_flange(IST, INP, 72, 54, 10.5, 18).mirror((0, 1)), 13)).xf(CHI @ frame('-x', 'y', (XI - .8, 0, IPZ)))
    inj = U([cyl(24, 30, (IJB[0], y, IJB[1]), tuple(IJA)) for y in Y] + [cyl(21, RLZ - 10 - ZJ + 8, (RLX, y, ZJ - 8), d2=18, c=.6) for y in RLY] + [cyl(14, 18, (x, y, 254), c=.6) for x, y in ((-199, -136), (-160, -147))]).xf(CHI)
    b = c.mesh(tol=.14).cut('z', ZJ).cut(xe, float(np.dot(xe, ec(XI - .8, 0, 0)))) + fl + inj
    v.box(WIN[2], WIN[3], 40, (WIN[0], WIN[1], ZJ - 24 + 20), 3)
    M8 = [cyl(6.8, 24, (*JR[k], ZJ + 1), '-z', lab='M8x1.25') for k in ('R1', 'R2', 'R3', 'R4', 'R5', 'F4', 'F6')]
    X = [v.mesh(tol=.14)] + M8 + [cyl(8.6, 40, (*JR[k], ZJ - 30), lab='M8') for k in ('F1', 'F3')] + [cyl(8, 9, (*JR[k], ZJ + .5), '-z', lab='dowel 8') for k in ('F2', 'F5')]
    E = [cyl(8.6, 40, (XI + 2, y, IPZ + z), '-x', lab='stud hole M8') for y, z in IST] + [cyl(14, 50, (IJB[0], y, IJB[1] + .5), tuple(IJA), lab='injector bore 14') for y in Y] + [cyl(6.8, 26, (RLX, y, RLZ - 9), '-z', lab='M8x1.25 fuel rail') for y in RLY]
    E += [cyl(8.5, 26, (x, y, 159), 'z', lab='M10x1.5 stay') for x, y in ((-248, 116), (-247, 64))] + [cyl(6.8, 20, (-304, -83, 175), 'z', lab='M8x1.25')] + [cyl(5, 20, (x, y, 273), '-z', lab='M6x1.0') for x, y in ((-199, -136), (-160, -147))]
    E += [cyl(6.8, 20, (-232 + s * 17, 209, 196), '-y', lab='M8x1.25') for s in (-1, 1)] + [cyl(16, 26, (-232, 209, 196), '-y')] + [box(9, 13, 24, (XI - 4, y, IPZ - 6), 3) for y in (-92.5, 0, 92.5)]
    E += [box(60, 420, 60, (-138, 0, RLZ + 20.05))]  # nothing of the casting stands above the seat of the fuel rail
    return b - X - [e.xf(CHI) for e in E]


def port_flange(st, ports, L, H, rs, web):
    b = [slot(L, H, y, z)[0] for y, z in ports] + [circ(2 * rs, y, z) for y, z in st]; r = region(*b)
    for y, z in st:
        j = min(ports, key=lambda q: abs(q[0] - y)); r = r + CS.batch_hull([CS([circ(2 * rs * .92, y, z)]), CS([circ(H * .8, j[0] + np.sign(y - j[0]) * min(abs(y - j[0]), L * .3), j[1])])])
    return r + region(rrect(2 * abs(ports[-1][0]), web, 0)[0])


def chamber():
    """dynamic chamber: plenum with four curved runners cast on, shutter ports in its floor.  Course of the runners solved from their outlines in six photos of the owner's car (3 px), front face, nipples, bracket and flange measured"""
    lo, hi = (-392, -118, ZJ - 6), (-150, YT + 2, 416); c, v, p = Cast(lo, hi, 1.7), Cast(lo, hi, 1.7), Cast(lo, hi, 1.7)
    p.ext([(-306, 292, 10), (-182, 302, 8), (-179, 345, 40), (-186, 371, 22), (-206, 382.5, 22), (-252, 384, 26), (-288, 371, 24), (-314, 342, 20)], 196, (0, 156, 0), '-y', x='x', r=12)  # plenum
    p.box(78, 42, 84, (-221, -39, 324), 10, k=8).box(56, 62, 46, (-300, -62, 300), 10, k=8).cap((-243, 112, 338), (THX, YT - 4, THZ), 84, 84, k=14)  # lower corner at the belt end, way to the throttle body
    i = p.copy(); i.D = i.D + 4.6; c.join(p, 6)
    for u in YJ:
        f = lambda x: u + .285 * (x - XR_) ** 2 / 100; P = [(XR_, u, ZJ - 6), (XR_, u, 283)] + [(x, f(x), z) for x, z in ((-334, 305), (-327, 323), (-318, 338), (-306, 351), (-293, 360), (-278, 367), (-264, 371.5), (-250, 373.5), (-237, 373), (-224, 367), (-213, 355), (-206, 338))]; dd = [48.5, 47, 45] + [43.5] * 11
        c.pipe(P, 1, dd=dd, sp=True, k=5); v.pipe(P, 1, dd=[41, 40, 37.5] + [35.5] * 11, sp=True)
        c.cyl(47, 40, (XP, u, ZJ - 2), r=2, k=5); v.cyl(36, 70, (XP, u, ZJ - 6), r=1)
    v.join(i, 3); v.cap((-179, 139, 360), (-172, 139, 290), 45, k=3, sub=True); passages(v, ZJ - 6, ZJ + 12)  # wall behind the hollow
    c.ext(np.asarray(main_loop(outline())), 14, (0, 0, ZJ), 'z', r=1.5, k=4)
    c.cyl(21.5, 328 - ZJ, (*JR['R2'], ZJ), d2=20, r=1, k=5)  # the high bolt boss between runners 1 and 2
    for n in ('R1', 'R3', 'R4', 'R5'): c.cyl(21, 15.6, (*JR[n], ZJ), r=2, k=4)
    c.cyl(24, 17, (*JR['F4'], ZJ), r=2, k=4).box(18, 26, 50, (-190, -33, ZJ + 28), 6, k=7); c.cyl(25, 17, (*JR['F6'], ZJ), r=2, k=4).box(22, 34, 66, (-187, 153, ZJ + 38), 7, k=8)
    c.box(WIN[2] + 14, 66, 66, (WIN[0] + 2, WIN[1] - 8, ZJ + 33), 8, k=7); v.box(WIN[2], WIN[3], 50, (WIN[0], WIN[1], ZJ + 19), 3)
    c.box(20, 30, 58, (-183, 105, 359), 9, k=4)  # pad of the accelerator cable bracket
    c.ext([(-43, -43, 10), (43, -43, 10), (43, 43, 10), (-43, 43, 10)], 12, (THX, YT, THZ), '-y', x='x', r=2, k=5).cyl(22, 40, (-262, BP0[1] - 1, BP0[2] - 3), '-x', r=2, k=7)
    c.ell(17, 17, 17, (NP2[0], NP2[1], NP2[2] - 5), k=2).cyl(17, 4, (-219, 19, 380.6), r=.8, k=1).cyl(14, 10, (N1[0], N1[1], 356), r=2, k=4).box(5.4, 5.4, 5, (-197, 171, 382.5), .6)
    c.box(14, 24, 38, (-184, -40, 350), 4, k=4).cyl(20, 24, (-246, -50, 284), '-y', r=2, k=5)
    c.box(20, 12, 34, (XP, -97, 300), 4, k=5).box(20, 12, 34, (XP, 140, 300), 4, k=5)  # bearings of the shutter shaft
    c.cyl(16, 14, (-312, YA_ + 14, 321), '-y', r=1, k=4).cyl(16, 14, (-312, YA_ + 14, 341), '-y', r=1, k=4).cyl(16, 7, (-206, POT[1] + 51.6, 337), '-y', r=1, k=4)
    c.cap((-179, 139, 360), (-172, 139, 298), 35, k=5, sub=True)  # hollow beside the bracket
    v.cyl(56, 44, (THX, YT + 4, THZ), '-y', r=1)
    b = c.mesh(tol=.13).cut('-z', -(ZJ + .8)).cut('y', YT)
    X = [v.mesh(tol=.14)] + [cyl(8.6, 80, (*JR[k], ZJ - 2), lab='M8') for k in ('R1', 'R2', 'R3', 'R4', 'R5', 'F4', 'F6')] + [cyl(6.8, 15.5, (*JR[k], ZJ), 'z', lab='M8x1.25') for k in ('F1', 'F3')] + [cyl(8, 9, (*JR[k], ZJ), 'z', lab='dowel 8') for k in ('F2', 'F5')]
    X += [cyl(20, 40, (*JR[k], z)) for k, z in (('R1', ZJ + 15.6), ('R3', ZJ + 15.6), ('R4', ZJ + 15.6), ('R5', ZJ + 15.6), ('F4', ZJ + 17), ('F6', ZJ + 17))]
    X += [cyl(6.8, 22, (x, YT + 1, z), '-y', lab='M8x1.25 throttle body') for x, z in TB4] + [cyl(5, 16, (-172, 105, z), '-x', lab='M6x1.0') for z in (349, 378)] + [cyl(5, 13, (-313, YA_ - 1, z), 'y', lab='M6x1.0') for z in (321, 341)] + [cyl(5, 13, (-206, POT[1] + 44, 337), 'y', lab='M6x1.0')]
    X += [cyl(8.2, 262, (XP, -106, SZ), 'y', lab='shutter shaft 8'), cyl(15.8, 44, tuple(A(-304, BP0[1] - 1, BP0[2] - 3)), 'x', lab='brake booster pipe 16'), cyl(8.4, 30, (NP2[0], NP2[1], NP2[2] + 6), '-z'), cyl(5, 34, (N1[0], N1[1], 368), '-z'), cyl(5, 26, (-175, -34, 359), '-x'), cyl(5, 26, (-175, -34, 341), '-x'), cyl(13, 50, (-246, -76, 284), 'y', lab='crankcase ventilation')]
    return b - X


def build():
    lo, up = lower(), chamber(); zs = ZJ + .8; xe = dec(1, 0, 0)
    g = region(*[slot(70, 52, y, z)[0] for y, z in INP], *[circ(21, y, z) for y, z in IST], rrect(278, 16)[0]) + CS.batch_boolean([CS.batch_hull([CS([circ(20, y, z)]), CS([circ(20, *min((((1 - .55) * y + .55 * a, (1 - .55) * z + .55 * b) for a, b in INP), key=lambda q: (q[0] - y) ** 2 + (q[1] - z) ** 2))])]) for y, z in IST], m3.OpType.Add) - region(*[slot(52, 34, y, z)[0] for y, z in INP], *[circ(9, y, z) for y, z in IST])
    part('int.gasket', 'Intake manifold gasket', S(MF.extrude(g, .8)).xf(frame('x', 'y', (XI - .8, 0, IPZ))), SI_, 'gasket_steel', mot='eng', src='P', pg=[241]); bolt('ST8x45', [(XI + 18, y, IPZ + z) for y, z in IST], '-x', None, SI_, 'eng', n='Intake manifold stud'); bolt('N8', [(XI - 13.8, y, IPZ + z) for y, z in IST], 'x', (19, 25), SI_, 'eng', n='Intake manifold nut', pg=241)
    part('int.egrplate', 'Blanking plate (no EGR valve)', ext([rrect(50, 38, 7), circ(8.6, -17, 0), circ(8.6, 17, 0)], 6, (-232, 208, 196), 'y', x='x'), SI_, 'alu_cast', mot='eng', src='P', pg=[241], note='European 1.8 engines were seen both with a plate and with an EGR valve in this place. Please compare with your car.'); bolt('FB8x16', [(-232 + s * 17, 214, 196) for s in (-1, 1)], '-y', (19, 25), SI_, 'eng', n='Blanking plate bolt')
    with place(CH): upper(lo, up, zs, xe)
    solenoids(); vac(); stay()
    with place(CH): throttle(); cablebracket()
    rail()


def upper(lo, up, zs, xe):
    """everything that is drawn in the chamber frame"""
    part('int.manifold', 'Intake manifold (lower part)', lo, SI_, 'alu_cast', mach=[((0, 0, 1), ZJ), (tuple(xe), float(np.dot(xe, ec(XI - .8, 0, 0))))], mot='eng', src='P', pg=[241, 239], dims=['bore_pitch'], note='Port flange and stud pattern measured from the gasket; joint measured on photos of your car, runner paths from photos of other 1.8 engines and the exploded view (about +-8 mm).')
    part('int.chamber', 'Dynamic chamber (upper manifold, VICS)', up, SI_, 'alu_cast', mach=[((0, 0, -1), -zs), ((0, 1, 0), YT)], mot='eng', src='P', pg=[241, 242], tq=[19, 25], note='Below 4900 rpm the shutter valves are closed and every cylinder breathes through its long runner; above it they open a short way into the chamber. Runners, front face and flange measured on photos of your car, about +-4 mm.')
    lobe = lambda a, b: CS.batch_hull([CS([circ(41, x, YJ[a])]) for x in (XR_, XP)]) + CS.batch_hull([CS([circ(41, x, YJ[b])]) for x in (XR_, XP)]) + CS([rrect(30, YJ[b] - YJ[a], 0, (XR_ + XP) / 2, (YJ[a] + YJ[b]) / 2)[0]])
    g = outline() - lobe(0, 1) - lobe(2, 3) - CS([rrect(WIN[2], WIN[3], 3, WIN[0], WIN[1])[0]]) - region(*[circ(9, *q) for q in JR.values()])
    part('int.gasket2', 'Chamber gasket', S(MF.extrude(g, .8)).at(0, 0, ZJ), SI_, 'gasket_steel', mot='eng', src='P', pg=[241, 242], note='Two openings, one for each pair of runners. Fit it with the bead facing as shown in the manual.')
    bolt('ST8x45', [(*JR[k], ZJ - 20) for k in ('R1', 'R5')], 'z', None, SI_, 'eng', n='Chamber stud'); bolt('N8', [(*JR[k], ZJ + 15.6) for k in ('R1', 'R5')], '-z', (19, 25), SI_, 'eng', n='Chamber nut', pg=241)
    bolt('FB8x35', [(*JR[k], ZJ + 15.6) for k in ('R3', 'R4')] + [(*JR[k], ZJ + 17) for k in ('F4', 'F6')], '-z', (19, 25), SI_, 'eng', n='Chamber bolt', pg=241); bolt('FB8x80', (*JR['R2'], 328), '-z', (19, 25), SI_, 'eng', n='Chamber bolt, long', pg=241); bolt('FB8x25', [(*JR[k], ZJ - 12) for k in ('F1', 'F3')], 'z', (19, 25), SI_, 'eng', n='Chamber bolt, from below', pg=241)
    for k in ('F2', 'F5'): part(f'int.dowel.{k}', 'Locating pin of the chamber', cyl(7.98, 15, (*JR[k], ZJ - 7), c=.6), SI_, 'steel', mot='eng', src='E', note='Holes seen in the exploded view; whether they carry pins or bolts is not visible.')
    # pipes and nipples pressed into the chamber
    b0 = A(-262, BP0[1] - 1, BP0[2] - 3); part('int.boosterpipe', 'Brake booster connection pipe', pipe([tuple(b0), tuple(BP0), tuple(BP1)], 15.8, 12.4, 17) + tub(17.4, 12.4, 3, tuple(BP1 - BPD_ * 7), tuple(BPD_)), SI_, 'steel_zinc', mot='eng', src='P', pg=[241])
    np_ = lambda *q, d=6.4, i=3.2, r=6: pipe([tuple(v) for v in q], d, i, r) + tub(d + 1, i, 2, tuple(A(*q[-1]) - unit(A(*q[-1]) - A(*q[-2])) * 4), tuple(unit(A(*q[-1]) - A(*q[-2]))))
    dn = unit(NE - N1); nn = np_((N1[0], N1[1], 354), N1, NE) + tub(7.4, 3.6, 5, tuple(N1 + dn * 1.6), tuple(-dn)) - cyl(3.6, 9, tuple(N1 + dn * 2), tuple(-dn))
    nn = nn + np_((NP2[0], NP2[1], NP2[2] - 8), (NP2[0], NP2[1], NP2[2] + 19), (NP2[0] - 22, NP2[1], NP2[2] + 18), d=8.2, i=5, r=9) + U([np_((-186, -34, z), (x, -34, z), (x, -62, z)) for x, z in ((-153, 359), (-156, 341))]) + (box(7, 1.8, 30, (-155.5, -44.6, 350), 1) - [cyl(6.5, 8, (x, -40, z), '-y') for x, z in ((-153, 359), (-156, 341))]) + tub(13, 10, 44, (-246, -66, 284), '-y')
    part('int.nipples', 'Vacuum nipples of the chamber', nn, SV, 'steel_zinc', mot='eng', src='P', pg=[241], note='Places and directions measured on photos of your car.')
    # shutter valves
    part('int.vicsshaft', 'Shutter shaft with four valves (VICS)', [(cyl(8, 263, (XP, -122, SZ), 'y'), 'steel'), (U([cyl(35.4, 1.6, (XP, u, SZ - .8)) for u in YJ]), 'brass'), (box(27, 3, 12, (XP + 5.7, ACT[1] - 1, SZ + 5.7), 2, a=(-.7071, 0, .7071), x=(.7071, 0, .7071)) + cyl(6, 8, (XP + 12, ACT[1] + 1, SZ + 12), '-y'), 'steel_zinc')], SV, mot='vics', src='M/P', pg=[241, 242], note='Drawn closed (below 4900 rpm). One valve for each cylinder.')
    part('int.vicsplug', 'End cover of the shutter shaft', cyl(15, 4, (XP, 145.4, SZ), 'y', c=1), SV, 'steel_zinc', mot='eng', src='P')
    with place(T(*ACT)):
        part('int.actuator', 'Shutter valve actuator', [(rev([(0, 24), (12, 24, 4), (19, 20, 6), (21, 6, 3), (27, 3.4), (27, .1), (0, .1)]) - cyl(14, 18, (0, -4.6, -1)), 'steel_black'), (rev([(24, 0), (28.4, 0), (28.4, 3.8), (29, 3.8), (29, -3), (22, -5, 3), (15, -13, 5), (8, -15), (8, -11), (0, -11), (0, 0)]) + pipe([(0, 0, 20), (0, 0, 27.5), (17, 5, 27.5), (21.5, -16, 26.5)], 6.4, 0, 6) - cyl(5.4, 26, (0, -4.6, -16)), 'steel_zinc')], SV, mot='eng', src='P', pg=[241, 242], note='Test with a hand vacuum pump: the rod starts to move at 4.0 kPa and is fully pulled in at 25.3 kPa. Place read from photos of your car.')
        part('int.actrod', 'Rod of the shutter valve actuator', (pipe([(0, -4.6, 6), (0, -4.6, -21), (-19, -4.6, -21), (-19, -4.6, -37)], 4, 0, 5) + box(8, 5, 10, (-19, -4.6, -32), 1)) - cyl(6.2, 20, (-19, 4, -32), '-y'), SV, 'steel', mot='vicr', src='E')
        fc = YA_ - ACT[1] - .4; part('int.actbracket', 'Bracket of the shutter valve actuator', (box(84, 32, 2.6, (-18, -1, -16.4), 3) + box(20, 2.6, 44, (-48, fc - 1.3, -5), 3)) - [cyl(16.4, 9, (0, 0, -20))] - [cyl(6.6, 20, (-48, fc + 5, z - ACT[2]), '-y', lab='M6') for z in (321, 341)], SV, 'steel_zinc', mot='eng', src='P')
    bolt('FB6x14', [(-313, YA_ - .4 - 2.6, z) for z in (321, 341)], 'y', (7.9, 10.7), SV, 'eng', n='Actuator bracket bolt')
    # vacuum chamber (reservoir with a one-way valve) on its holder
    with place(T(*POT)):
        part('int.vacpot', 'Vacuum chamber (VICS)', [(rev([(0, 0), (22, 0, 3), (24, -8), (24, -18), (29, -19), (29, -25), (24, -26), (23, -74, 5), (0, -76)]) + pipe([(1.5, -10, -4), (1.5, -10, 6), (-.9, -10, 17)], 6.6, 0, 6) + cyl(7, 14, (14, -8, -75), '-z'), 'plastic_black')], SV, mot='eng', src='M/P', pg=[241, 243], note='Vacuum store. Blowing into port A must be blocked, port B must let air through (manual page F2-9).')
        hp = tub(56, 48.4, 11, (0, 0, -40)) + box(34, 27, 2.6, (3, 31.4, -30), 3) + box(34, 2.6, 34, (5, 43.3, -45), 3) - box(19, 12, 9, (4, 34, -30), 2) - cyl(6.6, 20, (5, 54, -46.3), '-y', lab='M6') - cyl(48.4, 60, (0, 0, -70))
        part('int.potclip', 'Holder of the vacuum chamber', hp, SV, 'steel_zinc', mot='eng', src='P')
    bolt('FB6x14', (-206, POT[1] + 42, 337), 'y', (7.9, 10.7), SV, 'eng', n='Vacuum chamber holder bolt')


def solenoids():
    # VICS and PRC solenoid valves on one bracket
    sb = [(-199, -136), (-160, -147)]; m = A(np.mean(sb, 0).tolist() + [272.]); ex = unit(A(39, -11, 0)); F = frame('z', tuple(ex), tuple(m))
    fv = lambda *a: tuple(float(v) for v in L_.e2v(*(F @ A(*a, 1))[:3]))
    F0 = SVF
    N_ = {'prc': ('PRC solenoid valve (fuel pressure regulator control)', 'Cuts the vacuum to the fuel pressure regulator for a short time after a hot start. Place, direction and length measured on photos 4, 8 and 14 of your car.'), 'vics': ('VICS solenoid valve', 'Energised below 4900 rpm: vacuum closes the shutter valves. Sits below the PRC valve; its exact place is hidden in the photos.'), 'x': ('Third solenoid valve (probably exhaust gas recirculation)', 'The photos of your car show a second vacuum hose with a damper that ends in this area. Its purpose is not certain; it suggests that your engine has exhaust gas recirculation. Where its second connection leads cannot be seen in any photo, so it is left open here.')}
    with place(np.linalg.inv(L_.ENGINE)):  # this group is drawn in car coordinates
        mid, end = A(*fv(4, -8, 1.3)), (F0 @ A(-12.4, 4, -70, 1))[:3]; dr = unit(end - mid); up_ = A(*L_.e2d(0, 0, 1)); foot = (box(56, 24, 2.6, (0, -2, 1.3), 4) - [cyl(6.6, 20, tuple(A(*np.linalg.solve(F, A(x, y, 265, 1)))[:3]), lab='M6') for x, y in sb]).xf(L_.ENGINE @ F)
        arm = box(24, float(np.linalg.norm(end - mid)) + 12, 2.6, tuple((mid + end) / 2), 3, a=tuple(unit(up_ - dr * float(up_ @ dr))), x=tuple(np.cross(dr, up_)))
        part('int.solbracket', 'Bracket of the solenoid valves', foot + arm + (box(2.6, 26, 92, (-12.4, 1, -31), 2) - [cyl(12.5, 12, (-12.4, 0, -26 * k), 'x') for k in (1, 2)]).xf(F0), SV, 'steel_zinc', mot='eng', src='P/E', pg=[241])
        for k, n in enumerate(('prc', 'vics', 'x')):
            z = -26 * k; nip = cyl(5.6, 24, (-17, 16, 12), '-y') + box(12, 9, 10, (-13, 16.5, 9), 2) + cyl(12.4, 9, (0, 0, 8), c=1.2) + cyl(20, 5, (0, 0, 5), c=1) if k == 0 else cyl(6.4, 21, (-9.5, 0, z), '-x')
            part(f'ele.sol_{n}', N_[n][0], [((box(20, 17, 19, (0, 0, z), 3) + cyl(20.5, 15, (0, -22, z), 'y', c=1.5) + box(13.5, 18, 13, (0, -29.5, z), 2) + box(5, 12, 12, (-9, 0, z)) if k == 0 else box(20, 17, 19, (0, 0, z), 3) + cyl(20.5, 15, (0, -22, z), 'y', c=1.5) + box(13.5, 18, 13, (0, -29.5, z), 2)).xf(F0), 'plastic_black'), ((nip + cyl(6.4, 15, (0, 8, z), 'y')).xf(F0), 'plastic_black')], SV, mot='eng', src='M/P', pg=[241, 243, 276], note=N_[n][1])
    bolt('FB6x14', [(x, y, 274.6) for x, y in sb], '-z', (7.9, 10.7), SV, 'eng', n='Solenoid bracket bolt', pg=241)


def vac():
    """small vacuum hoses (3.5 x 7.5 mm), engine frame"""
    C = lambda p: ce(*p); pt = lambda *a: C(POT + A(*a)); at = lambda *a: C(ACT + A(*a)); own = lambda *a: [tuple(float(v) for v in L_.v2e(*p)) for p in L_.own(*a)]
    e_ = lambda *p: tuple(float(v) for v in L_.v2e(*p)); q = lambda x, y, z: e_(*(SVF @ A(x, y, z, 1))[:3])  # car -> engine frame; q: frame of the valves
    H = lambda id, n, pts, **k: part(id, n, pipe(route(id, pts, 7.6, **k), 7.6, 6.2, sp=True), SV, 'rubber', mot='eng', src='M/P', pg=[241])
    dn = unit(NE - N1); cj = CV0 + CVD * 11
    H('vac.1a', 'Vacuum hose, chamber to one-way valve', [C(NE - dn * 9), C(NE + dn * 1), C((NE + dn * 4 + CV0 - CVD * 13) / 2), C(CV0 - CVD * 10), C(CV0 - CVD * 1)], a=2, b=2)
    with place(CH): part('vac.check', 'One-way valve', [(cyl(17, 11, tuple(CV0), tuple(CVD), c=1) + cyl(5.8, 11, tuple(CV0 - CVD * 10), tuple(CVD)), 'plastic_green'), (cyl(17, 9, tuple(cj), tuple(CVD), c=1) + cyl(5.8, 12, tuple(cj + CVD * 8), tuple(CVD)), 'plastic_white')], SV, mot='eng', src='P', pg=[241], note='Green side towards the intake chamber, as on photos of your car and of another 1.8.')
    we = cj + CVD * 9.4; H('vac.1b', 'Vacuum hose, one-way valve to vacuum chamber', [C(we), C(we + CVD * 10), *own('vac.loop1b', 14, 0, 11), pt(-1.3, -10, 19), pt(1.4, -10, 1.5)], a=2, b=2)
    H('vac.2', 'Vacuum hose, vacuum chamber to VICS solenoid', [pt(14, -8, -78), pt(14, -8, -96), e_(62, -290, 384), q(4, 40, -26), q(0, 24, -26), q(0, 9.5, -26)], a=2, b=2)
    H('vac.3', 'Vacuum hose, VICS solenoid to shutter actuator', [q(-11, 0, -26), q(-34, 0, -26), e_(38, -336, 382), e_(6, -314, 382), *own('vac.green', 14, 26, 11)[::-1], at(21.9, -18, 26.4), at(19.6, -7, 26.9)], a=2, b=2)
    a = PCVA; part('eng.pcvhose', 'Crankcase ventilation hose (PCV valve to chamber)', pipe(route('eng.pcvhose', [tuple(PCVP + a * 23.4), tuple(PCVP + a * 34), *own('eng.pcv', 30, 0, 14), C((-250, -138, 292)), C((-247, -112, 284.5)), C((-246, -78, 284))], 15.2, 2, 2), 15.2, 12.5, sp=True), SI_, 'rubber', mot='eng', src='P', pg=[241, 62], note='Course measured on photos of your car.')
    kp = PCVP + a * 30.5; part('eng.pcvclamp', 'Spring clamp of the ventilation hose', tub(17.6, 15.25, 10, tuple(kp - a * 5), tuple(a)) + box(6, 8, 6, tuple(kp + A(0, -10.5, 0)), 1), SI_, 'plastic_white', mot='eng', src='P')
    bl = [(91, -355, 445), (85, -369, 441.8), (78.5, -379, 438), (72.5, -380.5, 433.5), (70.5, -373, 430.5), (72.5, -361, 427.5)]; L_.OWNP.extend(bl)  # end loop: photos 4, 8, 14
    H('vac.4', 'Vacuum hose, chamber to PRC solenoid', [C((-153, -47.5, 359)), C((-153, -64, 359)), *own('vac.blueA', 26, 26, 24), *[e_(*p) for p in bl], q(-17, -9, 12), q(-17, 5, 12)], a=2, b=2)
    part('vac.5', 'Vacuum hose, PRC solenoid to fuel pressure regulator', pipe(route('vac.5', [q(0, 9.5, 0), q(0, 25, 0), e_(94, -306, 412), e_(74, -308, 404), e_(58, -313, 408), *own('vac.reg', 0, 0, 10)[::-1][:-2], tuple(L_.v2e(75.4, -304.4, 432.7)), tuple(L_.v2e(80, -305.2, 429.3))], 8.6, a=2, b=2), 8.6, 6.2, sp=True), SV, 'rubber', mot='eng', src='M/P', pg=[241])
    vb = own('vac.blueB', 26, 24, 24)
    H('vac.6', 'Second vacuum hose of the chamber', [C((-156, -47.5, 341)), C((-156, -64, 341)), *vb, e_(65, -283, 436.5), e_(49, -299, 431), e_(40, -309.5, 414), e_(48.5, -331.5, 378), q(-34, 0, -52), q(-11, 0, -52)], a=2, b=2)
    d0, d1_ = A(*e_(77, -270.5, 440)), A(*e_(50, -298, 431.5)); part('vac.damper', 'Damper in the second vacuum hose', tub(11, 7.8, float(np.linalg.norm(d1_ - d0)), tuple(d0), tuple(unit(d1_ - d0)), c=2), SV, 'plastic_grey', mot='eng', src='P', pg=[241], note='Seen on photos of your car between regulator and vacuum chamber.')


def throttle():
    """throttle body with lever, idle valve and throttle sensor, chamber frame.  Measured on the owner's photos: axis, flange, shaft, lever, cable, screws, plugs"""
    x0, z0, y0 = THX, THZ, YT + .8; ys, zs = YT + SHV, THZ + SHW; four = [(-28, -22), (28, -22), (-28, 22), (28, 22)]
    part('int.tbgasket', 'Throttle body gasket', ext([rrect(86, 86, 9), circ(59), *[circ(9, x - x0, z - z0) for x, z in TB4]], .8, (x0, y0, z0), '-y', x='x'), SI_, 'gasket_steel', mot='eng', src='M', pg=[241])
    T_ = Cast((x0 - 74, y0 - 2, z0 - 58), (x0 + 82, y0 + 70, z0 + 62), 1.3); T_.box(86, 12, 86, (x0, y0 + 6, z0), 9).cyl(78, 47, (x0, y0, z0), 'y', r=3, k=6).cyl(73, 64, (x0, y0, z0), 'y', r=1, k=2).tor(73, 3, (x0, y0 + 60, z0), 'y', k=1).cyl(25, 108, (x0 - 50, ys, zs), 'x', r=2, k=7)
    T_.cyl(20.5, 42, (x0 + 4.7, YT + 8.3, z0 + 43.7), 'x', r=1, k=5).cap((x0 + 14, YT + 14, z0 + 40), (x0 + 24, YT + 44, z0 + 30), 16, 13, k=5)  # air passage with its plug above the bore, rib
    T_.cyl(15, 30, (x0 + 28, YT + 15.2, z0 + 25.3), 'x', r=1, k=4).cyl(12.5, 28, (x0 + 34, YT + 5.4, z0 + 14.4), 'x', r=1, k=4)  # bosses of the two adjusting screws
    T_.box(30, 36, 7, (x0 + 42, YT + 33, z0 + 23), 2, k=5).box(13, 16, 34, (x0 + 52, YT + 47.5, z0 + 12), 4, k=5)  # shelf and lug at the outer end
    T_.box(78, 52, 11, (x0 - 4, y0 + 33, z0 - 44), 4, k=6).box(56, 36, 34, (x0 - 4, y0 + 30, z0 - 28), 6, k=8)  # foot for the idle valve
    b = T_.mesh(tol=.08).cut('-y', -y0).cut('-z', -(z0 - 49)) - [cyl(58, 200, (x0, y0 - 20, z0), 'y', lab='throttle bore 58'), cyl(9, 200, (x0 - 100, ys, zs), 'x', lab='shaft 9'), cyl(66, 12, (x0, y0 + 56, z0), 'y')] - [cyl(8.6, 60, (x, y0 - 5, z), 'y', lab='M8') for x, z in TB4] - [cyl(19, 60, (x, y0 + 12, z), 'y') for x, z in TB4]
    b = b - [cyl(5, 14, (x0 + 60, YT + 47.5, z0 + 12.9), '-x', lab='M6x1.0'), cyl(4.6, 26, (x0 + 60, YT + 15.2, z0 + 25.3), '-x'), cyl(4.6, 26, (x0 + 64, YT + 5.4, z0 + 14.4), '-x')] - [cyl(4.2, 16, (BAC[0] + a, BAC[1] + b_, z0 - 50), 'z', lab='M5x0.8') for a, b_ in four]
    b = b + cyl(16.6, 1.6, (x0 + 46.2, YT + 8.3, z0 + 43.7), 'x', c=.6)
    part('int.throttle', 'Throttle body', b, SI_, 'alu_cast', mot='eng', src='P', pg=[241, 243], note='Bore 58 mm estimated from photos; fastening 66 x 65 mm. Outside and all parts on it measured on photos of your car, about +-3 mm.')
    part('int.tbscrews', 'Adjusting screws of the throttle body', cyl(9.6, 8, (x0 + 58.2, YT + 15.2, z0 + 25.3), 'x', c=.8) + cyl(4.4, 24, (x0 + 59, YT + 15.2, z0 + 25.3), '-x') - box(4, 12, 1.4, (x0 + 66, YT + 15.2, z0 + 25.3)) + (cyl(8.6, 9, (x0 + 62.2, YT + 5.4, z0 + 14.4), 'x', c=.8) + cyl(4.4, 24, (x0 + 63, YT + 5.4, z0 + 14.4), '-x') - box(4, 12, 1.4, (x0 + 71, YT + 5.4, z0 + 14.4))), SI_, 'steel_zinc', mot='eng', src='P', pg=[242], note='Set in the factory; one of them is the stop of the lever. Do not turn them.')
    # lever: plate with arm, ear and quadrant for the cable, as seen in the photos.  Local axes y, z with the shaft at zero
    pol = lambda r, a: (r * cosd(a), r * sind(a)); arc = lambda r, a, b, n=9: [pol(r, t) for t in np.linspace(a, b, n)]
    pl = region(circ(25), prof([(-34, 9, 3), (-31, 19, 4), (-22, 18.5, 3), (-8, 9), (2, -8), (-10, -8)])[0], prof([(-4.4, 4), (-4.4, 31.6, 1), (8, 31), (20, 28), (30, 22, 4), (38, 18, 3), (37, 9, 3), (28, 3), (10, -6)])[0], [*arc(29.6, -126, 24, 17), *arc(20.5, 24, -126, 17)]) - region(circ(9, 0, 0), circ(4.6, -28.6, 13.6), circ(11, 17.7, 21.5))
    xq = float(QC[0]); lever = ext(pl, 2.6, (xq - 7.4, ys, zs), 'x', x='y')
    gr = ext([[*arc(29.6, -126, 24, 21), *arc(22, 24, -126, 21)]], 8, (xq - 4.8, ys, zs), 'x', x='y') - tor(2 * 28.6, 4.6, (xq, ys, zs), 'x')
    nip = pol(26, 25); hub = cyl(17, 19, (x0 + 58.4, ys, zs), 'x', c=1); cu = cyl(7, 12, (xq - 5, ys + nip[0], zs + nip[1]), 'x')
    part('int.butterfly', 'Throttle valve with shaft and lever', [(cyl(8.8, 146, (x0 - 60, ys, zs), 'x') + cyl(57.6, 2, (x0, ys - 1, z0), (0, .985, .17)), 'brass'), ((lever + gr + hub) - cyl(8.7, 60, (x0 + 50, ys, zs), 'x') - cu, 'steel_zinc'), (tub(24, 9, 1.6, (xq - 4.6, ys, zs), 'x') + hexa(13, 6.4, (xq - 3, ys, zs), 'x', c=.8) - cyl(8.7, 20, (xq - 6, ys, zs), 'x'), 'steel_zinc')], SI_, mot='throttle', src='P', pg=[241], note='The cable pulls the quadrant from below. Outline and place read from photos of your car.')
    sp = U([tor(25.4, 1.7, (x0 + 60.6 + 1.85 * k, ys, zs), 'x') for k in range(7)]) + pipe([(x0 + 60.6, ys - 12.7, zs), (x0 + 60.6, ys - 12.7, zs + 9), (x0 + 60.6, ys - 9, zs + 14)], 1.7) + pipe([(x0 + 71.7, ys + 12.7, zs), (x0 + 71.7, ys + 12.7, zs + 8), (x0 + 77, ys + 12.7, zs + 11)], 1.7); part('int.tbspring', 'Return spring', sp, SI_, 'zinc', mot='eng', src='P')
    bolt('ST8x50', [(x, YT - 18, z) for x, z in TB4[::2]], 'y', None, SI_, 'eng', n='Throttle body stud'); bolt('N8', [(x, y0 + 12, z) for x, z in TB4[::2]], '-y', (19, 25), SI_, 'eng', n='Throttle body nut', pg=241); bolt('FB8x30', [(x, y0 + 12, z) for x, z in TB4[1::2]], '-y', (19, 25), SI_, 'eng', n='Throttle body bolt', pg=241); bolt('FB6x12', (x0 + 58.6, YT + 47.5, z0 + 12.9), '-x', None, SI_, 'eng', n='Screw in the throttle body lug')
    F = TPSF; part('int.tps', 'Throttle position sensor', [(ext(slot(58, 34)[0], 15).xf(F) + box(16, 20, 29.4, tuple(F[:3, 3] + A(-14.5, 18.5, 15.3)), 2.5), 'plastic_black')], SI_, mot='eng', src='P', pg=[241], note='Place of its plug measured on four photos of your car.'); bolt('SC4x20', [tuple((F @ A(a, 0, 15, 1))[:3]) for a in (-21, 21)], 'x', (1.6, 2.4), SI_, 'eng', n='Throttle position sensor screw')
    # idle valve under the throttle body: solenoid forwards, its plug to the left and up
    c = Cast(BAC - A(50, 40, 24), BAC + A(84, 60, 24), 1.3); c.box(70, 58, 26, tuple(BAC + A(0, 0, 3)), 5).cyl(37, 20, tuple(BAC + A(26, 9, -3)), 'x', r=2, k=5).cyl(23, 26, tuple(BACA[0] - BACA[1] * 14), tuple(BACA[1]), r=1, k=4)
    for q in BACN: c.cyl(12, 18, tuple(q - A(0, 14, 0)), 'y', r=1, k=3)
    b = c.mesh(tol=.08).cut('z', z0 - 50.6) - [cyl(5.4, 60, tuple(BAC + A(a, b_, -30)), lab='M5') for a, b_ in four] - [cyl(12, 30, tuple(BAC + A(a, b_, -7)), '-z') for a, b_ in four] - [cyl(16.4, 40, tuple(BACA[0] - BACA[1] * 8), tuple(BACA[1]))]
    part('int.iac', 'Idle air control (BAC) valve', [(b + tub(19.5, 16.4, 26, tuple(BACA[0] + BACA[1] * 10), tuple(BACA[1]), c=.6) + U([tub(9.6, 6.6, 24, tuple(q + YE_ * 3), 'y', c=.6) for q in BACN]), 'alu_cast'), (cyl(33.6, 34, tuple(BAC + A(37, 9, -3)), 'x', c=4) + (box(19, 17, 22, (0, 0, 2), 2)).xf(frame(tuple(BACP[1]), (1, 0, 0), tuple(BACP[0]))), 'plastic_black')], SI_, mot='eng', src='M/P', pg=[241], note='Bypasses the throttle valve at idle; warmed by coolant. Solenoid and plug measured on photos of your car, the body behind them is estimated.')
    part('int.iacgasket', 'Gasket of the BAC valve', ext([rrect(68, 56, 5), rrect(36, 16, 6), *[circ(6, a, b_) for a, b_ in four]], .8, (BAC[0], BAC[1], z0 - 49.9), 'z', x='x'), SI_, 'gasket', mot='eng', pg=[241]); bolt('SC5x30', [tuple(BAC + A(a, b_, -7)) for a, b_ in four], 'z', (2.9, 4.0), SI_, 'eng', n='BAC valve screw', pg=241)


YE_ = A(0., 1., 0.)
TPSF = frame('-x', (0, .975, -.22), (THX - 50.4, YT + SHV, THZ + SHW))  # throttle sensor on the rear end of the shaft, chamber frame


def stay():
    """stay between the two feet under the manifold and the block, engine frame"""
    s = sheet([(-272, 158), (-232, 158, 14), (-130, 24, 26), (-116.4, -14)], 78, 4, 14, p=(0, 90.5, 0), a='-y', x='x')
    s = s + U([tub(20, 10.6, 5.4, (-114.6 + 1.6, y, 0), 'x') for y in (116, 65)]) - [cyl(10.6, 30, (x, y, 145), lab='M10') for x, y in ((-248, 116), (-247, 64))] - [cyl(10.6, 60, (-150, y, 0), 'x', lab='M10') for y in (116, 65)] - [ext(slot(44, 20, ang=0)[0], 60, (-176, 90, 60), (.82, 0, .57), x='y')]
    part('int.stay', 'Intake manifold stay', s, SI_, 'paint_black', mot='eng', src='M/P', pg=[241, 68], note='Plate between the manifold and the block; remove it to reach the starter and the alternator.')
    bolt('FB10x25', [(x, y, 156) for x, y in ((-248, 116), (-247, 64))], 'z', (38, 51), SI_, 'eng', n='Intake manifold stay bolt, upper', pg=241); bolt('FB10x30', [(-119, y, 0) for y in (116, 65)], 'x', (38, 51), SI_, 'eng', n='Intake manifold stay bolt', pg=241)


def cablebracket():
    """bracket of the accelerator cable on the front of the chamber, chamber frame: base plate on the pad, arm forwards with a slot for the threaded sleeve"""
    xb = -173.; pb = ext(region(prof([(-19, 27, 8), (6, 31, 6), (15, 24, 8), (15, -29, 6), (-19, -22, 3)])[0], *[circ(6.6, 0, z - 362) for z in (349, 378)]), 2.8, (xb, 105, 362), 'x', x='y')
    ar = ext(prof([(xb, 389, 6), (xb + 9, 388, 6), (CLP[0] + 16, CLP[2] + 14, 10), (CLP[0] + 14, CLP[2] - 20, 6), (CLP[0] - 6, CLP[2] - 20, 5), (xb, 344)])[0], 2.8, (0, 84.4, 0), '-y', x='x')
    slot_ = cyl(10.6, 30, tuple(CLP - CLD * 15), tuple(CLD)) + box(10.4, 30, 22, tuple(CLP + A(0, 0, -11)))
    part('int.cablebr', 'Accelerator cable bracket', main_part((pb + ar) - slot_ - [cyl(6.8, 24, (xb - 12, 105, z), 'x', lab='M6') for z in (349, 378)], .02), SI_, 'steel_zinc', mot='eng', src='P', pg=[241, 244], note='Measured on photos of your car.'); bolt('FB6x14', [(xb + 2.85, 105, z) for z in (349, 378)], '-x', (7.9, 10.7), SI_, 'eng', n='Cable bracket bolt')


RB0 = A(*L_.v2e(107.7, -282.3, 429.3)); RBU = unit(A(*L_.v2e(107.7 + 8.3, -282.3, 429.3 - 10.4)) - RB0)  # bolt of the pressure regulator: seat and direction


def rail():
    """fuel rail, injectors, pressure regulator"""
    Y = y4(); ia = IJA; base = lambda y: A(IJB[0], y, IJB[1]); rl = base(0) - ia * 62
    ear = U([box(30, 25, 9, (RLX - 1, y, RLZ - 4.5), 4) + box(20, 3.6, 17, (RLX - 7, y + q, RLZ + 1), 1) for y in RLY for q in (-13, 13)])
    part('fuel.rail', 'Fuel rail', cyl(21, 309, (rl[0], -149, rl[2]), 'y', c=2) + (box(17, 300, 10, (rl[0], 5, rl[2] + 5), 2)) + ear + U([cyl(20, 18, base(y) - ia * 60, ia, c=1) for y in Y]) + cyl(18.4, 14, tuple(RB0 + RBU * 6.05), tuple(RBU)) - cyl(5, 14, tuple(RB0 + RBU * 5), tuple(RBU), lab='M6x1.0') - [cyl(10, 340, (rl[0], -160, rl[2]), 'y')] - [cyl(13.8, 30, base(y) - ia * 50.3, ia, lab='injector seat 13.8') for y in Y] - [cyl(8.6, 30, (RLX, y, RLZ - 15), lab='M8') for y in RLY] - [cyl(19, 30, (RLX, y, RLZ)) for y in RLY], SF, 'alu_cast', mot='eng', pg=[253, 254], src='P', note='Three bolts; height and position measured on photos of your car.')
    ij = [(rev([(0, 0), (4, 0), (4, 6), (6.4, 6), (6.4, 16), (10.5, 17), (10.5, 38), (6, 39), (6, 56), (0, 56)]), 'steel_zinc'), (cyl(23, 18, (0, 0, 19), c=2) + box(20, 13, 15, (14, 0, 29), 2), 'plastic_maroon'), (tor(12, 3, (0, 0, 10)) + tor(11, 3.2, (0, 0, 51)), 'rubber')]
    part('fuel.injector', 'Fuel injector', ij, SF, at=[frame(-ia, 'x', base(y) + ia * 6) for y in Y], mot='eng', src='E', pg=[253, 254])
    part('fuel.railspacer', 'Insulator under the fuel rail', tub(18, 8.8, 1., (RLX, 0, RLZ - 10)), SF, 'plastic_black', at=[T(0, y, 0) for y in RLY], mot='eng', src='E'); bolt('FB8x25', [(RLX, y, RLZ + .05) for y in RLY], '-z', (19, 25), SF, 'eng', n='Fuel rail bolt', pg=253)
    # pressure regulator: lies along the rail, one bolt from above (photos 8, 13 and 14 of the owner's car; shape as on another 1.8 where it is uncovered)
    ev = lambda *p: A(*L_.v2e(*p)); zr = rl[2]; rg = ev(91.5, -298, 429); rh = ev(95, -276, 432.5); v0, v1 = ev(86, -306.3, 424.8), ev(67.8, -303.1, 438.4); vb = unit(np.cross(RBU, A(0, 1, 0)))
    lug = cyl(17, 5, tuple(RB0), tuple(RBU), c=.6) + box(9, 17, 15, tuple(RB0 + vb * 11.5 - RBU * 1), 2, a=tuple(RBU), x=tuple(vb))
    rb = cyl(23, 25.5, tuple(rg), 'y', c=1) + lug + cyl(9, 26, tuple(rh), 'y', c=.6) - cyl(6.6, 20, tuple(RB0 - RBU * 6), tuple(RBU), lab='M6') - cyl(13.6, 12, tuple(RB0 - RBU * 12.02), tuple(RBU))
    part('fuel.regulator', 'Fuel pressure regulator', [(rb, 'alu_cast'), (cyl(36, 5.6, tuple(rg - A(0, 2.8, 0)), 'y', c=1.4) + cyl(24, 13, tuple(rg - A(0, 15.2, 0)), 'y', c=3) + cyl(6.1, float(np.linalg.norm(v1 - v0)), tuple(v0), tuple(unit(v1 - v0)), c=.5), 'steel_zinc'), (cyl(18.4, 1, tuple(RB0 + RBU * 5), tuple(RBU)) - cyl(6.8, 5, tuple(RB0 + RBU * 3), tuple(RBU)), 'rubber')], SF, mot='eng', src='P', pg=[253, 254], note='At the belt end of the rail, held by one bolt; the return hose leaves it towards the middle of the engine, the vacuum hose sits on the cap at the other end. Place measured on photos of your car.')
    bolt('FB6x12', tuple(RB0), tuple(RBU), (7.9, 10.7), SF, 'eng', n='Fuel pressure regulator bolt', pg=253)
    # injector harness: tube behind the rail with a plug for every injector on the side of the head cover
    hz = A(-163, 0, 290); b = pipe([(hz[0], -122, hz[2]), (hz[0], 168, hz[2]), (hz[0] - 4, 200, hz[2] + 22)], 11, 0, 20); pl = []; pg_ = []; ws_ = []
    for y in Y:
        f = frame(-ia, 'x', base(y) + ia * 6); p0 = (f @ A(20, 0, 29, 1))[:3]; dx_, uz = f[:3, 0], f[:3, 2]; pg_.append(box(17, 13, 15, tuple(p0 + dx_ * 2), 2, a=tuple(uz), x=tuple(dx_))); q_ = p0 + dx_ * 1.5 + uz * 7
        ws_ += [cyl(4.2, 3.4, tuple(q_ + A(0, k * 3.4, 0)), tuple(uz)) for k in (-1, 1)]; pl.append(pipe([tuple(q_ - uz * .5), tuple(q_ + uz * 9 + A(-1, 2, 0)), *([*[L_.v2e(*p) for p in ((133, -276, 412), (126, -271, 422), (119, -267.5, 427.5), (111, -266.5, 427.5), (103.5, -266.5, 423), (96, -266, 415), (91.5, -264.5, 402))], (hz[0] - 1, -120, hz[2] + 3)] if y < -100 else [(q_[0] - 8, y + 7, zr + 22 - 6 * (y > 100)), (rl[0] + 2, y + 11, zr + 32 - 9 * (y > 100)), (rl[0] - 11, y + 17, zr + 28 - 6 * (y > 100)), (rl[0] - 19, y + 22, zr + 4), (hz[0] - 2, y + 23, hz[2] + 5)])], 5.8, sp=True))  # the first one passes under the return hose, right beside the pressure regulator
    part('ele.injharness', 'Injector wiring', [(b + U(pl), 'rubber'), (U(pg_), 'plastic_black'), (U(ws_), 'plastic_white')], SF, mot='eng', src='P', pg=[254], note='Unplug the four injector plugs before removing the rail.')


if __name__ == '__main__':
    import sys, time, preview; t = time.time(); build(); print('built', len(REG.parts), 'parts', len(REG.bolts), 'bolts', round(time.time() - t, 1), 's'); o = sys.argv[1]
    for p in REG.parts:
        n = sum(s.m.num_tri() for s, _ in p['bodies']); bad = [m for s, m in p['bodies'] if s.m.is_empty()]; print(p['id'], n, 'EMPTY' if bad else '', len(p['bodies'][0][0].m.decompose()), end=' | ')
    print(); preview.show(REG.parts, [(35, 30), (200, 20), (110, 15), (270, 10)], o, REG.bolts, size=(760, 620))
