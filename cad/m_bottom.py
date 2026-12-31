"""BP-ZE bottom end.  Engine frame: x forward (exhaust), y to the gearbox, z up; origin crank axis between cyl 2 and 3; cyl 1 at -y (timing belt end)"""
from core import *
from dims import d
from bellgeo import *
P_ = d.bore_pitch; CY = [(-1.5 + i) * P_ for i in range(4)]; MB = [(-2 + i) * P_ for i in range(5)]; DK = d.deck; PF = DK - d.block_h
YF, YR = -199., 199.  # front and rear machined faces of the block
SY = 'Engine/Block and crank'
HB = [(sx * 43.4, y) for y in MB for sx in (-1, 1)]
# gasket outline in (x,y): from the photo, right end of the picture = timing end
G_OUT = [(-60, 200, 8), (-60, 190, 4), (-77, 200, 12), (-77, 143, 8), (-61, 140, 8), (-61, 112, 10), (-77, 104, 14), (-77, 82, 14), (-61, 74, 10), (-61, 16, 10), (-70, 12, 9), (-70, -12, 9), (-61, -18, 10),
         (-61, -140, 8), (-77, -143, 8), (-77, -200, 12), (-60, -200, 2), (77, -200, 12), (77, -143, 8), (63, -140, 8), (63, -112, 10), (77, -104, 14), (77, -80, 14), (63, -74, 10), (63, 74, 10), (77, 80, 14), (77, 104, 14), (63, 112, 10), (63, 140, 8), (77, 143, 8), (77, 200, 12)]
G_OUT = [q for q in G_OUT if q[:2] not in ((-60, 200), (-60, 190), (-60, -200))]
OILR = [(-62, 180, 23, 12, 90), (-62, 93, 20, 11, 90), (62, 178, 21, 12, 90), (62, -179, 23, 12, 90), (62, 92.5, 14, 13.8, 0), (62, -92.5, 14.5, 13.9, 0), (-50, 4, 28, 13.5, 120)]  # x,y,L,w,ang
WAT = [(s * 27.6, y, 6) for y in MB[1:4] for s in (-1, 1)] + [(25, -188, 9.5), (-18, -189, 9.5), (51, 155, 9), (-48, 164, 6), (-48, 115, 6), (49, 21, 8.8), (-52, 30, 6), (52, -64, 9), (-49, -71, 6.4), (51.5, -156, 9.2), (-48.5, -163, 6.5)]


def block():
    c = Cast((-116, -202, -18), (196, 202, 210), 2.0)
    c.box(122, 390, 130, (0, 0, 143), 8)
    for y in CY: c.cyl(127, 112, (0, y, 88), r=12, k=12)
    c.ext(G_OUT, 13, (0, 0, DK - 13), r=2, k=7, x='x')
    sk = [(-97, -16), (97, -16), (97, 6), (92, 34), (66, 84), (66, 100), (-66, 100), (-66, 84), (-92, 34), (-97, 6)]
    c.ext([(q, z) for q, z in sk], 392, (0, 196, 0), '-y', x='x', r=5, k=10)
    c.box(208, 398, 9, (0, 0, PF + 4.5), 3, k=4)
    # bell flange at the gearbox end
    c.ext(BLOCK_F * A(1, 1), 15, (0, 199, 0), '-y', x='x', r=2, k=8)
    for y in MB[1:4]: c.box(196, 10, 70, (0, y, 22), 3, k=9); c.box(150, 9, 60, (0, y, 140), 3, k=9)  # outside ribs
    for z in (40, 100): c.box(134 if z > 60 else 190, 380, 6, (0, 0, z), 2, k=6)
    # intake (rear) side: oil filter boss, gallery, stay bosses ; exhaust side: water inlet, mounts
    c.cyl(64, 40, (-72, -46, 107), '-x', r=3, k=7); c.pipe([(-74, 190, 97), (-74, -190, 97)], 24, k=8); c.cyl(26, 34, (-70, 20, 100), '-x', r=2, k=6)
    for y, z in ((-120, 60), (-150, 130), (20, 58), (130, 60), (100, 120)): c.cyl(24, 40, (-64, y, z), '-x', r=2, k=7)
    for y, z in ((-178, 30), (-100, 30), (-178, 118), (-100, 118)): c.cyl(26, 48, (56, y, z), 'x', r=2, k=8)  # A/C bracket pads
    c.box(40, 60, 56, (78, -168, 165), 8, k=10)  # water pump inlet side swelling
    for y in (-172, -134, -96): c.cyl(27, 46, (-58, y, 188), '-x', r=1, k=8)  # bosses of the No.3 mount bracket at the rear corner (length after the bracket)
    for y, z in ((60, 60), (150, 60), (60, 125)): c.cyl(24, 44, (56, y, z), 'x', r=2, k=7)
    for y in CY: c.cyl(46, 9, (-66, y + 4, 160), '-x', r=3, k=5); c.cyl(46, 9, (66, y - 6, 160), 'x', r=3, k=5)  # core plug rings
    # --- inside
    for y in CY: c.cyl(133, 74 if True else 0, (0, y - 37, 0), 'y', r=6, sub=True, k=6); c.box(168, 74, 60, (0, y, 0), 14, sub=True, k=8); c.box(110, 70, 90, (0, y, 40), 18, sub=True, k=8)
    j = Cast((-116, -202, -18), (196, 202, 210), 2.0); j.D[:] = 60
    for y in CY: j.cyl(112, 116, (0, y, 80), r=7)
    for y in (-190, 190): j.box(60, 20, 60, (0, y * .985, 150), 8, k=8)
    n = Cast((-116, -202, -18), (196, 202, 210), 2.0)
    for y in CY: n.cyl(95, 230, (0, y, 0), r=0)
    j.cutby(n); c.cutby(j)
    b = c.mesh(tol=.16)
    # --- machining
    b = b + (ext([(-103, 155, 15), (-52, 140, 5), (-52, 200, 5), (-103, 185, 15)], 38, (0, -160.9, 0), '-y', x='x') if False else (cyl(30, 38, (-88.6, YF, 170), 'y') + box(34, 38, 30, (-72, YF + 19, 170))))  # boss for the belt tensioner
    b = b + cyl(26, 32, (103.75, -126, 176), '-x', c=1) + cyl(26, 16, (103.75, -160, 176), '-x', c=1)  # bosses for the power steering bracket
    b = b.cut('z', DK).cut('-z', -PF).cut('y', YR).cut('-y', -YF)
    X = [cyl(d.bore, 175, (0, y, 70), lab='cylinder bore') for y in CY] + [cyl(d.bore + 1.4, 1, (0, y, DK - .55), d2=d.bore + 3) for y in CY]
    X += [cyl(54, 420, (0, -210, 0), 'y', lab='main bearing housing'), box(260, 420, 60, (0, 0, PF - 30))]
    X += [box(92, 26, 24, (0, y, PF + 5)) for y in MB]  # register of the main caps
    X += [cyl(11.2, 95, (x, y, DK + 1), '-z', lab='M11x1.25 head bolt') for x, y in HB] + [cyl(12.6, 13, (x, y, DK + 1), '-z') for x, y in HB]
    X += [cyl(r, 16, (x, y, DK + 1), '-z', lab='coolant passage') for x, y, r in WAT] + [ext(slot(L, w, 0, 0, a), 60, (x, y, DK + 1), '-z', x='x') for x, y, L, w, a in OILR]
    X += [cyl(8.4, 45, (x, y, PF), 'z', lab='M10x1.25 main cap') for y in MB for x in (-36, 36)]
    X += [cyl(10, 430, (-74, -215, 97), 'y', lab='main oil gallery')] + [pipe([(-74, y, 97), (0, y, 20)], 6, log=False) for y in MB]
    X += [cyl(60, 6, (-107, -46, 107), '-x'), cyl(18, 40, (-112.5, -46, 107), 'x', lab='M20x1.5 oil filter thread'), cyl(14, 40, (-105, 20, 100), 'x', lab='oil pressure switch 1/8')]
    X += [cyl(36, 14, (-76, y + 4, 160), 'x', lab='core plug') for y in CY] + [cyl(36, 14, (76, y - 6, 160), '-x', lab='core plug') for y in CY]
    X += [cyl(6.8, 26, (x, y, z), a, lab='M8x1.25') for x, y, z, a in [(-103.9, y, z, 'x') for y, z in ((-120, 60), (-150, 130), (20, 58), (130, 60), (100, 120))]]
    X += [cyl(8.8, 30, (104.1, y, z), '-x', lab='M10x1.25') for y, z in ((-178, 30), (-100, 30), (-178, 118), (-100, 118))]
    X += [cyl(8.8, 27, (104.5, y, 176), '-x', lab='M10x1.25') for y in (-126, -160)]
    X += [cyl(8.8, 26, (100.1, y, z), '-x', lab='M10x1.25') for y, z in ((60, 60), (150, 60))] + [cyl(10.8, 26, (100.1, 60, 125), '-x', lab='M12x1.25 bypass pipe')]
    X += [cyl(10.8, 30, (x, YR + 1, z), '-y', lab='M12x1.25 gearbox') for x, z in BELL_H] + [cyl(8.8, 30, (x, YR + 1, z), '-y', lab='M10x1.25 gearbox') for x, z in BELL_L]
    X += [cyl(5, 18, (x, y, PF), 'z', lab='M6x1.0 oil pan') for x, y in PAN]
    X += [cyl(6.8, 22, (x, YF - 1, z), 'y', lab='M8x1.25') for x, z in OPB + WPB] + [cyl(44, 60, (28, YF - 1, 128), 'y', lab='water pump port')]
    X += [box(260, 60, 100, (0, YF - 30, PF - 50)), cyl(80, 170, (-99.2, 32, 112.5), 'y', log=False), ext(STW, 60, (0, 184, 0), 'y', x='x').mir('z')]
    ROOM = [cyl(84.6, 46, (0, y, 44)) for y in CY] + [cyl(153, 67, (0, y - 33.5, 0), 'y') for y in CY] + [cyl(168, 25, (0, y - 12.5, 0), 'y') for y in CY]  # turning circle of crank webs and big ends
    return b - X - ROOM


BELL_H, BELL_L = BOLT_H, []
PAN = [(sx * 97, y) for y in (-180, -135, -90, -45, 0, 45, 90, 135, 178) for sx in (-1, 1)]
OPB = [(-62, 58), (62, 58), (-44, 72), (74, 10), (-74, 10), (46, 74)]; WPB = [(-8, 166), (64, 166), (72, 100), (-14, 96)]


def pin_ph(i): return 0 if i in (0, 3) else 180


def crank():
    r = d.stroke / 2; L = []; wt = 22.2; mw = 24.
    for k, y in enumerate(MB): L.append(cyl(d.main_j, mw + 2.8, (0, y - mw / 2 - 1.4, 0), 'y', lab='main journal'))
    for i, y in enumerate(CY):
        s = 1 if pin_ph(i) == 0 else -1; L.append(cyl(d.pin_j, mw - 1.9 + .4, (0, y - (mw - 1.9) / 2 - .2, s * r), 'y', lab='crankpin'))
        for sd in (-1, 1):
            o = region(prof([(-30, 0), (30, 0), (27, r + 6, 20), (15, r + 28, 14), (-15, r + 28, 14), (-27, r + 6, 20)])[0], np.array([(63 * sind(t), -63 * cosd(t)) for t in np.linspace(-76, 76, 40)] + [(33, 8), (-33, 8)]))
            w = ext(o, wt - .6, (0, y + sd * (mw / 2 - .95 + .3) if sd > 0 else y - (mw / 2 - .95 + .3), 0), 'y' if sd > 0 else '-y', x='x' if True else None)
            # local axes: x stays x, local y -> +-z
            Fz = w.bb(); zc = (Fz[0][2] + Fz[1][2]) / 2; w = w if (zc < 0) == (s > 0) else w.mir('z') if False else w.rot('y', 180, (0, 0, 0))
            hd = cyl(13, 60, (0, y - 30 if False else y, s * r), 'y') ; L.append(w)
    c = U(L); H = []
    for i, y in enumerate(CY): s = 1 if pin_ph(i) == 0 else -1; H += [pipe([(0, y - 46.25, 0), (0, y - 46.25, 1), (0, y, s * r)], 5.5, log=False, Rb=0), cyl(5.5, 60, (-30, y, s * r), 'x', log=False)]
    c = c + rev([(0, 0), (25, 0), (25, 1.4), (21, 2), (18, 2), (18, 79), (17, 80), (0, 80)], (0, MB[0] - 12, 0), '-y', lab='crank snout')
    c = c + rev([(0, 0), (25, 0), (25, 3), (40, 3), (40, 24), (0, 24)], (0, MB[4] + 11.8, 0), 'y', lab='rear flange (oil seal 80)')
    H += [cyl(12.2, 40, (0, MB[0] - 12 - 86, 0), 'y', lab='M14x1.5'), box(5, 26, 6, (0, MB[0] - 12 - 70, 18)), cyl(26, 14, (0, MB[4] + 11.8 + 25, 0), '-y', lab='pilot recess')]
    H += [cyl(10.8, 30, (29.5 * cosd(a), MB[4] + 37, 29.5 * sind(a)), '-y', lab='M12x1.25 flywheel') for a in range(0, 360, 60)]
    return c - H


def rod():
    """con-rod: big end at origin, small end +z, cap split at z=0"""
    c = Cast((-34, -12, -34), (34, 12, 150), 1.0)
    c.cyl(61, 21.6, (0, -10.8, 0), 'y', r=1.5).cyl(30, 21.6, (0, -10.8, d.rod), 'y', r=2)
    c.ext([(-13.5, 18), (13.5, 18), (9.5, 122), (-9.5, 122)], 15, (0, 7.5, 0), '-y', x='x', r=2, k=9)
    for s in (-1, 1):
        c.cyl(19, 40, (s * 26.8, 0, -19), 'z', r=2, k=5); c.ext([(-7.5, 36), (7.5, 36), (5, 108), (-5, 108)], 6, (0, s * 3.2 if s > 0 else -9.2, 0) if False else (0, 8.4 if s > 0 else -2.4, 0), '-y', x='x', r=1.5, sub=True, k=2)
    b = c.mesh(tol=.06); b = b.cut('y', 10.9).cut('-y', 10.9)
    X = [cyl(d.big_end, 30, (0, -15, 0), 'y', lab='big end bore'), cyl(20.0, 30, (0, -15, d.rod), 'y', lab='small end bore')] + [cyl(9, 60, (s * 26.8, 0, -30), 'z', lab='rod bolt M9') for s in (-1, 1)] + [box(20, 24, 8, (s * 27.5, 0, -23.5)) for s in (-1, 1)] + [box(20, 24, 8, (s * 27.5, 0, 25)) for s in (-1, 1)]
    b = b - X; return b.cut('-z', 0.), b.cut('z', 0.)


def piston():
    """pin axis at origin (along y), crown +z"""
    H = DK - r_ - d.rod; R_ = d.piston_d / 2
    p = rev([(0, H - 1.6), (22, H - 1.6), (26, H), (R_ - .25 - .8, H), (R_ - .25, H - .8), (R_ - .25, H - 6), (R_ - 4, H - 6), (R_ - 4, H - 7.5), (R_ - .2, H - 7.5), (R_ - .2, H - 11.5), (R_ - 4.2, H - 11.5), (R_ - 4.2, H - 13), (R_ - .15, H - 13), (R_ - .15, H - 15.6), (R_ - 3.6, H - 15.6), (R_ - 3.6, H - 19.6), (R_, H - 19.6), (R_, H - 54), (R_ - 2.6, H - 54), (R_ - 3.2, H - 24), (R_ - 9, H - 14), (18, H - 7.5), (0, H - 7)], lab='piston')
    bs = [cyl(31, 24, (0, s * 11.4, 0), 'y' if s > 0 else '-y') + box(24, 24, H - 8, (0, s * 23.4, (H - 8) / 2)) for s in (-1, 1)]
    p = (p + (U(bs) & cyl(d.piston_d - 2, 80, (0, 0, -40)))) - [cyl(20.0, 90, (0, -45, 0), 'y', lab='piston pin bore')] + None if False else (p + (U(bs) & cyl(d.piston_d - 2, 80, (0, 0, -40)))) - [cyl(20.0, 90, (0, -45, 0), 'y', lab='piston pin bore')]
    side = [box(120, 40, 60, (0, s * (30.5 + 20), H - 20 - 30), r=0) & box(120, 100, 60, (0, 0, H - 50)) for s in (-1, 1)]
    keep = cyl(d.piston_d + 2, 100, (0, 0, -60)); sk = [ext([(-30, -40, 14), (30, -40, 14), (30, H - 21, 8), (-30, H - 21, 8)], 30, (0, s * 32.5, 0), 'y' if s > 0 else '-y', x='x') for s in (-1, 1)]
    vr = [cyl(dv + 3, 40, (0, 0, 0), a='z', c=1).at(0, 0, 0).xf(R('y', -s * 25)).at(s * 17 + s * 0, y, H - 1.8 + (dv + 3) / 2 * sind(25) * .55) for s, dv in ((-1, d.valve_in), (1, d.valve_ex)) for y in (-18.2, 18.2)]
    return p - [q - U(bs) for q in sk] - vr


r_ = d.stroke / 2


def ring(D, w, t, gap=.4): return tub(D, D - 2 * t, w) - box(20, gap * 4, 10, (D / 2, 0, 0))


def oilpan():
    c = Cast((-160, -215, -188), (196, 215, -10), 2.0); zb = -152
    c.box(196, 396, 16, (0, 0, PF - 8), 4)
    c.ext([(-90, PF), (90, PF), (84, zb + 22, 18), (70, zb, 16), (-70, zb, 16), (-84, zb + 22, 18)], 164, (0, -30, 0), '-y', x='x', r=6, k=8)
    c.ext([(-88, PF), (88, PF), (78, -88, 16), (-78, -88, 16)], 215, (0, 195, 0), '-y', x='x', r=6, k=14)
    c.ext(PAN_F, 16, (0, 199, 0), '-y', x='x', r=2, k=8)
    for q in range(9): c.box(112, 3.6, 20, (0, -44 - q * 16.5, zb - 2), 1.5, k=3)
    for y in (-135, -45, 45, 135):
        for s in (-1, 1): c.box(8, 5, 70, (s * 90, y, -48), 2, k=5)
    c.cyl(30, 27, (-63, -100, -122), '-x', r=2, k=6)
    i = Cast((-160, -215, -188), (196, 215, -10), 2.0)
    i.box(174, 380, 30, (0, 0, PF - 5), 6); i.ext([(-85, PF + 5), (85, PF + 5), (78, zb + 24, 16), (66, zb + 7, 14), (-66, zb + 7, 14), (-78, zb + 24, 16)], 151, (0, -37, 0), '-y', x='x', r=5, k=8)
    i.ext([(-82, PF + 5), (82, PF + 5), (72, -81, 14), (-72, -81, 14)], 236, (0, 188, 0), '-y', x='x', r=5, k=12); c.cutby(i)
    b = c.mesh(tol=.14).cut('z', PF - 2.0).cut('y', YR).cut('-y', 199)
    X = [cyl(6.6, 30, (x, y, PF + 1), '-z', lab='oil pan bolt hole') for x, y in PAN] + [cyl(16, 60, (x, y, PF - 9.5), '-z') for x, y in PAN] + [cyl(12.5, 36, (-96, -100, -122), 'x', lab='M14x1.5 drain'), cyl(40, 20, (-88.4, -100, -122), '-x'), cyl(100, 30, (0, YF - 1, 0), 'y'), cyl(104, 26, (0, YR + 1, 0), '-y')]
    X += [cyl(8.8, 26, (x, YR + 1, z), '-y', lab='M10x1.25 gearbox') for x, z in PANG] + [box(94, 14, 90, (0, s * 191, -12)) for s in (-1, 1)]
    return b - X


PANG = BOLT_L


def oilpump():
    y0 = YF; c = Cast((-95, y0 - 26, -48), (95, y0 + 2, 95), 1.4)
    c.cyl(112, 20, (0, y0, 0), '-y', r=4); c.ext([(-80, -14, 5), (80, -14, 5), (84, 14, 9), (56, 74, 12), (-54, 82, 12), (-84, 14, 9)], 11, (0, y0, 0), '-y', x='x', r=2, k=7)
    c.cap((50, y0 - 12, 14), (72, y0 - 12, -8), 22, 24, k=6); c.box(40, 14, 26, (-22, y0 - 12, 60), 5, k=6)
    for x, z in OPB: c.cyl(19, 14, (x, y0, z), '-y', r=2, k=5)
    b = c.mesh(tol=.08).cut('y', y0).cut('-z', 46)
    return b - [cyl(36.4, 40, (0, y0 + 2, 0), '-y', lab='crank bore'), cyl(50, 8, (0, y0 - 13, 0), '-y', lab='front oil seal seat 50'), cyl(84, 9, (0, y0 + .1, -GE), '-y', lab='rotor chamber'), box(200, 60, 40, (0, y0 - 10, PF - 20)) - cyl(98, 60, (0, y0 + 20, 0), '-y')] - [cyl(8.4, 40, (x, y0 + 1, z), '-y', lab='oil pump bolt hole') for x, z in OPB] - [cyl(16, 40, (74, y0 - 12, -10), '-x', lab='relief valve bore')]


GE = 3.1  # eccentricity of the oil pump


def gerotor():
    """inner rotor with 8 lobes and the outer rotor cavity it rolls in; crank axis at the origin, centre of the outer rotor GE below"""
    q = trochoid(8, GE * .97, 56); r = CS([q]); X = []
    for a in np.linspace(0, 360, 180, endpoint=False): X.append(r.rotate(-(a - 90) / 8).translate((GE * cosd(a), GE * sind(a))))
    o = CS.batch_boolean(X, m3.OpType.Add).offset(.06, m3.JoinType.Round); p = max(o.to_polygons(), key=lambda p: abs(area2(p))); k = [0]
    for i in range(1, len(p)):
        if np.hypot(*(p[i] - p[k[-1]])) > .25: k.append(i)
    return p[k[:-1] if np.hypot(*(p[k[-1]] - p[0])) < .25 else k] + A(0, -GE), q


def trochoid(n, e, D): t = np.linspace(0, 2 * pi, n * 16, endpoint=False); r = D / 2 + e * np.cos(n * t); return np.c_[r * np.cos(t), r * np.sin(t)]


def flywheel():
    f = rev([(0, 0), (41, 0), (41, 3), (118, 3), (130, 4), (130, 15.1), (134, 15.1), (134, 28), (112, 28), (104, 25), (66, 25), (60, 12), (41, 10), (0, 10)], lab='flywheel')
    g = gear(110, 2.5, 11, a='z') - cyl(260, 30, (0, 0, -5)); X = [cyl(35, 40, (0, 0, -5), lab='pilot bearing 35')] + [cyl(12.4, 30, (29.5 * cosd(a), 29.5 * sind(a), -5), lab='flywheel bolt hole') for a in range(0, 360, 60)]
    X += [cyl(6.8, 20, (121 * cosd(a), 121 * sind(a), 29), '-z', lab='M8x1.25 clutch cover') for a in range(30, 390, 60)] + [cyl(8, 14, (121 * cosd(a), 121 * sind(a), 29), '-z') for a in (0, 120, 240)] + [cyl(9, 30, (92 * cosd(a), 92 * sind(a), -2)) for a in (15, 195)]
    return f - X, g


def build():
    G = dict(pg=[83], src='S/P')
    part('eng.block', 'Cylinder block', block(), SY, 'iron_paint', mach=[((0, 0, 1), DK), ((0, 0, -1), -PF), ((0, 1, 0), YR), ((0, -1, 0), -YF)], mot='eng', dims=['bore', 'bore_pitch', 'deck', 'block_h'], note='Cast iron. Bore spacing and head-bolt pattern measured from gasket photos (±0.5 mm); outside ribs simplified.', **G)
    for i, y in enumerate(CY):
        for s in (-1, 1): part(f'eng.coreplug.{i}{"i" if s < 0 else "e"}', 'Core plug 36 mm', rev([(0, 0), (17.9, 0, 2), (18, 7), (16.9, 7), (16.9, 1.2), (0, 1.2)], (s * 74.5, y + (4 if s < 0 else -6), 160), 'x' if s < 0 else '-x'), SY, 'brass', mot='eng')
    part('eng.crank', 'Crankshaft', crank(), SY, 'steel_dark', mot='crank', dims=['stroke', 'main_j', 'pin_j'], note='Forged steel. Counterweight shape estimated; journals and stroke are factory data.', src='S')
    ro, cap = rod(); pi_ = piston()
    for i, y in enumerate(CY):
        up = pin_ph(i) == 0; zp = r_ if up else -r_; F = T(0, y, zp); zpin = zp + d.rod
        G2 = dict(src='S', dims=['rod', 'big_end'])
        part('eng.rod', 'Connecting rod', ro, SY, 'steel_forged', at=F, mot=f'rod{i + 1}', cyl=i + 1, **G2); part('eng.rodcap', 'Connecting-rod cap', cap, SY, 'steel_forged', at=F, mot=f'rod{i + 1}', **G2)
        part('eng.rodbrg', 'Con-rod bearing shells', tub(48, 45, 18, (0, -9, 0), 'y') - box(60, 30, .2), SY, 'alu_bearing', at=F, mot=f'rod{i + 1}', src='S')
        with place(F): bolt('ST9x50s', [(s * 26.8, 0, -28) for s in (-1, 1)], 'z', None, SY, f'rod{i + 1}', n='Con-rod bolt'); bolt('NH9s', [(s * 26.8, 0, -19.5) for s in (-1, 1)], 'z', (48, 50), SY, f'rod{i + 1}', n='Con-rod cap nut')
        Fp = T(0, y, zpin); H = DK - r_ - d.rod
        part('eng.piston', 'Piston', pi_, SY, 'alu_piston', at=Fp, mot=f'pis{i + 1}', dims=['piston_d', 'pin_d'], src='S', note='Skirt and crown detail estimated.')
        part('eng.pin', 'Piston pin', tub(20, 12, 60, (0, -30, 0), 'y', c=.6), SY, 'steel_polished', at=Fp, mot=f'pis{i + 1}', dims=['pin_d'], src='S')
        part('eng.ring1', 'Top compression ring', ring(83, 1.45, 3.4).at(0, 0, H - 7.47), SY, 'steel_dark', at=Fp, mot=f'pis{i + 1}'); part('eng.ring2', 'Second compression ring', ring(83, 1.45, 3.5).rot('z', 180).at(0, 0, H - 12.97), SY, 'steel_dark', at=Fp, mot=f'pis{i + 1}')
        part('eng.ring3', 'Oil control ring', ring(83, 3.9, 2.9).rot('z', 90).at(0, 0, H - 19.55), SY, 'steel', at=Fp, mot=f'pis{i + 1}')
    for k, y in enumerate(MB):
        w = 24 if k != 2 else 26; m = (box(91, w, 46, (0, y, PF + 1.5 - 23)) + box(66, w, 15, (0, y, -52), c=0)) if False else box(91, w, 44, (0, y, PF + 17 - 22 - 0), r=0) + box(60, w, 10, (0, y, -46))
        m = m.cut('z', 0) - [cyl(54, 40, (0, y - 20, 0), 'y', lab='main bearing housing')] - [cyl(11, 80, (x, y, -60), 'z', lab='main cap bolt hole') for x in (-36, 36)] - [box(24, 50, 30, (s * 42, y, -52)) for s in (-1, 1)]
        part(f'eng.maincap.{k + 1}', f'Main bearing cap no.{k + 1}', m, SY, 'iron_raw', mot='eng', src='E'); bolt('HB10x70s', [(x, y, -37) for x in (-36, 36)], 'z', (54, 58), SY, 'eng', n=f'Main cap bolt no.{k + 1}')
        sh = tub(54, 50, 19, (0, y - 9.5, 0), 'y') - box(70, 30, .2, (0, y, 0)); part(f'eng.mainbrg.{k + 1}', f'Main bearing shells no.{k + 1}', sh, SY, 'alu_bearing', mot='eng', dims=['main_j'], src='S')
    th = tub(66, 52, 2.4, (0, 0, 0), 'y') & box(80, 10, 40, (0, 1.2, 20.5)); part('eng.thrust', 'Crank thrust bearing', [th.at(0, MB[3] - 12.4, 0), th.at(0, MB[3] + 10, 0)][0], SY, 'alu_bearing', mot='eng'); part('eng.thrust2', 'Crank thrust bearing', th.at(0, MB[3] + 10, 0), SY, 'alu_bearing', mot='eng')
    for i, y in enumerate(CY): part(f'eng.oiljet.{i + 1}', 'Piston oil jet', cyl(11, 8, (-57, y + 26, 62), 'x', c=1) + pipe([(-52, y + 26, 62), (-45, y + 26, 62), (-37, y + 20, 72)], 3.4, Rb=4), SY, 'steel', mot='eng', src='S', note='BP-ZE has oil squirters under the pistons (12-18 Nm).')
    # oil system
    SO = 'Engine/Lubrication'
    part('eng.oilpump', 'Oil pump body (front cover)', oilpump(), SO, 'alu_cast', mach=[((0, 1, 0), YF)], mot='eng', src='E', pg=[74], note='Shape from photos.')
    po, pi_r = gerotor(); part('eng.oilrotor_o', 'Oil pump outer rotor', cyl(83.6, 8.6, (0, YF - .2, -GE), '-y') - ext(po, 30, (0, YF + 5, 0), '-y', x='x'), SO, 'steel_dark', mot='oilo', src='E', note='Nine lobes, turns slower than the inner rotor.'); part('eng.oilrotor_i', 'Oil pump inner rotor', ext(pi_r, 8.6, (0, YF - .2, 0), '-y', x='x') - cyl(36, 30, (0, YF + 5, 0), '-y'), SO, 'steel', mot='crank', src='E')
    bolt('FB8x35', [(x, YF - 14, z) for x, z in OPB], 'y', (19, 26), SO, 'eng', n='Oil pump bolt')
    part('eng.seal_f', 'Front crankshaft oil seal 36x50x8', tub(50, 37, 7.5, (0, YF - 13.2, 0), '-y') + tub(42, 35.8, 2, (0, YF - 16, 0), '-y'), SO, 'rubber_brown', mot='eng', pg=[74], note='Fit 0.5-1.0 mm below the edge.')
    rc = Cast((-80, YR - 1, -50), (80, YR + 16, 70), 1.3); rc.cyl(118, 12, (0, YR, 0), 'y', r=2); rc.ext([(-66, -14, 4), (66, -14, 4), (62, 40, 14), (30, 62, 10), (-30, 62, 10), (-62, 40, 14)], 9, (0, YR + 9, 0), '-y', x='x', r=2, k=6); RC = [(-58, 6), (58, 6), (-52, 40), (52, 40), (-22, 58), (22, 58)]
    rcb = rc.mesh(tol=.08).cut('-y', -YR) - [cyl(98, 30, (0, YR - 2, 0), 'y', lab='rear seal seat 98')] - [cyl(6.6, 30, (x, YR - 2, z), 'y') for x, z in RC] - [box(200, 40, 60, (0, YR, PF - 30)) - cyl(104, 60, (0, YR - 20, 0), 'y')]
    part('eng.rearcover', 'Rear oil-seal cover', rcb, SO, 'alu_cast', mach=[((0, -1, 0), -YR)], mot='eng', pg=[75], src='E'); part('eng.seal_r', 'Rear crankshaft oil seal 80x98x10', tub(98, 82, 9, (0, YR + 2, 0), 'y') + tub(88, 79.8, 2.4, (0, YR + 4, 0), 'y'), SO, 'rubber_brown', mot='eng', pg=[75]); bolt('FB6x18', [(x, YR + 9, z) for x, z in RC], '-y', (7.9, 10.7), SO, 'eng', n='Rear cover bolt', pg=75)
    part('eng.oilpan', 'Oil pan (aluminium, finned)', oilpan(), SO, 'alu_cast', mach=[((0, 0, 1), PF - 2.0), ((0, 1, 0), YR)], mot='eng', pg=[87, 88], src='M/E', note='Oil 3.6 l, 3.8 l with filter. Deep at the belt end, shallow at the gearbox end so that the front pipe can pass (manual page D-5 and photo of the bare engine); depth estimated.')
    bolt('FB6x25', [(x, y, PF - 9.5) for x, y in PAN], 'z', (7.9, 10.7), SO, 'eng', n='Oil pan bolt', pg=88)
    bolt('PL14x14', (-90.1, -100, -122), 'x', (30, 41), SO, 'eng', n='Oil drain plug', pg=87, x='z'); part('eng.drainwasher', 'Drain plug washer', tub(21, 14.3, 1.6, (-88.45, -100, -122), '-x'), SO, 'alu_mach', mot='eng')
    for s in (-1, 1): part(f'eng.stiffener.{"r" if s < 0 else "f"}', 'Oil pan stiffener (baffle strip)', ext(region(rrect(16, 380, 3, s * 92, 0)[0], rrect(14, 60, 4, s * 88, 60)[0], *([rrect(14, 60, 4, s * 88, -60)[0]] if s > 0 else [])) - CS.batch_boolean([CS([circ(6.8, x, y)]) for x, y in PAN if x * s > 0], m3.OpType.Add), 1.6, (0, 0, PF - .15), '-z', x='x').mir('y'), SO, 'steel_zinc', mot='eng', pg=[88])
    st = pipe([(-74, -92.5, PF - 12), (-74, -92.5, -78), (-46, -92.5, -106), (0, -92, -116), (0, -92, -128)][:3] + [(-10, -92.5, -108), (0, -92, -128)], 19, 16.5, 22) + rev([(0, 0), (14, 0), (33, -12), (33, -19), (31.6, -19), (31.6, -13), (13, -1.4), (0, -1.4)], (0, -92, -118)) + ext([(-18, -9, 9), (18, -9, 9), (18, 9, 9), (-18, 9, 9)], 5, (-74, -92.5, PF - 12), 'z', x='y') + cyl(63, 1, (0, -92, -136.6))
    part('eng.strainer', 'Oil strainer', st, SO, 'steel_zinc', mot='eng', pg=[88], src='E'); bolt('FB6x16', [(-74, -105, PF - 12), (-74, -80, PF - 12)], 'z', (7.9, 10.7), SO, 'eng', n='Oil strainer bolt', pg=88)
    fl = rev([(0, 0), (27, 0), (27, 2), (30.5, 3), (33, 6), (33, 62), (30, 69, 6), (0, 71)], (-112.6, -46, 107), '-x', lab='oil filter') + U([box(1.6, 2.2, 26, (0, 0, 0)).at(-112.6 - 56, -46 + 33 * cosd(a), 107 + 33 * sind(a)).rot('x', a, (0, -46 + 33 * cosd(a), 107 + 33 * sind(a))) for a in range(0, 360, 30)][:0] or [cyl(1, 1, (-130, -46, 107), 'x')])
    part('eng.oilfilter', 'Oil filter', fl, SO, 'paint_blue', mot='eng', pg=[87], tq=[14, 17], src='C', note='About 66 mm diameter, thread M20x1.5. Tighten 14-17 Nm.'); part('eng.oilfilterseal', 'Oil filter gasket', tub(62, 53, 3, (-111, -46, 107), '-x'), SO, 'rubber', mot='eng')
    part('eng.oilswitch', 'Oil pressure switch', [(hexa(21, 9, (-104, 27, 100), '-x') + cyl(9.6, 12, (-104, 27, 100), 'x'), 'steel_zinc'), (cyl(18, 16, (-112.5, 27, 100), '-x', c=1.5) + cyl(8, 8, (-128, 27, 100), '-x'), 'plastic_black')], SO, mot='eng', pg=[83, 86], tq=[12, 17])
    # flywheel (friction side towards +y)
    fw, rg = flywheel(); Ff = frame('y', 'x', (0, MB[4] + 11.8 + 24, 0)); SC = 'Clutch/Flywheel'
    part('eng.flywheel', 'Flywheel', fw, SC, 'iron_mach', at=Ff, mot='crank', pg=[389], src='E', note='Diameter estimated from the bell housing.'); part('eng.ringgear', 'Starter ring gear', rg.at(0, 0, 4), SC, 'steel', at=Ff, mot='crank', src='E')
    with place(Ff): bolt('HB12x24b', [(29.5 * cosd(a), 29.5 * sind(a), 10) for a in range(0, 360, 60)], '-z', (97, 102), SC, 'crank', n='Flywheel bolt', pg=389)
    part('eng.pilot', 'Pilot bearing 15x35x11', [(tub(35, 28, 11, c=.5) + tub(20, 15, 11, c=.5), 'steel_polished'), (tub(27.6, 20.4, 1, (0, 0, .5)) + tub(27.6, 20.4, 1, (0, 0, 9.5)), 'rubber')], SC, at=Ff @ T(0, 0, .1), mot='crank', pg=[391], src='M', note='Outside 35 mm (manual, tool size).')


if __name__ == '__main__':
    import sys, time, preview; t = time.time(); build(); print('built', len(REG.parts), 'parts', len(REG.bolts), 'bolts', round(time.time() - t, 1), 's'); tot = {}
    for p in REG.parts: tot[p['geo']] = sum(s.m.num_tri() for s, _ in p['bodies'])
    print(sorted(tot.items(), key=lambda x: -x[1])[:12], sum(tot.values()))
    preview.show(REG.parts, [(215, 25), (35, 25), (300, -20)], sys.argv[1], REG.bolts); preview.show([p for p in REG.parts], [(0, 0), (40, 25)], sys.argv[1].replace('.', '_c.'), REG.bolts, clip=((1, 0, 0), 0), cols=2, size=(900, 640))
