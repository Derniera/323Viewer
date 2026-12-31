"""Steering gear and linkage, front crossmember, transverse and engine mount members, engine mounts.  Vehicle frame."""
from core import *
from dims import d
import layout as L
SR, SX, SM, SP = 'Steering/Rack and tie rods', 'Front suspension/Crossmember', 'Engine/Engine mounts', 'Steering/Power steering lines'
RX, RZ, RY = L.RACK_X, L.RACK_Z, L.RACK_Y
BF, BR_, BL = A(-58, 452, -8), A(-294, 404, -22), None  # body bolts front / rear (left)
M1, M2, M4 = A(-252, 92, 18), A(392, 141, -24), A(*L.mv(204, 393, 208)); MY = L.MMY; H1 = 124.
LEGF = A(-4, 344, -84)


def crossmember():
    lo, hi = (-372, -486, -124), (46, 486, 52); c = Cast(lo, hi, 2.6)
    c.pipe([(-236, 0, -30), (-236, 120, -32), (-238, 214, -36), (-212, 268, -46)], 1, dd=[74, 74, 58, 58], Rb=60, k=8)
    c.pipe([(-226, 246, -44), (-154, 294, -64), (-70, 322, -82), (0, 338, -84)], 1, dd=[56, 64, 68, 62], Rb=50, k=10)
    c.ext([(-206, 210, 20), (-150, 292, 20), (-196, 372, 26), (-300, 432, 20), (-366, 430, 20), (-368, 330, 24), (-300, 300, 24), (-262, 214, 20)], 34, (0, 0, -61), 'z', x='x', r=8, k=14)
    c.pipe([(-120, 312, -74), (-92, 392, -46), tuple(BF - A(0, 14, 14))], 1, dd=[58, 52, 46], Rb=40, k=14); c.cyl(52, 34, tuple(BF - A(0, 0, 34)), 'z', r=4, k=8)
    c.box(84, 128, 14, (-244, M1[1], 6), 5, k=10)
    c.box(112, 44, 18, (-291, 262, -50), 3, k=6)
    c.D = np.minimum(c.D, c.D[:, ::-1, :]) if c.D.shape[1] % 2 or True else c.D
    c.box(84, 128, 14, (-244, M1[1], 6), 5, k=10)
    b = c.shell(2.6, tol=.2)
    X = []
    for s in (1, -1):
        X += [cyl(14.6, 120, (BF[0], s * BF[1], BF[2] - 80), 'z', lab='M14 body bolt'), cyl(14.6, 120, (BR_[0], s * BR_[1], BR_[2] - 90), 'z', lab='M14 body bolt'), cyl(30, 40, (BR_[0], s * BR_[1], -70 - 34), 'z'), box(80, 44, 60, (22, s * L.FB[1], L.FB[2])), box(54, 200, 200, (28, s * 330, -84)), cyl(34, 40, (-250, s * 262, -100), 'z'), cyl(26, 60, (-120, s * 306, -130), 'z'), cyl(12.6, 60, (L.RB_[0], s * (L.RB_[1] - 48), -120), 'z') if False else None]
    X += [box(106, 40, 60, (-291, s * 262, -11)) for s in (1, -1)] + [box(60, 160, 60, (-291, s * 300, -5)) for s in (1, -1)] + [cyl(10.6, 60, (M1[0] + x, M1[1] + y, -20), 'z', lab='M12 stud') for x, y in M1S]
    fe = [ext(prof([(-31, -30, 8), (30, -30, 8), (30, 30, 14), (-31, 30, 14)])[0], 6, (L.FB[0] + sx * 29 - 3, s * L.FB[1], L.FB[2]), 'x', x=(0, s, 0)) - cyl(14.6, 100, (L.FB[0] - 50, s * L.FB[1], L.FB[2]), 'x', lab='M14 lower arm bolt') for sx in (-1, 1) for s in (1, -1)]
    fe += [box(62, 4.6, 52, (L.FB[0], s * (L.FB[1] - 28.8), L.FB[2]), r=0) for s in (1, -1)]  # joins the two eyes of the front bush
    return U(b - X, fe)


M1S = [(-30, -44), (-30, 44), (30, -44), (30, 44)]


def rack():
    """round bar with teeth cut by rolling the pinion over it (real tooth form); teeth face the pinion"""
    b = cyl(26, 544, (0, 0, -272), c=1) + cyl(37.6, 9, (0, 0, -86)) - box(8, 40, 172, (GAP - PIN[1] * PIN[0] / 2 + PIN[1] + 4, 0, HX_)); g = gear(PIN[0], PIN[1], 36, 0, ph=0).m; X = []; rp = PIN[0] * PIN[1] / 2; Fp = np.linalg.inv(frame('y', 'x', (RX, 0, RZ))) @ frame(tuple(PA), 'x', tuple(P0 - PA * 18)); per = 360 / PIN[0]; adv = 2 * pi * rp / 360 / float(np.hypot(PA[0], PA[2]))
    sg = float(np.sign(np.cross(PA, A(1, 0, 0))[1]))  # rolling direction
    for k in range(-15, 16):
        for t in np.linspace(-per / 2, per / 2, 15, endpoint=False): a = t + k * per; X.append(g.rotate((0, 0, t)).transform(Fp[:3, :4]).translate((0, 0, sg * a * adv)))
    c = MF.batch_boolean(X, m3.OpType.Add) ^ box(30, 40, 172, (15, 0, HX_)).m; return S(b.m - c, None, b.f)


JC = 139.  # joint centre above the pinion centre
HX_, PIN, GAP = 168., (8, 2.3), 19.  # pinion position along the rack, teeth and module, distance pinion axis - rack axis
PA = unit(A(-.42, .30, .857)); P0 = A(RX + GAP, HX_, RZ)


def rubber_mount(w, h, D=70, core=64.):
    """bushing style engine mount: outer shell, rubber, core"""
    return tub(D, D - 6, w, (0, 0, -w / 2)), tub(D - 6.2, 26, w - 6, (0, 0, -w / 2 + 3)) - [ext(slot(34, 9)[0], w * 2, (0, s * 21, -w)) for s in (-1, 1)], tub(26, 12.4, core, (0, 0, -core / 2))


def build():
    part('xm.front', 'Front crossmember', crossmember() + U([tub(27, 14.8, 29.6, (BR_[0], s * BR_[1], -59)) for s in (-1, 1)]), SX, 'paint_black', mot='body', src='P', pg=[632, 633, 634], note='Pressed steel, 2.6 mm walls. Shape and bolt positions estimated from photos (±10 mm).')
    for s, q in ((1, 'left'), (-1, 'right')):
        bolt('FB14x60', (BF[0], s * BF[1], BF[2] - 36), 'z', (94, 131), SX, 'body', n=f'Crossmember bolt, front {q}', pg=632); bolt('FB14x50', (BR_[0], s * BR_[1], -61.2), 'z', (94, 131), SX, 'body', n=f'Crossmember bolt, rear {q}', pg=632)
    # transverse member below the drive shafts, engine mount member
    tz = L.RB_[2] - 4 + 21 - .1; TP = [(-331, -342, tz - 2), (-331, -286, tz - 2), (-352, -244, -88), (-380, -180, -114), (-390, 0, -120), (-380, 180, -114), (-352, 244, -88), (-331, 286, tz - 2), (-331, 342, tz - 2)]
    hs = [(-30, 0), (-17, 0), (-13, -14), (13, -14), (17, 0), (30, 0), (30, -2.6), (19, -2.6), (15, -16.6), (-15, -16.6), (-19, -2.6), (-30, -2.6)]
    tm = sweep(np.array([(b, a) for a, b in hs])[::-1], fillet_path(TP, 90), up=(0, 0, 1)) + U([box(60, 62, 4, (-331, s * 313, tz - 2), r=8) for s in (-1, 1)]) - [cyl(12.8, 60, (-331, s * y, tz - 40), 'z', lab='M12') for s in (-1, 1) for y in (298, 328)] - [cyl(28, 20, (-331, s * y, tz - 24), 'z') for s in (-1, 1) for y in (298, 328)]
    part('xm.transverse', 'Transverse member', tm, SX, 'paint_black', mot='body', src='M/E', pg=[399, 632, 633], note='Curved bar behind the crossmember, below the exhaust. Remove it before the catalytic converter. Shares the inner bolts of the lower arm brackets (position estimated).')
    ms = [(-262, -67.8), (-205, -70), (-126, -113), (0, -120), (300, -120), (432, -117.5), (540, -86.4), (606, -84.9)]
    P2 = fillet_path([(x, z, 0) for x, z in ms], 50)[:, :2]; hat = [(-52, 0), (-34, 0), (-28, -17), (28, -17), (34, 0), (52, 0), (52, -2.8), (36.5, -2.8), (30.5, -19.8), (-30.5, -19.8), (-36.5, -2.8), (-52, -2.8)]
    mm = sweep(np.array([(b, a) for a, b in hat])[::-1], np.c_[P2[:, 0], np.full(len(P2), MY), P2[:, 1]], up=(0, 0, 1)); mm = mm - [ext(slot(190, 34)[0], 80, (-10, MY, -170), 'z', x='x')] - [cyl(12.8, 90, (x, MY + s * 42, -150 if x > 0 else -118), 'z', lab='M12') for x in (-246, 577) for s in (-1, 1)] - [ext(slot(26, 11)[0], 60, (M2[0] + x, M2[1] + y, -170), 'z', x='x') for x in (-32, 32) for y in (-14, 14)] - ext([(548, -105.8), (548, -150), (620, -150), (620, -89.4)], 200, (0, MY + 100, 0), '-y', x='x')  # front end pressed flat, hidden behind the bumper
    part('xm.mountmember', 'Engine mount member', mm, SX, 'paint_black', mot='body', src='P', pg=[82, 401, 632], note='Carries the front (No.2) engine mount. Length estimated from a photo.'); bolt('FB12x30', [(-246, MY - 42, -71.3), (-246, MY + 42, -71.3), (577, MY - 42, -88.4), (577, MY + 42, -88.4)], 'z', (67, 89), SX, 'body', n='Engine mount member bolt', pg=82)
    # ---- mounts
    o, r, k = rubber_mount(58, 60, 74); F = frame('y', 'x', (M1[0], M1[1], M1[2] + H1)); st = U([ext(prof([(-27, H1 - 3, 4), (27, H1 - 3, 4), (33, -4, 24), (-33, -4, 24)])[0], 5, (0, 0, s * 27 - 2.5)) for s in (-1, 1)]) - cyl(73, 100, (0, 0, -50))
    base = box(80, 124, 6, (M1[0], M1[1], M1[2] + 1)) - [cyl(12.6, 30, (M1[0] + x, M1[1] + y, 0), 'z', lab='M12') for x, y in M1S]
    part('mnt.no1', 'No.1 engine mount (rear, on the crossmember)', [(st.xf(F) + base + o.xf(F), 'paint_black'), (r.xf(F), 'rubber'), (k.xf(F), 'steel')], SM, mot='body', src='E', pg=[79, 401, 632]); bolt('ST12x34', [(M1[0] + x, M1[1] + y, 0) for x, y in M1S], 'z', None, SM, 'body', n='No.1 mount stud'); bolt('N12', [(M1[0] + x, M1[1] + y, M1[2] + 4) for x, y in M1S], '-z', (67, 93), SM, 'body', n='No.1 mount to crossmember nut', pg=632)
    from m_gearbox import NO1X, NO2X, NO1Z; gx, gy = NO1X, 199.; yb = [gy + 39, gy + 84]; zb = NO1Z; P = A(*L.v2e(M1[0], M1[1], M1[2] + H1)); ym = sum(yb) / 2
    with place(L.ENGINE):
        c = Cast((P[0] - 46, P[1] - 64, zb - 36), (gx + 4, gy + 124, max(P[2] + 46, zb + 52)), 1.7); c.box(13, 80, 48, (gx - 6.5, ym, zb), 5).cyl(34, 13, (gx - 13, ym, zb + 32), 'x', r=3, k=10)
        for s in (-1, 1): c.cap((gx - 16, ym + s * 24, zb + 4), tuple(P + A(0, s * 39, 0)), 30, 34, k=9)
        c.cyl(44, 14, tuple(P + A(0, 33, 0)), 'y', r=2, k=5).cyl(44, 14, tuple(P - A(0, 33, 0)), '-y', r=2, k=5); c.cyl(84, 64, tuple(P - A(0, 32, 0)), 'y', sub=True, r=2)
        part('mnt.no1_br', 'No.1 mount bracket on the gearbox', c.mesh(tol=.1).cut('x', gx) - [cyl(12.6, 160, tuple(P - A(0, 80, 0)), 'y', lab='through bolt M12')] - [cyl(12.6, 60, (gx - 50, y, zb), 'x', lab='M12') for y in yb] - [cyl(27, 40, (gx - 53, y, zb), 'x') for y in yb] - [cyl(12.6, 60, (gx - 50, ym, zb + 32), 'x', lab='M12'), cyl(27, 40, (gx - 53, ym, zb + 32), 'x')], SM, 'iron_cast', mot='eng', src='E', pg=[401], note='Passes over the steering rack.')
        bolt('FB12x120', tuple(P - A(0, 47.5, 0)), 'y', (64, 89), SM, 'eng', n='No.1 mount through bolt', pg=79); bolt('N12', tuple(P + A(0, 47.5, 0)), '-y', (64, 89), SM, 'eng', n='No.1 mount through bolt nut', pg=79); bolt('FB12x35', [(gx - 13.2, y, zb) for y in yb] + [(gx - 13.2, ym, zb + 32)], 'x', (67, 93), SM, 'eng', n='No.1 mount bracket bolt', pg=401)
    F = frame('y', 'x', (M2[0], M2[1], M2[2])); o, r, k = rubber_mount(52, 60, 78); st2 = U([ext(prof([(-46, -94, 6), (46, -94, 6), (34, 6, 26), (-34, 6, 26)])[0], 5, (0, 0, s * 27.6 - 2.5)) for s in (-1, 1)]) - cyl(77, 200, (0, 0, -100)); zt = M2[2] - 94
    part('mnt.no2', 'No.2 engine mount (front, on the mount member)', [(st2.xf(F @ np.diag([1, 1, 1, 1.])) if (st2.xf(F).bb()[0][2] < M2[2] - 40) else st2.rot('x', 180).xf(F), 'paint_black'), (o.xf(F), 'paint_black'), (r.xf(F), 'rubber'), (k.xf(F), 'steel'), (box(100, 84, 5, (M2[0], MY, zt + 1.4)), 'paint_black')], SM, mot='body', src='E', pg=[81, 82, 401]); bolt('ST10x30', [(M2[0] + s * 32, MY, -151.5 + s * .5) for s in (-1, 1)], 'z', None, SM, 'body', n='No.2 mount stud'); bolt('N10', [(M2[0] + s * 32, MY, -138.4 + s * .55) for s in (-1, 1)], 'z', (38, 51), SM, 'body', n='No.2 mount nut (below the member)', pg=401)
    P = A(*L.v2e(*M2)); px = NO2X; zq = -69.  # bracket on the gearbox, engine frame
    with place(L.ENGINE):
        c = Cast((px - 4, P[1] - 62, min(P[2], zq) - 48), (P[0] + 44, P[1] + 62, max(P[2], zq) + 48), 1.7)
        for s in (-1, 1): c.cap(tuple(P + A(0, s * 38, 0)), (px + 14, P[1] + s * 34, zq), 32, 34, k=6)
        c.box(13, 104, 62, (px + 6.5, P[1], zq), 5, k=8).cyl(92, 64, tuple(P - A(0, 32, 0)), 'y', sub=True, r=2); HB2 = [(P[1] + y, zq + z) for y in (-30, 30) for z in (-18, 18)]
        part('mnt.no2_br', 'No.2 mount bracket on the gearbox', c.mesh(tol=.1).cut('-x', -px) - [cyl(12.6, 160, tuple(P - A(0, 80, 0)), 'y', lab='through bolt M12')] - [cyl(10.6, 60, (px - 20, y, z), 'x', lab='M10') for y, z in HB2] - [cyl(23, 60, (px + 13, y, z), 'x') for y, z in HB2], SM, 'iron_cast', mot='eng', src='E', pg=[81])
        bolt('FB12x112', tuple(P - A(0, 54, 0)), 'y', (67, 93), SM, 'eng', n='No.2 mount through bolt', pg=401); bolt('N12', tuple(P + A(0, 54, 0)), '-y', (67, 93), SM, 'eng', n='No.2 mount through nut', pg=401); bolt('FB10x30', [(px + 13, y, z) for y, z in HB2], '-x', (38, 51), SM, 'eng', n='No.2 mount bracket bolt', pg=81)
    # No.4 on the gearbox, bolted to the inner side of the left side member below the battery (engine frame: the rubber axis leans with the engine)
    gx, gy, gz = 14., 199. + 270, 72.; P = A(*L.v2e(*M4)); yr = L.RAIL['yl'] - L.RAIL['w'] / 2 - L.ENG[1]; F = frame('x', 'y', tuple(P)); o, r, k = rubber_mount(60, 60, 80)
    with place(L.ENGINE):
        br = Cast((min(gx, P[0]) - 62, gy - 32, gz), (max(gx, P[0]) + 62, P[1] + 34, P[2] + 32), 1.7); br.box(116, 58, 9, (gx, gy, gz + 5), 3)
        for s in (-1, 1): br.cap((gx + s * 40, gy + 8, gz + 12), tuple(P + A(s * 40, 0, 0)), 22, 28, k=9)
        part('mnt.no4_br', 'No.4 mount bracket (on the gearbox)', br.mesh(tol=.1).cut('-z', -gz) - [cyl(12.6, 160, tuple(P - A(80, 0, 0)), 'x', lab='through bolt M12')] - [cyl(10.6, 40, (gx + a, gy + b, gz - 5), 'z', lab='M10') for a in (-44, 44) for b in (-20, 20)] - [cyl(24, 60, (gx + a, gy + b, gz + 9.6), 'z') for a in (-44, 44) for b in (-20, 20)] - cyl(92, 64, tuple(P - A(32, 0, 0)), 'x'), SM, 'iron_cast', mot='eng', src='E', pg=[80, 399]); bolt('FB10x30', [(gx + a, gy + b, gz + (12.8 if a < 0 and b < 0 else 9.6)) for a in (-44, 44) for b in (-20, 20)], '-z', (44, 60), SM, 'eng', n='No.4 mount bracket bolt', pg=80)
        w = yr - P[1]; sh = box(40, w - 36, 60, tuple(P + A(0, 36 + (w - 36) / 2, 0)), 3) + box(150, 5, 60, (P[0], yr - 2.5, P[2] - 4), 3)
        part('mnt.no4', 'No.4 engine mount (left, below the battery)', [(o.xf(F) + (sh - cyl(74, 90, tuple(P - A(45, 0, 0)), 'x') - [cyl(10.6, 30, (P[0] + s * 58, yr - 20, P[2] + q), 'y', lab='M10') for s in (-1, 1) for q in (-21, 13)]), 'paint_black'), (r.xf(F), 'rubber'), (k.xf(F), 'steel')], SM, mot='body', src='E', pg=[80, 399], note='Position of the body side estimated.')
        bolt('FB12x118', tuple(P + A(54, 0, 0)), '-x', (67, 93), SM, 'eng', n='No.4 mount through bolt', pg=80); bolt('N12', tuple(P - A(54, 0, 0)), 'x', (67, 93), SM, 'eng', n='No.4 mount through nut', pg=80); part('mnt.no4_spacer', 'Spacer between No.4 mount and side member', box(46, 12, 56, (P[0] + 58, yr + 6, P[2] - 4)) - [cyl(10.6, 40, (P[0] + 58, yr - 10, P[2] + q), 'y') for q in (-21, 13)], SM, 'paint_black', mot='body', src='E'); bolt('FB10x25', [(P[0] + s * 58, yr - 5.2, P[2] + q) for s in (-1, 1) for q in (-21, 13)], 'y', (44, 60), SM, 'body', n='No.4 mount to body bolt', pg=80)
    # No.3: arm with three holes (manual p. 79) from the studs of the engine bracket to the rubber on the right side member; bolt of the rubber and studs measured on photos of the owner's car
    from m_timing import MS3, ZP3; R3 = A(194.3, -484.7, 0); MB3_ = [(180., -537.), (283., -497.)]; zb3 = L.ledge(R3[0], -1) + 2.65; dz3 = L.RAIL['z1'] + 2.6 - zb3; sz = 326.; z0 = ZP3 + .1; zt_ = 350.
    c = Cast((66, -520, 306), (228, -400, 360), 1.5); c.box(104, 42, 12, (128, -430, z0 + 6), 5).box(38, 44, 40, (161, -430, z0 + 20.4), 6, k=5); c.ext([(219, -486), (208, -448), (190, -414), (150, -410), (143, -446), (170, -499), (196, -511)], 14.5, (0, 0, zt_ - 13), 'z', r=5, k=5).cyl(52, zt_ - sz, (R3[0], R3[1], sz), 'z', r=3, k=6)
    c.ext([(170, -418), (187, -420), (198, -440), (172, -441)], 40, (0, 0, zt_ - 7), 'z', r=3, sub=True, k=2).ext([(160, -450), (201, -448), (203, -455), (180, -462), (165, -471)], 40, (0, 0, zt_ - 7), 'z', r=3, sub=True, k=2)
    a_, b_ = MS3; m = c.mesh(tol=.08) - box(110, 60, 20, (128, -430, z0 - 10)); m = m - [cyl(26, 60, (*a_, z0 - 20), 'z'), cyl(40, 60, (*a_, z0 + 12), 'z'), cyl(12.8, 80, (*b_, z0 - 20), 'z', lab='M12'), cyl(31, 60, (*b_, z0 + 12), 'z'), cyl(14.6, 80, (R3[0], R3[1], sz - 20), 'z', lab='M14'), cyl(37, 60, (R3[0], R3[1], zt_), 'z')]
    part('mnt.no3_up', 'No.3 mount arm', main_part(m, .02), SM, 'iron_cast', mot='eng', src='P/M', pg=[62, 79], note='Ribbed casting between the two studs on the engine and the rubber mount. Measured on photos of your car.'); part('mnt.no3_spacer', 'Spacer below the nut of the No.3 mount arm', rev([(6.3, 0), (12.8, 0), (12.8, 11.9), (19, 11.9), (19, 14.6, 1), (6.3, 14.6)], (*a_, z0 + .1)), SM, 'steel_zinc', mot='eng', src='M/P', pg=[62, 79])
    bolt('N12', [(*a_, z0 + 14.8), (*b_, z0 + 12.1)], '-z', (75, 104), SM, 'eng', n='No.3 mount bracket nut', pg=79); bolt('N14', (R3[0], R3[1], zt_ + .1), '-z', (75, 104), SM, 'eng', n='No.3 mount nut', pg=79)
    part('mnt.no3', 'No.3 engine mount (right, timing belt side)', [(rev([(0, 0), (31, 0, 4), (31, 52 + dz3), (41, 52 + dz3), (41, -2), (0, -2)]).at(R3[0], R3[1], zb3 + 2.4) - box(60, 60, 40, (R3[0] - 6, R3[1] + 52, zb3 + 58 + dz3)) + ext(prof([(168, -549, 10), (193, -549, 12), (236, -524, 20), (276, -513, 10), (295, -506, 10), (295, -487, 10), (268, -478, 16), (236, -446, 16), (160, -446, 16), (152, -500, 20)])[0], 5, (0, 0, zb3 - 2.5), 'z', x='x') - [cyl(10.6, 30, (*q_, zb3 - 15), 'z', lab='M10') for q_ in MB3_] - cyl(15, 30, (244, -491.5, zb3 - 15), 'z'), 'paint_black'), (rev([(0, 0), (31, 0), (31, 20 + dz3), (21, 33.6 + dz3), (0, 33.6 + dz3)]).at(R3[0], R3[1], zb3 + 2.4), 'rubber'), (cyl(14, 99, (R3[0], R3[1], 285), 'z', c=1.2), 'steel'), (cyl(38, 7.8, (R3[0], R3[1], sz - 8), 'z'), 'steel_zinc')], SM, mot='body', src='P/E', pg=[62, 79], note='Upper bolt, ring, base plate and its two bolts measured on photos of your car.'); bolt('FB10x25', [(*q_, zb3 + 2.7) for q_ in MB3_], '-z', (44, 60), SM, 'body', n='No.3 mount to body bolt', pg=79)
    # ---- steering gear
    F = frame('y', 'x', (RX, 0, RZ)); hx = HX_; YK = (-1, 0, 0)  # pinion position (driver side, left), direction of the support yoke (opposite the pinion)
    H_ = Cast((RX - 76, 72, RZ - 62), (RX + 66, 250, RZ + 118), 1.4); H_.cyl(50, 110, (RX, 80, RZ), 'y', r=4); H_.cyl(42, 74, tuple(P0 - PA * 22), tuple(PA), r=4, k=9).cyl(58, 36, tuple(P0 + PA * 50), tuple(PA), r=4, k=8); H_.cyl(48, 40, (RX, hx, RZ), YK, r=3, k=7).cyl(34, 26, tuple(P0 - PA * 40), tuple(PA), r=2, k=5)
    for k_, z in enumerate((52, 74)): H_.cyl(17, 20, tuple(P0 + PA * z + A(-6, 18, 0)), (-.3, .95, .1), r=2, k=4)
    gh = (H_.mesh(tol=.08) - tub(76, 44, 40, (0, 0, 194.4)).xf(F)) + tub(44, 30, 18, (0, 0, 186)).xf(F) - [cyl(30, 220, (RX, 80, RZ), 'y', lab='rack bore'), cyl(30, 60, (RX, hx, RZ), YK, lab='support yoke bore 30'), cyl(38.4, 60, (RX - 32.6, hx, RZ), YK), cyl(34, 90, tuple(P0 + PA * 19), tuple(PA), lab='control valve bore'), cyl(26.4, 46, tuple(P0 - PA * 24), tuple(PA), lab='pinion bore'), cyl(17.2, 16, tuple(P0 - PA * 37.4), tuple(PA))]
    part('ste.housing', 'Steering gear housing (power assisted)', [(gh, 'alu_cast'), (tub(44, 38, 307, (0, 0, -203)).xf(F) + U([cyl(15, 9, (RX, y, RZ), (.5, 0, .87)).at(10.2, 0, 17.8) - cyl(38, 60, (RX, y - 30, RZ), 'y') for y in (-186, 18)]), 'paint_black')], SR, mot='body', src='P', pg=[547, 548, 553]); part('ste.rack', 'Steering rack', rack().xf(F), SR, 'steel_polished', mot='rack', src='M', dims=['rack'], pg=[535, 551], note='Stroke 138 mm. Piston position and rod diameter estimated.')
    pn = gear(PIN[0], PIN[1], 36, 0, (0, 0, -18)) + cyl(15, 62, (0, 0, 16)) + cyl(17, 20, (0, 0, -36)) + cyl(33, 44, (0, 0, 22), c=1) + cyl(14, 24, (0, 0, 64)) + spline_teeth(30, 17, 15.6, 36, (0, 0, 80)); part('ste.pinion', 'Pinion and control valve', pn, SR, 'steel', at=frame(tuple(PA), 'x', tuple(P0)), mot='pinion', src='E', pg=[553]); part('ste.dust', 'Pinion dust cover', rev([(18.2, 0), (29, 0), (29, 5), (13, 8.4), (9, 8.4), (9, 6), (18.2, 3)]), SR, 'rubber', at=frame(tuple(PA), 'x', tuple(P0 + PA * 86.2)), mot='body')
    part('ste.yoke', 'Support yoke, spring, cover and locknut', [(cyl(29.7, 17, (0, 0, 9), c=.6) - cyl(26.1, 60, (0, -30, 0), 'y'), 'alu_mach'), (spring(3, 20, 7, 2, n=16, k=6).at(0, 0, 26.2), 'steel_spring'), (cyl(38, 14, (0, 0, 33.4), c=1) - cyl(26, 5, (0, 0, 32)) + hexa(30, 8, (0, 0, 47)) + tub(52, 38, 7, (0, 0, 40.3)), 'steel_zinc')], SR, at=frame(YK, 'z', (RX, hx, RZ)), mot='body', src='E', pg=[553], note='Presses the rack against the pinion. Adjust as in the manual after opening.')
    for n, y in (('left', 104), ('right', -150)):
        part(f'ste.mrub.{n}', f'Steering gear mounting rubber, {n}', tub(60, 44.5 if n == 'right' else 50, 38, (0, 0, y - 19)).xf(F), SR, 'rubber', mot='body', pg=[553]); q = region(circ(68), rrect(100, 6, 1, 0, 0)[0], rrect(68, 34, 0, 0, 17)[0] if False else rrect(68, 30, 0, 0, 15)[0], neg=[circ(60), rrect(60, 60, 0, 0, 30)[0]])
        bk = sheet([(-52, -31), (-34, -31), (-34, 0, 34), (-34, 34, 33), (34, 34, 33), (34, -31), (52, -31)], 34, 4, 4, a='-y', x='x', p=(RX, y, RZ)); part(f'ste.bracket.{n}', f'Steering gear bracket, {n}', bk - [cyl(10.6, 40, (RX + s * 44, y, RZ - 50), 'z', lab='M10') for s in (-1, 1)], SR, 'steel_zinc', mot='body', pg=[547]); 
        ped = box(104, 44, 8, (RX - 2, y, RZ - 38)) + box(46, 40, 54, (RX - 20, y, RZ - 65)); part(f'ste.pedestal.{n}', f'Steering gear seat on the crossmember, {n}', ped, SX, 'paint_black', mot='body', src='E'); bolt('N10', [(RX + s * 44, y, RZ - 28.5) for s in (-1, 1)], '-z', (38, 51), SR, 'body', n=f'Steering gear bracket nut, {n}', pg=547); bolt('ST10x36', [(RX + s * 44, y, RZ - 46) for s in (-1, 1)], 'z', None, SR, 'body', n='Steering gear stud')
    for s, sg in (('L', 1), ('R', -1)):
        i, o = A(RX, sg * RY, RZ), A(L.TIE[0], sg * L.TIE[1], L.TIE[2]); u = unit(o - i); LN = float(np.linalg.norm(o - i)); Ft = frame(tuple(u), 'z', tuple(i)); nm = 'left' if sg > 0 else 'right'; m = f'F{s}.tie'; G = dict(pg=[547, 548, 553])
        part(f'ste.tierod.{s}', f'Tie rod, {nm}', [(sph(27) + rev([(0, 8), (7.5, 8), (7.5, 200), (7, 206), (7, LN - 52), (0, LN - 52)], lab='tie rod') + box(10, 13, 14, (0, 0, 190)), 'steel')], SR, at=Ft, mot=m, src='D', note=f'Ball to ball {LN:.0f} mm (derived from steering geometry). Inner joint 59-78 Nm.', **G); bolt('NH14', tuple(i + u * (LN - 78.05)), tuple(-u), (35, 50), SR, m, n=f'Tie-rod locknut, {nm}', pg=553)
        part(f'ste.socket.{s}', f'Inner tie-rod joint socket, {nm}', rev([(0, -18), (17, -18), (20, -14), (20, 6), (15, 10), (0, 10)]) - sph(27.3) - rev([(0, 0), (12.8, 10.1), (0, 10.1)]), SR, 'steel_dark', at=frame((0, sg, 0), 'z', tuple(i)), mot='rack', src='E', **G)
        YB_ = 195.; fo = [(22., 0), (22., 11)] + [(24.6 if k % 2 else 31., 16 + 7.6 * k) for k in range(17)] + [(23., 141), (10.4, 150), (10.4, 160)]; dv = (o - i) / abs(o[1] - i[1]); ph = np.linspace(0, 2 * pi, 48, endpoint=False)
        def bx(t, e):
            R_ = []
            for n_, (r, z) in enumerate(fo): q_ = r + (t if n_ > 1 else (2.2 if t else 0)); c_ = max(0, YB_ + z - RY); zz = z + (-e if n_ == 0 else e if n_ == len(fo) - 1 else 0); R_.append(np.c_[q_ * np.cos(ph) + c_ * dv[0], q_ * np.sin(ph) - c_ * dv[2] * sg, np.full(48, zz)])
            return S(rings(R_))
        part(f'ste.boot.{s}', f'Steering gear boot, {nm}', bx(0, 0) - bx(-1.9, 1), SR, 'rubber', at=frame((0, sg, 0), 'x', (RX, sg * YB_, RZ)), mot='body', flex=(f'F{s}.tie', [(RX, sg * YB_, RZ), tuple(A(RX, sg * (YB_ + 160), RZ) + A(dv[0], 0, dv[2]) * (YB_ + 160 - RY))], (.05, .95, 'lin')), **G)
        part(f'ste.tieend.{s}', f'Tie-rod end, {nm}', [((rev([(7.2, LN - 70), (11, LN - 70), (11, LN - 24), (14, LN - 14), (7.2, LN - 14)]) + cyl(34, 24, (0, 0, 0)).xf(np.linalg.inv(Ft) @ T(*(o - A(0, 0, 11))))) - sph(22.4, (0, 0, LN)) - cyl(19, 30, (0, 0, 0)).xf(np.linalg.inv(Ft) @ T(*(o - A(0, 0, 38)))), 'steel_forged')], SR, at=Ft, mot=m, src='E', **G); part(f'ste.tiestud.{s}', f'Tie-rod end stud and boot, {nm}', [(sph(22) + cyl(12.3, 18, (0, 0, -34), d2=14.1) + cyl(13.6, 10, (0, 0, -17)) + cyl(12, 24, (0, 0, -56), c=1), 'steel'), (rev([(7.2, -17.6), (13, -17.6), (18.4, -14.4), (17, -11.2), (14.6, -11.2), (15.6, -13.6), (7.2, -15.4)]), 'rubber')], SR, at=T(*o), mot=f'F{s}.kn', **G); bolt('NC12', tuple(o - A(0, 0, 34)), 'z', (43, 56), SR, f'F{s}.kn', n=f'Tie-rod end nut, {nm}', pg=547); bolt('CP3x24', tuple(o - A(0, 0, 48.5) - A(10, 0, 0)), 'x', None, SR, f'F{s}.kn', n=f'Cotter pin (renew), {nm}', pg=547)
    # intermediate shaft to the firewall
    jc = P0 + PA * JC; j1 = A(L.fw(L.COLUMN[1]) - 4, *L.COLUMN); u = unit(j1 - jc); L_ = float(np.linalg.norm(j1 - jc)); Fp = frame(tuple(PA), 'x', tuple(jc)); b_ = unit(np.cross(u, Fp[:3, 0])); Fi = frame(tuple(u), tuple(np.cross(b_, u)), tuple(jc))
    yk = lambda ax_: U([(box(4.5, 14, 28, (s * 14.4, 0, -7.4), r=3, a='z') if ax_ == 'x' else box(14, 4.5, 28, (0, s * 14.4, -7.4), r=3, a='z')) for s in (-1, 1)]) + cyl(33.4, 4, (0, 0, -22.4)); arm = lambda ax_: U([cyl(8.8, 11.6, tuple(A(s * 4.4, 0, 0) if ax_ == 'x' else A(0, s * 4.4, 0)), ax_ if s > 0 else '-' + ax_) for s in (-1, 1)])
    part('ste.joint', 'Steering shaft joint, yoke on the pinion', [(yk('x') + cyl(31, 24, (0, 0, -44)) + box(16, 26, 14, (14, 0, -34), 3) - cyl(17.2, 40, (0, 0, -61)) - box(30, 2.4, 30, (16, 0, -36)) - cyl(8.6, 60, (17, -30, -34), 'y'), 'steel'), (arm('x') + box(8.7, 8.7, 8.7), 'steel_dark')], SR, at=Fp, mot='pinion', src='E', pg=[547]); bolt('FB8x30', tuple((Fp @ A(17, 13.2, -34, 1))[:3]), tuple(-Fp[:3, 1]), (18, 26), SR, 'pinion', n='Intermediate shaft clamp bolt', pg=547)
    part('ste.ishaft', 'Intermediate shaft', [(yk('y').rot('x', 180) + cyl(20, L_ - 24, (0, 0, 20)), 'paint_black'), (arm('y'), 'steel_dark')], SR, at=Fi, mot='ishaft', axis=[[float(v) for v in jc], [float(v) for v in u]], src='E', pg=[547]); part('ste.setplate', 'Steering joint cover and boot', tub(110, 40, 5) + rev([(24, 0), (48, 0), (42, 34), (16, 60), (13, 60), (36, 32), (42, 4), (24, 4)]), SR, 'rubber', at=frame(tuple(-u), None, tuple(j1 - u * 6)), mot='body', pg=[547])
    # P/S hoses, rack pipes
    # ---- power steering lines: courses above the engine measured on photos of the owner's car, the parts behind and below it are estimated
    ps = A(*L.e2v(218, -220, 262)); vd = unit(A(-.3, .95, .1)); v0, v1 = [P0 + PA * z + A(-6, 18, 0) + vd * 21 for z in (52, 74)]; T_ = A(*L.PSTANK)
    def cutter(pts):
        P = np.array(spline(pts, 8)); s_ = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
        def cut(a, b): return [tuple(float(np.interp(t, s_, P[:, k])) for k in range(3)) for t in np.linspace(max(a, 0), min(b, s_[-1]), max(4, int((b - a) / 11)))]
        def near(p): return float(s_[np.linalg.norm(P - A(*p), axis=1).argmin()])
        def at(t): q = cut(t - 1.5, t + 1.5); return A(*cut(t, t + .1)[0]), unit(A(*q[-1]) - A(*q[0]))
        return cut, near, at, float(s_[-1])
    hi = [tuple(ps), tuple(ps + A(4, -14, 28)), (460, -396, 342), (442, -414, 360), *L.own('ste.pressfront', 0, 12, 28)[::-1], (172, -446, 470), (152, -448, 471), (134, -446, 473), (117, -438, 473), (99, -424, 466), (79, -407, 454), (55, -386, 440), (30, -369, 422), (4, -352, 398), (-24, -334, 368), (-70, -308, 330), (-130, -268, 292), (-196, -180, 262), (-240, -60, 240), (-262, 60, 222), (-268, 170, 206), (-258, 262, 180), tuple(v0 + vd * 22), tuple(v0 - vd * 3)]
    cut, near, at, sE = cutter(route('ste.pipe_hi', hi, 17, 2, 2)); s0, s1, s2 = near((190, -444, 466)), near((78, -407, 454)), near((40, -376, 430)); tb = lambda t, l, D_, d_: (lambda q: tub(D_, d_, l, tuple(q[0]), tuple(q[1])))(at(t)); sl0 = 78; sl1 = sl0 + (s0 - sl0) * .52; ck = at(sl0 + (sl1 - sl0) * .62)
    part('ste.pipe_hi', 'Power steering pressure hose (pump to rack)', [(pipe(cut(s0 - 20, s2 + 12), 10), 'paint_olive'), (pipe(cut(0, 44), 12) + pipe(cut(sE - 60, sE), 10) + tb(s0 - 11, 26, 19, 9.9) + tb(s1 - 8, 12, 24, 9.9) + tb(s1 + 6, 34, 22, 9.9) + tb(sE - 76, 30, 20, 9.9), 'steel_zinc'), (pipe(cut(42, s0 - 9), 17.4) + pipe(cut(s1 + 36, sE - 74), 18.4) + tb(38, 26, 25, 12), 'rubber'), (pipe(cut(sl0, sl1), 23.6, 16.6), 'foam')], SP, mot='body', src='P/E', pg=[547, 557], note='From the pump along the belt end of the engine, through the holder, then a steel pipe and a second hose down to the rack.')
    part('ste.hiclip', 'Clip on the pressure hose', tub(28.6, 23.7, 15, tuple(ck[0] - ck[1] * 7.5), tuple(ck[1])) + box(15, 11, 9, tuple(ck[0] + A(0, 18.4, 1)), 2) + box(9, 7, 6, tuple(ck[0] + A(4, -16, 3)), 1.5), SP, 'plastic_cream', mot='body', src='P')
    hc, hd = at(near((171, -446, 470))); hu = unit(A(0, 1, .9) - hd * float(hd @ A(0, 1, .9))); part('ste.hiholder', 'Holder of the pressure hose', [(tub(27, 19.4, 22, tuple(hc - hd * 12), tuple(hd)) + box(22, 14, 11, tuple(hc + A(0, 15, -10)), 2), 'plastic_white'), (tub(24, 19.4, 7, tuple(hc + hd * 10.2), tuple(hd)), 'steel_zinc'), (cyl(8.6, 5, tuple(hc + hu * 10.4), tuple(hu), c=1), 'rubber')], SP, mot='eng', src='P')
    yb = -404.3; zp = 448.; pl = box(112, 27, 2.6, (170, yb - 13.9, zp), r=5) + sheet([(yb - 6, zp + 1.3), (yb - 1.4, zp + 1.3, 4), (yb - 1.4, zp - 56)], 84, 2.6, 4, a='x', x='y', p=(176, 0, 0)); BH = [(133, -414), (152, -413), (193.5, -412)]; BB = [(172.5, -412), (216, -411)]
    part('ste.hibracket', 'Bracket of the pressure hose on the belt cover', pl + U([hexa(10, 5.4, (x, y, zp - 6.6)) for x, y in BH]) + U([hexa(13, 6.4, (x, y, zp - 7.6)) for x, y in BB]) + box(26, 22, 3, (tuple(hc + A(0, 20, 0))[0], -418, zp + 2.8), r=3) - [cyl(6.6, 30, (x, y, zp - 12), 'z') for x, y in BH] - [cyl(8.8, 30, (x, y, zp - 12), 'z') for x, y in BB] - [cyl(6.8, 20, (x, yb - 8, zp - 44), 'y') for x in (146, 206)], SP, 'steel_zinc', mot='eng', src='P/E', note='Place and bolts from photos of your car; how it is fixed below is estimated.')
    bolt('FB6x16', [(x, y, zp + 1.4) for x, y in BH], '-z', (7.9, 10.7), SP, 'eng', n='Hose bracket bolt', pg=557); bolt('FB8x16', [(x, y, zp + 1.4) for x, y in BB], '-z', (19, 25), SP, 'eng', n='Hose bracket bolt M8', pg=557); bolt('FB6x12', [(x, yb - 2.8, zp - 44) for x in (146, 206)], 'y', (7.9, 10.7), SP, 'eng', n='Hose bracket bolt at the belt cover', pg=557)
    rb_, bd_, rs_, sd_ = [A(*q) for q in L.PSOUT]; big = [(337, -496, 342), (321, -498, 363), (307, -501.5, 382), (291, -506, 395), (273, -512, 401.5), (254, -519, 400), (235, -528, 393.5)]; small = [(304, -543, 311), (294, -548, 328), (283, -552, 338), (271, -557, 345), (259, -561, 351), (246, -565, 356), (234, -570, 359), (220, -575, 361)]; L.OWNP.extend(big + small)  # both hoses at the reservoir: three photos of the owner's car
    part('ste.pipe_lo', 'Power steering suction hose (reservoir to pump)', pipe(route('ste.pipe_lo', [tuple(ps + A(-38, -26, 24)), tuple(ps + A(-41, -44, 38)), (408, -442, 336), (384, -470, 330), (354, -491, 326), *big, tuple(rb_ + bd_ * 25), tuple(rb_ + bd_ * 5)], 23, 2, 2), 23, 15.2, sp=True), SP, 'rubber', mot='body', src='P', pg=[547, 557])
    ret = [tuple(v1 - vd * 3), tuple(v1 + vd * 20), (-272, 262, 214), (-284, 150, 224), (-284, 20, 226), (-276, -50, 230), (-240, -170, 288), (-130, -330, 330), (-40, -420, 350), (4, -440, 372), (20, -444, 394), *L.own('ste.returnhose', 0, 60, 18, rev=True)[2:], (74, -474, 442), (94, -488, 443), *L.own('ste.returnpipe', 4, 0, 26), (290, -468, 346), (304, -466, 316), (340, -460, 290), (400, -454, 268), (440, -456, 262), (450, -478, 258), (420, -508, 256), (374, -530, 258), (334, -541, 266), (313, -542, 286), *small, tuple(rs_ + sd_ * 20), tuple(rs_ + sd_ * 4)]
    cut, near, at, sE = cutter(route('ste.pipe_ret', ret, 15, 2, 2)); a1, a2, b1, b2 = near((80, -478, 443)), near((122, -503, 442)), near((286, -468, 372)), near((310, -538, 340)); mid = near((440, -450, 290)); tb = lambda t, l, D_, d_: (lambda q: tub(D_, d_, l, tuple(q[0]), tuple(q[1])))(at(t))
    part('ste.pipe_ret', 'Power steering return line (rack to reservoir)', [(pipe(cut(a2 - 16, b1 + 14), 13.6), 'paint_silver'), (pipe(cut(mid - 30, b2 + 10), 12) + pipe(cut(0, 30), 10), 'steel_zinc'), (pipe(cut(16, a1 + 6), 18, 11) + pipe(cut(b1, mid - 16), 17, 11.8) + pipe(cut(b2 - 6, sE), 15.4, 9.8), 'rubber'), (pipe(cut(a1 + 2, a2 - 9), 23, 13.7), 'zinc'), (pipe(cut(a2 - 9, a2), 24, 13.7), 'rubber'), (tb(a1 - 12, 10, 22, 18.1) + tb(sE - 26, 9, 18, 15.5) + tb(b1 + 6, 9, 19.4, 17.1), 'steel_spring')], SP, mot='body', src='P/E', pg=[547, 557], note='Hose behind the engine, painted steel pipe beside the engine mount, short hose to the reservoir. The loop in front of the belts is estimated.')
    nv = unit(A(.8, -.6, 0))
    for z in (0, 1):
        ye = (18, -186)[z]; p0 = P0 + PA * (46 + 15 * z) + nv * 24; pe = A(RX, ye, RZ) + unit(A(.5, 0, .87)) * 22
        part(f'ste.rackpipe{z}', 'Steering rack oil pipe', pipe([tuple(p0), tuple(p0 + nv * 18), (RX + 46 + 9 * z, 128, RZ + 40), (RX + 40 + 9 * z, 60, RZ + 36), (RX + 36 + 9 * z, ye + 26, RZ + 36), (RX + 30, ye, RZ + 38 + 0 * z), tuple(pe + unit(A(.5, 0, .87)) * 14), tuple(pe)], 6.4, Rb=9), SP, 'steel_zinc', mot='body', src='E', pg=[553], tq=[20, 29]); bolt('FN10', tuple(pe + unit(A(.5, 0, .87)) * 15), tuple(-unit(A(.5, 0, .87))), (20, 29), SP, 'body', n='Steering rack oil pipe nut', pg=553); bolt('FN10', tuple(p0 + nv * 17), tuple(-nv), (20, 29), SP, 'body', n='Steering rack oil pipe nut', pg=553)


if __name__ == '__main__':
    import time; t = time.time(); build(); print(len(REG.parts), len(REG.bolts), round(time.time() - t, 1))
