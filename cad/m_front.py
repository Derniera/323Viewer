"""Front corners: struts, knuckles, hubs, brakes, lower arms, stabilizer, drive shafts, wheels.  Vehicle frame, left side built, right mirrored."""
from core import *
from dims import d
import layout as L
SS, SK, SB, SD, SWh = 'Front suspension/Strut', 'Front suspension/Knuckle and hub', 'Brakes/Front brake', 'Drive shafts/Drive shaft', 'Wheels/Wheel'
KA = unit(L.TOPM - L.BJ)  # steering axis
SC = A(-20., 590., 116.); VB = 50.  # strut axis at bolt height, bolts VB outboard of it
YB0, YL_ = 708., 634.  # wheel bearing inner face, caliper lug inner face
ZS = unit(L.TOPM - SC); YC = unit(np.cross(ZS, (1, 0, 0)))  # strut axis
VO = unit(np.cross(ZS, (1, 0, 0))); VO = VO * np.sign(VO[1])
HY = L.HUBF  # wheel mounting face
def on_axis(z): t = (z - L.BJ[2]) / KA[2]; return L.BJ + KA * t


def strutF(z=0): F = np.eye(4); x = unit(A(1, 0, 0) - ZS * ZS[0]); F[:3, 0], F[:3, 1], F[:3, 2], F[:3, 3] = x, np.cross(ZS, x), ZS, SC + ZS * z; return F
LS = float(np.linalg.norm(L.TOPM - SC))  # clevis centre to top mount


def knuckle():
    c = Cast((-150, 560, -150), (124, 760, 170), 1.7); EB = SC + VO * VB
    c.cyl(98, 45, (0, 700, 0), 'y', r=3).cyl(84, 51, (0, 700, 0), 'y', r=1, k=2)
    c.cap((0, 722, 36), tuple(EB - ZS * 26 + VO * 4), 46, 34, k=16).box(58, 27, 78, tuple(EB), 6, k=12, a=ZS, x='x')
    c.cap((2, 722, -38), tuple(L.BJ + A(0, 2, 26)), 40, 38, k=14).cyl(36, 44, tuple(L.BJ + A(0, 0, 4)), KA, r=3, k=8).box(44, 34, 34, tuple(L.BJ + A(20, 0, 26)), 5, k=6)
    c.cap((-34, 714, 16), tuple(L.TIE + A(26, 16, -28)), 34, 26, k=14).cyl(32, 15, tuple(L.TIE - A(0, 0, 33.4)), 'z', r=2, k=6)
    for z in (-60, 60): c.cap((40, 712, z * .6), (CAL[0] - 8, 703, z), 24, 14, k=9).cyl(22, 13.5, (CAL[0], 697, z), 'y', r=2, k=5)
    b = c.mesh(tol=.1)
    X = [cyl(74, 44, (0, YB0, 0), 'y', lab='wheel bearing bore 74'), cyl(66, 40, (0, 690, 0), 'y', lab='seal bore 66'), cyl(78, 1.9, (0, YB0 + 40.1, 0), 'y', lab='snap ring groove'), cyl(100, 13, (0, 690, 0), 'y', d2=66), cyl(56, 200, tuple(SC - ZS * 100), ZS)]
    X += [cyl(14.3, 80, tuple(EB + ZS * s * 30 + A(-40, 0, 0)), 'x', lab='M14 strut bolt') for s in (-1, 1)]
    X += [cyl(18, 60, tuple(L.BJ - KA * 6), KA, lab='ball joint pinch bore 18'), box(60, 3, 60, tuple(L.BJ + A(30, 0, 20))), cyl(12.4, 90, tuple(L.BJ + A(16, 45, 27)), '-y', lab='M12 pinch bolt')]
    X += [cyl(12.2, 19, tuple(L.TIE - A(0, 0, 35)), 'z', d2=14.1, lab='taper 1:10'), cyl(43, 60, tuple(L.TIE - A(0, 0, 18.3)), 'z'), cyl(24, 30, tuple(L.TIE - A(0, 0, 63.4)), 'z')] + [cyl(10.8, 60, (CAL[0], 690, z), 'y', lab='M12x1.25 caliper') for z in (-60, 60)] + [cyl(18.4, 70, (-14, 670, 62), 'y', lab='ABS sensor'), box(46, 20, 34, (-22, 658, 66))]
    return b - X


CAL = (104., 0., 0.)


def hub():
    y0 = HY - 7
    h = rev([(0, 0), (61, 0, 2), (61, 11, 2), (40, 13), (34, 15), (34, 20), (20, 20.4), (20, 60), (18, 61), (0, 61)], (0, y0, 0), '-y', lab='hub') + rev([(0, 0), (27.4, 0), (27.4, 12, 2), (0, 12)], (0, y0, 0), 'y', lab='wheel spigot 54.8')
    return h - [cyl(27.5, 120, (0, y0 + 20, 0), '-y', lab='26 splines'), cyl(39, 10, (0, y0 + 12.1, 0), '-y')] - [cyl(12.6, 40, (50 * sind(a), y0 - 20, 50 * cosd(a)), 'y', lab='hub bolt') for a in range(45, 405, 90)]


def disc(D, t, h, vent, hat=140, cb=55, ybase=0, tf=6.5):
    """brake disc, mounting face at local z=0, hat going to -z (inboard)"""
    r = D / 2; z1, z0 = -(h - t) , -h
    if vent:
        w = (t - 7.) / 2; s = rev([(cb / 2, 0), (hat / 2, 0, 3), (hat / 2 + 2, z1 + 0), (r - .8, z1), (r, z1 - .8), (r, z1 - w), (hat / 2 + 1, z1 - w), (hat / 2 - tf, z1 + 0), (hat / 2 - tf, -tf), (cb / 2, -tf)], lab='disc') + rev([(hat / 2 + 6, z0), (r - .8, z0), (r, z0 + .8), (r, z0 + w), (hat / 2 + 6, z0 + w)], lab='disc')
        v = box(r - hat / 2 - 9, 5, t - 2 * w + 1, ((r + hat / 2 + 5) / 2, 0, (z0 + z1) / 2)); s = s + U([v.rot('z', a) for a in range(0, 360, 10)])
    else: s = rev([(cb / 2, 0), (hat / 2, 0, 3), (hat / 2, z1), (r - .5, z1), (r, z1 - .5), (r, z0 + .5), (r - .5, z0), (hat / 2 - tf, z0), (hat / 2 - tf, -tf), (cb / 2, -tf)], lab='disc')
    return s - [cyl(13, 40, (50 * sind(a), 50 * cosd(a), -20), lab='stud hole') for a in range(45, 405, 90)] - [cyl(8, 40, (50 * sind(a), 50 * cosd(a), -20)) for a in (0, 180)]


def caliper():
    """single piston floating caliper around the disc edge at +x; ym = disc centre plane"""
    ym = HY - d.disc_f_h + 11; c = Cast((44, 628, -98), (152, ym + 42, 98), 1.5); X0 = 94
    c.box(70, 11.5, 122, (X0 + 4, ym + 33, 0), 5).box(18, 96, 112, (d.disc_f / 2 + 9.5, ym - 9, 0), 6, k=9).cyl(76, 56, (X0, ym - 22, 0), '-y', r=9, k=12).box(58, 20, 92, (X0 + 6, ym - 36, 0), 7, k=9)
    for z in (-60, 60): c.cyl(25, 58, (CAL[0], YL_ + 4, z), 'y', r=3, k=6).cap((X0 + 6, 684, z * .55), (CAL[0], 672, z), 30, 26, k=10)
    c.cyl(18, 22, (X0 - 4, 676, 26), (0, -.4, 1), r=2, k=5)
    b = c.mesh(tol=.09); r = d.disc_f / 2 + 3
    return b - [cyl(2 * r, 27, (0, ym - 13.5, 0), 'y'), cyl(54, 47, (X0, ym - 26, 0), '-y', lab='piston bore 54'), box(66, 57.6, 126, (X0 - 2, ym - .7, 0), r=4, a='y', x='x'), box(30, 60, 50, (d.disc_f / 2 + 9, ym, 0), r=5, a='x', x='y')] - [cyl(15, 90, (CAL[0], YL_ - 10, z), 'y', lab='guide sleeve bore 15') for z in (-60, 60)]


def pad(w, h, y, s, ro):
    """brake pad: friction side towards the disc (s=+1 outboard)"""
    q = prof([(-w / 2, -h / 2 + 4, 3), (-w / 2 + 6, -h / 2 - 1, 3), (0, -h / 2 - 5, 60), (w / 2 - 6, -h / 2 - 1, 3), (w / 2, -h / 2 + 4, 3), (w / 2 - 2, h / 2, 5), (-w / 2 + 2, h / 2, 5)])[0]
    F = frame((0, s, 0), (0, 0, 1), (ro, y, 0)); lin = ext(q, 10, c=-.8); lin = lin - box(3, 200, 3, (0, 0, 9.4)); bk = ext(prof([(-w / 2 - 7, -h / 2 + 8, 3), (-w / 2, -h / 2 - 3, 4), (w / 2, -h / 2 - 3, 4), (w / 2 + 7, -h / 2 + 8, 3), (w / 2 + 7, h / 2 - 6, 3), (w / 2, h / 2 + 3, 4), (-w / 2, h / 2 + 3, 4), (-w / 2 - 7, h / 2 - 6, 3)])[0], 5.5, (0, 0, 10))
    return [(lin.xf(F), 'pad_lining'), (bk.xf(F), 'paint_black')]


def wheel():
    """14 x 5 1/2 JJ ET45 steel wheel: local z = outboard, z=0 = wheel centre plane; mounting face at z=+45"""
    B, R0, t = 139.7, 355.6 / 2, 2.6; h = B / 2
    pts = [(R0 + 17.3, -h - 9), (R0 + 17.3, -h - 1.5), (R0 + 6, -h), (R0 - 1, -h + 6), (R0 - 1, -h + 22), (R0 - 14, -h + 40), (R0 - 14, h - 52), (R0 - 1, h - 24), (R0 - 1, h - 6), (R0 + 6, h), (R0 + 17.3, h + 1.5), (R0 + 17.3, h + 9)]
    P = fillet_path([(x, y, 0) for x, y in pts], 6)[:, :2]; dd = np.gradient(P, axis=0); n = np.c_[-dd[:, 1], dd[:, 0]] / np.hypot(*dd.T)[:, None]; rim = rev([tuple(q) for q in np.vstack([P, (P - n * -t)[::-1] if False else (P + n * t)[::-1]])], log=False)
    dp = [(28.2, 45), (68, 45), (76, 53), (104, 62), (132, 60), (152, 47), (R0 - 15.4, 30), (R0 - 15.4, 12)]; P = fillet_path([(x, y, 0) for x, y in dp], 9)[:, :2]; dd = np.gradient(P, axis=0); n = np.c_[-dd[:, 1], dd[:, 0]] / np.hypot(*dd.T)[:, None]
    ds = rev([tuple(q) for q in np.vstack([P, (P + n * 3.4)[::-1]])], log=False) - [ext(slot(34, 20)[0], 80, (132 * cosd(a), 132 * sind(a), 0), 'z', x=(-sind(a), cosd(a), 0)) for a in range(0, 360, 30)] - [cyl(13.4, 60, (50 * sind(a), 50 * cosd(a), 30), lab='wheel bolt hole, PCD 100') for a in range(45, 405, 90)]
    w = rim + ds; w.f += [[1, 0, 0, 40, 0, 0, 1, 56, 6, 'wheel centre bore'], [0, 0, 0, -h, 0, 0, 1, 2 * R0, 139.7, 'rim 14 x 5.5J']]; return w


def alloy(h=1.5):
    """7-spoke alloy wheel 14 x 5 1/2 ET45 of the owner's car: face drawn from a photo straightened by the known rim circle; same local axes as wheel()"""
    from skimage.measure import marching_cubes
    B, R0, t = 139.7, 355.6 / 2, 4.; e = B / 2; pts = [(R0 + 17.3, -e - 9), (R0 + 17.3, -e - 1.5), (R0 + 6, -e), (R0 - 1, -e + 6), (R0 - 1, -e + 22), (R0 - 14, -e + 40), (R0 - 14, e - 52), (R0 - 1, e - 24), (R0 - 1, e - 6), (R0 + 6, e), (R0 + 17.3, e + 1.5), (R0 + 17.3, e + 9)]
    P = fillet_path([(x, y, 0) for x, y in pts], 6)[:, :2]; dd = np.gradient(P, axis=0); n = np.c_[-dd[:, 1], dd[:, 0]] / np.hypot(*dd.T)[:, None]; I = P + n * t; rim = rev([tuple(q) for q in np.vstack([P, I[::-1]])], log=False)
    X = np.arange(-193, 193 + h, h); Z = np.arange(40, 84, h); x, y, z = np.meshgrid(X, X, Z, indexing='ij'); r = np.hypot(x, y); st = 2 * pi / 7; a = np.arctan2(y, x) - pi / 4; a = (a + st / 2) % st - st / 2; u, v = r * np.cos(a), r * np.sin(a)
    S1 = lambda q: (lambda c: c * c * (3 - 2 * c))(np.clip(q, 0, 1)); smin = lambda p, q, k: np.minimum(p, q) - np.maximum(k - np.abs(p - q), 0) ** 2 / (4 * k); smax = lambda p, q, k: -smin(-p, -q, k)
    d = smin(r - 72., smax(np.abs(v) - (15.2 - .011 * (u - 80)), 20 - u, 2.), 46.); groove = 2.5 * (.5 + .5 * np.cos(2 * pi * (np.abs(v) - 4.9) / 9.8)) * S1((r - 72) / 16) * (np.abs(v) < 9.8)
    top = 65. + 11. * np.sin(pi / 2 * np.clip((r - 74) / 92, 0, 1)) - groove; low = 45. + 13.5 * S1((r - 72) / 70); D = smax(d, smax(z - top, low - z, 1.5), 5.)
    o = np.argsort(I[:, 1]); D = np.maximum(D, r - (np.interp(z, I[o, 1], I[o, 0]) + 1.6)); D = np.pad(D, 1, constant_values=30.); V, F, _, _ = marching_cubes(D, 0., allow_degenerate=False); f = S(mk((V - 1) * h + [X[0], X[0], Z[0]], F).simplify(.1))
    f = f - cyl(56, 60, (0, 0, 20)) - rev([(0, 63.6), (27.5, 63.6), (27.5, 80), (0, 80)], log=False) - [cyl(13.4, 60, (50 * sind(q), 50 * cosd(q), 30), lab='wheel bolt hole, PCD 100') for q in range(45, 405, 90)] - [rev([(0, 57), (8.6, 57), (13.6, 62), (13.6, 90), (0, 90)], (50 * sind(q), 50 * cosd(q), 0), log=False) for q in range(45, 405, 90)] - [cyl(8.4, 30, (47 * sind(q), 47 * cosd(q), 54)) for q in range(0, 360, 90)]
    w = main_part(rim + f, .02); w.f += [[1, 0, 0, 40, 0, 0, 1, 56, 6, 'wheel centre bore'], [0, 0, 0, -e, 0, 0, 1, 2 * R0, 139.7, 'rim 14 x 5.5J']]
    cap = rev([(0, 73.2), (15, 73.2), (19, 71.6), (24.2, 66.8), (24.2, 57.4), (27.1, 57.4), (27.1, 68.2), (25.6, 69.8), (23.6, 69.4), (22.6, 70.6), (17.6, 74.4), (10, 75.5), (0, 75.9)], log=False); q = pi / 4 + st * 3.5; vd = A(math.cos(q), math.sin(q), 0); vs = vd * (R0 - 5.2) + A(0, 0, 56); ax_ = unit(-vd * .82 + A(0, 0, .57)); valve = rev([(0, -5), (6.2, -5), (6.2, 0), (7.6, 1.4), (7.2, 4), (5.2, 6), (4.6, 24), (2.7, 25), (2.7, 27), (4.1, 27), (4.1, 35), (3.4, 36), (0, 36)], tuple(vs), tuple(ax_), log=False) - rim
    return w, cap, main_part(valve, .3)


def tyre():
    """185/65 R14"""
    R0, Rt, hw = 355.6 / 2, 298.05, 94; q = [(R0 - .85, -62), (R0 + 14, -66), (R0 + 40, -hw + 6), (R0 + 66, -hw), (R0 + 98, -hw + 11), (Rt - 7, -72), (Rt - 1.5, -58), (Rt, -30), (Rt, 30), (Rt - 1.5, 58), (Rt - 7, 72), (R0 + 98, hw - 11), (R0 + 66, hw), (R0 + 40, hw - 6), (R0 + 14, 66), (R0 - .85, 62)]
    P = spline([(a, b, 0) for a, b in q], 5)[:, :2]; i = spline([(a, b, 0) for a, b in [(R0 - .85, 50), (R0 + 14, 52), (R0 + 44, hw - 18), (R0 + 72, hw - 12), (Rt - 22, 70), (Rt - 14, 40), (Rt - 13, 0), (Rt - 14, -40), (Rt - 22, -70), (R0 + 72, -hw + 12), (R0 + 44, -hw + 18), (R0 + 14, -52), (R0 - .85, -50)]], 4)[:, :2]
    body = rev([tuple(z) for z in np.vstack([P, i])], log=False); gr = [tub(2 * Rt + 4, 2 * Rt - 15, 7.5, (0, 0, z - 3.75)) for z in (-34, -11.5, 11.5, 34)]
    lug = [box(18, 3.4, 26, (Rt - 2, 0, s * 60)).xf(R('x', s * 24)).rot('z', a + (3.6 if s > 0 else 0)) for a in np.arange(0, 360, 7.2) for s in (-1, 1)] + [box(14, 2.6, 17, (Rt - 1, 0, s * 22.7)).xf(R('x', -s * 32)).rot('z', a) for a in np.arange(0, 360, 9) for s in (-1, 1)]
    t = body - gr - lug; t.f = [[0, 0, 0, -hw, 0, 0, 1, 2 * Rt, 188, 'tyre 185/65 R14']]; t.t = None; return t


def arm():
    """lower arm (pressed steel, left): traced from a square-on photo (0.6 mm/px)"""
    s = .605; o = A(232, 1280); pt = lambda u, v: (L.FB[0] - (u - o[0]) * s, L.FB[1] + (o[1] - v) * s)  # image u right = rear, v up = outboard
    out = [(130, 800, 6), (256, 790, 6), (258, 850, 30), (268, 905, 60), (330, 1010, 160), (440, 1125, 160), (560, 1195, 90), (640, 1225, 40), (692, 1232, 6), (692, 1308, 10), (600, 1326, 30), (490, 1322, 40), (400, 1290, 60), (330, 1235, 60), (272, 1188, 14), (262, 1240, 10), (262, 1262, 6), (200, 1262, 6), (196, 1190, 30), (176, 1080, 60), (128, 940, 60)]
    P = [(*pt(u, v), r * s) for u, v, r in out]; zb, zt = -118., -84.; c = Cast((-300, 380, -124), (40, 680, -62), 1.6)
    c.ext([(x, y, r) for x, y, r in P], 34, (0, 0, -116), 'z', x='x', r=6); g = c.copy(); g.D = g.D + 9; g2 = Cast((-300, 380, -124), (40, 680, -62), 1.6); g2.box(500, 500, 14, (-130, 530, -80), 4); g.D = np.maximum(g.D, g2.D); c.cutby(g, 4)  # dished top
    m = c.mesh(tol=.12); i = c.copy(); i.D = i.D + 2.9; inner = i.mesh(tol=.14); b = m - [inner, box(600, 600, 10, (-130, 530, -119 + 0))]
    h = lambda u, v, D: cyl(D, 80, (*pt(u, v), -130), lab='hole')
    b = b - [h(316, 1118, 38), h(430, 1204, 13), h(374, 1176, 9)] + tub(45, 38, 9, (*pt(316, 1118), -98.2)) 
    b = b + tub(46, 39, 44, (L.FB[0] - 22, L.FB[1], L.FB[2]), 'x', lab='front bush eye') + box(40, 34, 20, (L.FB[0] - 2, L.FB[1] + 26, -92)) - [cyl(39, 60, (L.FB[0] - 30, L.FB[1], L.FB[2]), 'x')]
    xr = pt(692, 0)[0]; b = b + cyl(24, 40, (xr + 34, L.RB_[1], L.RB_[2] - 4), '-x') - cyl(20, 100, (xr + 60, L.RB_[1], L.RB_[2] - 4), '-x')
    b = b - [cyl(12.4, 80, (*pt(200, v), -130), lab='ball joint bolt hole M12') for v in (818, 920)] - box(46, 110, 20, (pt(200, 0)[0], pt(0, 830)[1] + 0, -80 + 4))
    lk = pt(266, 994); b = b + rev([(0, 0), (24, 0), (24, 3), (9, 9), (0, 9)], (*lk, -98)) - cyl(10.6, 60, (*lk, -130), lab='stabilizer link M10'); return b, pt, xr


def cvjoint():
    """outer (Bell/Rzeppa) joint: centre at origin, stub axle along +z"""
    ob = rev([(41, -30), (43.5, -30), (43.5, 4, 16), (24, 27, 6), (27.4, 28), (27.4, 35.8), (13, 36.5), (13, 96), (11, 97), (11, 119), (0, 120), (0, 23), (16, 21, 8), (33, 4, 12), (36.5, -10), (38, -30)], lab='outer race') - [box(3, 8, 24, (0, 11.4, 108))]
    ob = ob - [tor(2 * 26.5, 15.9, (0, 0, 0), 'y').rot('z', a) & box(80, 17, 70, (40, 0, -4)).rot('z', a) for a in range(0, 360, 60)] + spline_teeth(26, 27.3, 25.4, 52, (0, 0, 42))
    ob = ob - rev([(0, 0), (16.6, 0), (60.6, -44), (0, -44)], log=False) - sph(63.8)
    ir = (sph(50) & cyl(60, 27, (0, 0, -13.5))) - [tor(2 * 26.5, 15.9, (0, 0, 0), 'y').rot('z', a) & box(80, 17, 70, (40, 0, 0)).rot('z', a) for a in range(0, 360, 60)] - cyl(23, 60, (0, 0, -30)); cg = (sph(63) - sph(55) & cyl(80, 26, (0, 0, -13))) - [box(40, 16.4, 16, (30, 0, 0)).rot('z', a) for a in range(0, 360, 60)]
    bl = U([sph(15.8, (26.5 * cosd(a), 26.5 * sind(a), 0)) for a in range(0, 360, 60)]); return ob, ir, cg, bl


def boot(r1, r2, L_, n, t=2.2, amp=8):
    """bellows from big end r1 (z=0) to small end r2 (z=L)"""
    P = [(r1, 0), (r1, 12)]
    for i in range(n): f = (i + .5) / n; r = r1 + (r2 - r1) * f; z = 12 + (L_ - 24) * (i + .5) / n; P += [(r + amp * (1 - .35 * f), z), (r - amp * .35, z + (L_ - 24) / n * .5)]
    P += [(r2, L_ - 11), (r2, L_)]; Q = spline([(a, b, 0) for a, b in P], 4)[:, :2]; q = np.vstack([Q, (Q - A(t, 0))[::-1]]); return rev([tuple(v) for v in q[::-1]], log=False)


def build():
    # ----- strut
    SF = strutF(); top = LS - 21; PG = dict(pg=[622, 625, 628])
    ZSP = 105.  # raises the lower spring seat above the tyre shoulder
    with place(SF):
        tube = rev([(0, -52), (24, -52), (25.4, -50), (25.4, 226), (22, 230), (12, 231), (12, 234), (10.15, 234), (10.15, 222), (22.6, 222), (22.6, -48), (0, -48)], lab='strut tube') ; clv = sheet([(-34, -26), (-34, 27), (34, 27), (34, -26)], 104, 5, 6, a='z', x='-x', p=(0, 0, 0)) if False else None
        # clevis: U-bracket embracing the tube, ears pointing outboard (+local y or -local y -> vehicle +y)
        sg = 1 if (SF[:3, 1] @ A(0, 1, 0)) > 0 else -1
        cl = ext(region(rrect(72, 62, 14, 0, 6)[0], rrect(26, 56, 2, 0, sg * 30)[0], neg=[rrect(62, 52, 10, 0, 6)[0], rrect(17.6, 90, 0, 0, sg * 50)[0]]) if False else region(circ(58), rrect(30, 62, 1, 0, sg * 38)[0], neg=[circ(50.8), rrect(20.4, 70, 0, 0, sg * 46)[0]]), 104, (0, 0, -52)) - [cyl(14.4, 80, (-40, sg * 34 * 0 + sg * 0, 0), 'x')][:0]
        seat = rev([(25.4, 64), (30, 62), (60, 66), (79, 74), (82, 82), (79.5, 82), (77, 76.5), (59, 68.6), (30, 65), (25.4, 68)], lab='lower spring seat').at(0, 0, ZSP)
        part('fsus.strut', 'Shock absorber (strut) {S}', [(tube, 'paint_black')], SS, lr=True, mot='F{s}.kn', src='C', dims=['sai', 'caster'], note='Rod 20 mm (catalogue Monroe 11230/11231), body length estimated.', **PG)
        part('fsus.seat_lo', 'Lower spring seat {S}', seat + box(24, 40, 4, (0, -sg * 40, 40)) * 1 if False else seat, SS, 'paint_black', lr=True, mot='F{s}.kn', **PG)
        rod = rev([(0, 72), (10, 72), (10, top + 6), (7, top + 8), (7, top + 38), (0, top + 39)], lab='piston rod 20') + cyl(44.9, 20, (0, 0, 60), c=1); part('fsus.rod', 'Piston rod {S}', rod, SS, 'steel_polished', lr=True, mot='F{s}.st', src='C', **PG)
        H = top - 24 - 82 - ZSP; sp = spring(12, 135, H, 5.6, dead=.9, n=26, k=10).at(0, -sg * 9, 82 + ZSP); part('fsus.spring', 'Front coil spring {S}', sp, SS, 'paint_spring', lr=True, mot='F{s}.sp', src='C', dims=['spring_f_L'], z0=82. + ZSP, H=H, note=f'Wire 12, outside 147, free length 340 mm. Drawn at ride height: about {H:.0f} mm long (calculated from the layout).', **PG)
        part('fsus.boot', 'Dust cover {S}', rev([tuple(q) for q in np.vstack([[(28 + (3 if i % 2 else 0), 252 + i * (top - 288) / 20) for i in range(21)], [(27.4, top - 28), (26.05, top - 28)], [(26.6 + (3 if i % 2 else 0), 252 + i * (top - 288) / 20) for i in range(20, -1, -1)]])], log=False), SS, 'rubber', lr=True, mot='F{s}.st', **PG)
        part('fsus.bump', 'Bound stopper {S}', rev([(10.6, top - 84), (20, top - 84), (24, top - 72), (18, top - 62), (25, top - 50), (18, top - 40), (26, top - 28), (10.6, top - 28)]), SS, 'foam_yellow', lr=True, mot='F{s}.st', **PG)
        part('fsus.seat_up', 'Upper spring seat {S}', rev([(11, top - 18), (30, top - 18), (34, top - 24), (76, top - 24), (79, top - 30), (81.5, top - 30), (78, top - 21), (35, top - 21), (31, top - 15), (11, top - 15)]), SS, 'paint_black', lr=True, mot='F{s}.st', **PG); part('fsus.rub_up', 'Upper rubber seat {S}', tub(150, 118, 3, (0, -sg * 6, top - 27.2)), SS, 'rubber', lr=True, mot='F{s}.st', **PG); part('fsus.rub_lo', 'Lower rubber seat {S}', tub(150, 116, 3, (0, -sg * 6, 77.8 + ZSP)), SS, 'rubber', lr=True, mot='F{s}.kn', **PG)
        part('fsus.brg', 'Strut thrust bearing {S}', tub(62, 24, 8, (0, 0, top - 14.8), c=1), SS, 'plastic_black', lr=True, mot='F{s}.st', **PG)
    TF = T(*L.TOPM); ST3 = L.ST3
    with place(TF):  # flange below the tower sheet, rubber dome through its opening
        mt = S(MF.extrude(CS.batch_hull([CS([circ(30, x, y)]) for x, y in ST3] + [CS([circ(116)])]), 4)).at(0, 0, -2.9) - cyl(84, 30, (0, 0, -20)) + rev([(41.9, 1.1), (51.5, 1.1), (51.5, -2.9), (45, -2.9), (45, -20), (41.9, -22)])
        part('fsus.mount', 'Strut mounting (rubber) {S}', [(mt - [cyl(9.6, 30, (x, y, -15)) for x, y in ST3], 'steel_zinc'), (rev([(15, -22), (41.8, -19), (41.8, 1.2), (51.4, 1.2), (51.4, 13, 3), (47, 21.5, 7), (28, 24, 3), (23.4, 23, 2), (22.6, 9, 3), (15, 7.5), (15, 3)]), 'rubber'), (rev([(7.2, -26), (14.9, -26), (14.9, 1.5), (7.2, 3)][:3] + [(14.9, 3), (7.2, 3)]), 'steel')], SS, lr=True, mot='body', src='M/P', pg=[622, 625], note='Three studs in an uneven triangle: it fits in one position only. Pattern measured in photos, about 5 mm.')
        part('fsus.sheet', 'Sheet between mounting and tower {S}', S(MF.extrude(CS.batch_hull([CS([circ(28, x, y)]) for x, y in ST3] + [CS([circ(118)])]) - CS([circ(104)]) - CS([circ(11, x, y) for x, y in ST3]), 1.1)).at(0, 0, 1.15), SS, 'gasket', lr=True, mot='body', src='M', pg=[622])
        bolt('ST10x28', [(x, y, 16.) for x, y in ST3], '-z', None, SS, 'body', lr=True, n='Strut mounting stud {S}'); bolt('N10', [(*ST3[0], 4.05)], '-z', (47, 62), SS, 'body', lr=True, n='Strut mounting nut {S}', pg=622)
        bolt('NH14', (0, 0, 3), '-z', (79, 109), SS, 'F{s}.st', lr=True, n='Piston rod nut {S}', pg=625)
    for s, q, dz in ((1, 'left', 0.), (-1, 'right', 1.65)): bolt('N10', [(L.TOPM[0] + x, s * (L.TOPM[1] + y), L.TOPM[2] + 4.05 + dz) for x, y in ST3[1:]], '-z', (47, 62), SS, 'body', n=f'Strut mounting nut {q}', pg=622)  # the two rear nuts on the right also hold the relay bracket
    # clevis as two plates around the knuckle ear, welded to the tube
    v = unit(np.cross(ZS, (1, 0, 0))); v = v * np.sign(v[1])
    part('fsus.clevis', 'Strut-to-knuckle bracket {S}', U([ext(prof([(-50, -66, 14), (50, -66, 14), (50, 24, 10), (-50, 24, 10)])[0], 5, tuple(SC + A(s * 31.5 - 2.5, 0, 0)), 'x', x=ZS) for s in (-1, 1)]) + tub(60, 51, 100, tuple(SC - ZS * 50), ZS) - [cyl(50.9, 120, tuple(SC - ZS * 60), ZS)] - [cyl(14.4, 100, tuple(SC + VO * VB + ZS * s * 30 + A(-50, 0, 0)), 'x', lab='M14 strut bolt') for s in (-1, 1)], SS, 'paint_black', lr=True, mot='F{s}.kn', **PG)
    for s in (-1, 1): bolt('FB14x60b', tuple(SC + ZS * s * 30 + VO * VB + A(34.2, 0, 0)), '-x', (103, 126), SS, 'F{s}.kn', lr=True, n='Strut to knuckle bolt {S}', pg=622); bolt('N14b', tuple(SC + ZS * s * 30 + VO * VB + A(-34.2, 0, 0)), 'x', (103, 126), SS, 'F{s}.kn', lr=True, n='Strut to knuckle nut {S}', pg=622)
    # ----- knuckle, bearing, hub
    kn = dict(mot='F{s}.kn', lr=True, pg=[515, 516, 517]); wh = dict(mot='F{s}.wh', lr=True)
    part('fsus.knuckle', 'Steering knuckle {S}', knuckle(), SK, 'iron_cast', src='P/D', note='Bearing bore 74, pinch bore 18 from catalogue parts; outer shape from manual drawing M-5.', **kn)
    part('fsus.bearing', 'Front wheel bearing 40x74x40 {S}', [(tub(74, 64, 40, (0, YB0, 0), 'y', c=1.2), 'steel_polished'), (tub(48, 40, 19.8, (0, YB0, 0), 'y', c=.8) + tub(48, 40, 19.8, (0, YB0 + 20.2, 0), 'y', c=.8), 'steel_polished'), (tub(63.5, 48.5, 1.2, (0, YB0 + 1, 0), 'y') + tub(63.5, 48.5, 1.2, (0, YB0 + 37.8, 0), 'y'), 'rubber'), (U([sph(11.5, (28 * cosd(a), YB0 + 11, 28 * sind(a))) for a in range(0, 360, 26)][:13]) + U([sph(11.5, (28 * cosd(a), YB0 + 29, 28 * sind(a))) for a in range(0, 360, 26)][:13]), 'steel_chrome')], SK, src='C', dims=['brg_f'], note='Pressed in. Maximum play 0.05 mm.', **kn)
    part('fsus.snapring', 'Bearing snap ring {S}', tub(77.6, 67, 1.7, (0, YB0 + 40.2, 0), 'y') - box(16, 10, 30, (0, YB0 + 41, 38)), SK, 'steel_spring', **kn); part('fsus.inseal', 'Knuckle inner oil seal {S}', tub(66, 57, 5, (0, 702.8, 0), 'y'), SK, 'rubber_brown', src='C', **kn)
    hb = hub(); part('fsus.hub', 'Front wheel hub {S}', hb, SK, 'steel_forged', src='P', pg=[515, 517], dims=['pcd'], **wh); part('fsus.hubbolt', 'Wheel stud M12x1.5 {S}', U([cyl(12, 38, (50 * sind(a), HY - 18, 50 * cosd(a)), 'y', c=1) + cyl(17, 4, (50 * sind(a), HY - 22, 50 * cosd(a)), 'y') for a in range(45, 405, 90)]), SK, 'steel_zinc', pg=[515], **wh); bolt('NL22s', (0, HY - 4.8, 0), '-y', (236, 318), SK, 'F{s}.wh', lr=True, n='Front hub nut (new, stake it) {S}', pg=518)
    sh = rev([(49.05, 0), (61.2, 0), (61.2, 23), (128, 23), (128, 16), (129.3, 16), (129.3, 24.3), (60, 24.3), (60, 1.3), (49.05, 1.3)], (0, 744.6, 0), '-y') - [box(130, 60, 156, (118, 722, 0)), cyl(40, 40, (-60, 705, 70), 'y')]; part('fsus.dustcover', 'Brake dust cover {S}', sh, SK, 'steel_zinc', note='Pressed onto the knuckle (special tool in the manual).', **kn)
    # ----- brake
    Fd = frame('y', 'z', (0, HY, 0)); part('fbrk.disc', 'Front brake disc 257 x 22 {S}', disc(d.disc_f, 22, d.disc_f_h, True), SB, 'iron_disc', at=Fd, src='M/C', pg=[561, 577], dims=['disc_f', 'disc_f_h', 'pcd'], **wh)
    ym = HY - d.disc_f_h + 11; br = dict(mot='F{s}.kn', lr=True, pg=[577, 579]); part('fbrk.caliper', 'Front brake caliper {S}', caliper(), SB, 'iron_cast', src='P', note='Piston 54 mm (manual). Body shape from manual drawing P-18.', **br); part('fbrk.piston', 'Caliper piston 54 mm {S}', rev([(0, 0), (27, 0, 1), (27, 36, 1), (21, 36), (21, 6), (0, 6)], (94, ym - 26.7 - 36, 0), 'y', lab='piston 54'), SB, 'steel_chrome', src='M', **br); part('fbrk.dustseal', 'Caliper dust seal {S}', tub(62, 54.2, 4, (94, ym - 30.6, 0), 'y'), SB, 'rubber', **br)
    ro = 94; part('fbrk.pad_o', 'Outer brake pad {S}', pad(104, 42, ym + 11.1, 1, ro), SB, src='M', dims=['disc_f'], note='Lining area 4300 mm², thickness new 10 mm.', **br); part('fbrk.pad_i', 'Inner brake pad {S}', pad(104, 42, ym - 11.1, -1, ro), SB, src='M', note='Lining area 4300 mm², thickness new 10 mm.', **br)
    for z in (-60, 60): bolt('SB12x82', (CAL[0], YL_ - 1, z), 'y', (40, 49), SB, 'F{s}.kn', lr=True, n='Front caliper bolt {S}', pg=577)
    part('fbrk.boots', 'Caliper sleeves and boots {S}', [(U([tub(14.9, 12.2, 64, (CAL[0], YL_ - .5, z), 'y') for z in (-60, 60)]), 'steel_zinc'), (U([tub(23, 15.2, 2.4, (CAL[0], YL_ + 61.6, z), 'y') for z in (-60, 60)]), 'rubber')], SB, **br); part('fbrk.bleeder', 'Bleeder screw {S}', cyl(9, 18, (90, 668, 47), (0, -.4, 1)) + hexa(8, 6, (90, 665, 55), (0, -.4, 1)), SB, 'steel_zinc', tq=[6.9, 9.8], **br)
    # ----- lower arm
    am, pt, xr = arm(); AP = dict(lr=True, pg=[629, 630]); SA_ = 'Front suspension/Lower arm'
    part('farm.arm', 'Lower arm {S}', am - cyl(25, 26, (54.5 - .548 * 18, 585.9 - .825 * 18, -92.6 - .139 * 18), (.548, .825, .139)), SA_, 'paint_black', mot='F{s}.arm', src='P', note='Outline traced from a square-on photo of the part (scale ±2 %).', **AP); part('farm.fbush', 'Lower arm front bush {S}', [(tub(39, 24, 42, (L.FB[0] - 21, L.FB[1], L.FB[2]), 'x'), 'rubber'), (tub(24, 14.3, 50, (L.FB[0] - 25, L.FB[1], L.FB[2]), 'x', lab='bush sleeve 14'), 'steel_zinc')], SA_, mot='F{s}.arm', src='P', **AP)
    rx = L.RB_[0]; ry, rz = L.RB_[1], L.RB_[2] - 4; part('farm.shaft', 'Lower arm rear shaft {S}', cyl(20, xr + 40 - rx - 24, (xr + 40, ry, rz), '-x') + cyl(14, 72, (rx + 26, ry, rz), '-x', c=1), SA_, 'steel', mot='F{s}.arm', **AP); part('farm.rbush', 'Lower arm rear bush {S}', [(tub(52, 24, 40, (rx + 20, ry, rz), '-x', c=3), 'rubber'), (tub(24, 14.4, 48, (rx + 24, ry, rz), '-x'), 'steel_zinc')], SA_, mot='body', src='P', **AP); part('farm.rwash', 'Rear bush washers {S}', tub(44, 14.4, 3, (rx + 27, ry, rz), '-x') + tub(44, 14.4, 3, (rx - 24, ry, rz), '-x'), SA_, 'steel_zinc', mot='F{s}.arm', **AP); bolt('N14', (rx - 27, ry, rz), 'x', (94, 116), SA_, 'F{s}.arm', lr=True, n='Lower arm rear nut {S}', pg=629)
    bk = tub(60, 52, 36, (rx + 18, ry, rz), '-x', lab='bush bracket') + ext(prof([(-17.5, -4), (17.5, -4), (17, 74, 8), (-17, 74, 8)])[0], 5, (rx, ry, rz + 21), 'z', x='x') + ext(prof([(-17.5, 4), (17.5, 4), (17, -92, 8), (-17, -92, 8)])[0], 5, (rx, ry, rz + 21), 'z', x='x') - cyl(52, 60, (rx + 30, ry, rz), '-x'); RBH = [(rx, ry + 58), (rx, ry - 48), (rx, ry - 78)]
    part('farm.bracket', 'Lower arm rear bush bracket {S}', bk - [cyl(12.6, 30, (x, y, rz + 10), lab='M12') for x, y in RBH], SA_, 'paint_black', mot='body', src='P', **AP); bolt('FB12x30', [(x, y, rz + (20.9 if y > ry else 16.9)) for x, y in RBH], 'z', (94, 131), SA_, 'body', lr=True, n='Lower arm bracket bolt {S}', pg=629); bolt('FB14x90', (L.FB[0] + 32, L.FB[1], L.FB[2]), '-x', (94, 126), SA_, 'body', lr=True, n='Lower arm front bolt {S}', pg=629)
    bz = L.BJ[2]; bjx, bjy = L.BJ[0], L.BJ[1]; px_ = pt(200, 0)[0]
    bj = rev([(0, -24), (20, -24), (21, -21), (21, -8), (17, -3), (13, -2), (13, -14), (0, -16)]) + sph(27, (0, 0, -11)) if False else rev([(0, -26), (19, -26, 3), (21, -20), (21, -7), (16, -3), (13.5, -3), (13.5, -9), (0, -9)]); plate = ext(prof([(px_ - 21, pt(0, 940)[1], 6), (px_ + 21, pt(0, 940)[1], 6), (px_ + 21, pt(0, 805)[1], 4), (bjx + 22, bjy + 4, 20), (bjx, bjy + 23, 16), (bjx - 22, bjy + 4, 20), (px_ - 21, pt(0, 805)[1], 4)])[0], 9, (0, 0, bz - 13.5)) - cyl(26, 40, (bjx, bjy, bz - 14), 'z') * 1 if False else ext(prof([(px_ - 21, pt(0, 940)[1], 6), (px_ + 21, pt(0, 940)[1], 6), (px_ + 21, pt(0, 805)[1], 4), (bjx + 21, bjy + 2, 20), (bjx, bjy + 22, 14), (bjx - 21, bjy + 2, 20), (px_ - 21, pt(0, 805)[1], 4)])[0], 9, (0, 0, bz - 12.5))
    part('farm.balljoint', 'Lower ball joint {S}', [((bj.at(*L.BJ) + plate) - sph(25.6, tuple(L.BJ - KA * 13)) - cyl(20, 40, tuple(L.BJ - KA * 8), KA), 'steel_dark')], SA_, mot='F{s}.arm', src='C/P', note='Stud 18 mm, bolted with M12x1.25 (catalogue).', **AP); part('farm.bjstud', 'Ball joint stud and boot {S}', [(sph(25, (0, 0, -13)) + cyl(17.9, 54, (0, 0, -8), c=1) - tor(26, 11, (0, 0, 27)), 'steel_polished'), (rev([(9.5, 8), (12, 8), (20, 0), (18, -6), (15.8, -6), (17, 0), (9.5, 6)]), 'rubber')], SA_, at=frame(KA, 'x', tuple(L.BJ)), mot='F{s}.kn', src='C', **AP)
    bolt('FB12x34', [(px_, pt(0, v)[1], bz - 13) for v in (818, 920)], 'z', (94, 116), SA_, 'F{s}.arm', lr=True, n='Ball joint to arm bolt {S}', pg=629); bolt('N12', [(px_, pt(0, v)[1], -87.6 if pt(0, v)[1] > 620 else -81.9) for v in (818, 920)], '-z', (94, 116), SA_, 'F{s}.arm', lr=True, n='Ball joint to arm nut {S}', pg=629); bolt('FB12x52b', tuple(L.BJ + A(16, 22, 27)), '-y', (44, 58), SA_, 'F{s}.kn', lr=True, n='Ball joint pinch bolt {S}', pg=629); bolt('N12b', tuple(L.BJ + A(16, -20, 27)), 'y', (44, 58), SA_, 'F{s}.kn', lr=True, n='Ball joint pinch nut {S}', pg=629)
    # ----- stabilizer bar and links
    lk = pt(266, 994); lt = A(lk[0] - 4, lk[1] - 4, -22.); SBZ = -18; bar = [(lt[0] - 11, lt[1] - 19.5, lt[2]), (lt[0] - 28, lt[1] - 25, -21), (-92, 487, -16), (-118, 458, -8), (-156, 432, 1), (-206, 423, 6), (-252, 386, -3), (-291, 326, SBZ), (-291, 180, SBZ)]; full = bar + [(q[0], -q[1], q[2]) for q in bar[::-1]]
    fl = lambda s: box(33, 26, 10, (lt[0] - 6, s * (lt[1] - 19.5), lt[2]), r=10, a='y', x='x') - cyl(10.6, 40, (lt[0], s * (lt[1] - 24) - 20, lt[2]), 'y', lab='M10'); part('fsta.bar', 'Front stabilizer bar 24 mm', pipe(full, d.bar_f, Rb=38, up=(0, 0, 1)) + fl(1) + fl(-1), 'Front suspension/Stabilizer', 'paint_black', mot='fbarL', flex=('fbarR', full, (.36, .64)), src='M/P', pg=[632, 634], dims=['bar_f'], axz=float(SBZ), note='Diameter 24 mm (manual), shape from photos.')
    ln = pipe([(lk[0], lk[1], -68), (lk[0], lk[1], -54), (lt[0], lt[1], lt[2] - 14), (lt[0], lt[1], lt[2])], 10, Rb=8) + sph(24, tuple(lt)) + sph(24, (lk[0], lk[1], -72)); part('fsta.link', 'Stabilizer link {S}', [(ln, 'steel_zinc')], 'Front suspension/Stabilizer', lr=True, mot='F{s}.lnk', src='E', pg=[634], ends=[[float(v) for v in (lk[0], lk[1], -72)], [float(v) for v in lt]]); bolt('N10', (lt[0], lt[1] - 33, lt[2]), 'y', (44, 60), 'Front suspension/Stabilizer', 'fbar{s}', lr=True, n='Stabilizer link nut (bar) {S}', pg=634); bolt('N10', (lk[0], lk[1], -103), 'z', (44, 60), 'Front suspension/Stabilizer', 'F{s}.arm', lr=True, n='Stabilizer link nut (arm) {S}', pg=629)
    part('fsta.studu', 'Stabilizer link stud, upper {S}', cyl(10, 36, (lt[0], lt[1] - 11.6, lt[2]), '-y', c=1), 'Front suspension/Stabilizer', 'thread_z:1.25', lr=True, mot='fbar{s}', src='E', pg=[634]); part('fsta.studl', 'Stabilizer link stud, lower {S}', cyl(10, 40, (lk[0], lk[1], -83.6), '-z', c=1), 'Front suspension/Stabilizer', 'thread_z:1.25', lr=True, mot='F{s}.arm', src='E', pg=[634])
    bs = (-291., 262., SBZ); part('fsta.bush', 'Stabilizer bush {S}', ext(region(rrect(44, 40, 14)[0], neg=[circ(24)]), 34, (bs[0], bs[1] + 17, bs[2]), '-y', x='x'), 'Front suspension/Stabilizer', 'rubber', lr=True, mot='body', pg=[634]); part('fsta.bracket', 'Stabilizer bracket {S}', ext(region(prof([(-25, -23, 16), (25, -23, 16), (25, 23), (-25, 23)])[0], rrect(98, 5, 2, 0, 20.5)[0], neg=[prof([(-22, -20, 13), (22, -20, 13), (22, 30), (-22, 30)])[0]]), 32, (bs[0], bs[1] - 16, bs[2]), 'y', x='x'), 'Front suspension/Stabilizer', 'steel_zinc', lr=True, mot='body', pg=[634]); part('fsta.spacer', 'Stabilizer bracket spacer {S}', tub(20, 10.6, 17.6, (bs[0] + 38, bs[1], bs[2] - 23.2), '-z'), 'Front suspension/Stabilizer', 'steel_zinc', lr=True, mot='body', src='E'); bolt('FB10x40', (bs[0] + 38, bs[1], bs[2] - 18), '-z', (44, 60), 'Front suspension/Stabilizer', 'body', lr=True, n='Stabilizer bracket bolt {S}', pg=634); bolt('FB10x22', (bs[0] - 38, bs[1], bs[2] - 18), '-z', (44, 60), 'Front suspension/Stabilizer', 'body', lr=True, n='Stabilizer bracket bolt {S}', pg=634)
    drive_shafts(); wheels()
    # ABS sensor
    part('fbrk.abs', 'Front ABS wheel speed sensor {S}', [(cyl(17.5, 45, (-14, 706, 62), '-y', c=1) + box(34, 8, 22, (-22, 660, 66), 3) + cyl(11, 14, (-14, 658, 66), '-y', c=1), 'plastic_black')], SB, lr=True, mot='F{s}.kn', src='M', pg=[599, 600], note='Resistance 1.3-2.0 kOhm at 20 C, gap to the rotor 0.3-1.1 mm (manual).'); bolt('FB8x16', (-32, 657, 66), 'y', (16, 22), SB, 'F{s}.kn', lr=True, n='ABS sensor bolt {S}', pg=599)
    k1 = SC + ZS * 118 + A(-38, -8, 0); w1 = [(-14, 650, 66), (-16, 632, 64), (-42, 626, 58), (-72, 626, 92), (-74, 600, 162), tuple(k1 - ZS * 16), tuple(k1)]; b1, bn = L.ABSH, L.ABSN; w2 = [tuple(k1), tuple(k1 + A(-14, -2, 6)), (-104, 550, 250), (-122, 542, 262), tuple(b1 + bn * 24), tuple(b1)]
    part('fbrk.abswire1', 'Front ABS sensor wire, sensor to strut {S}', [(pipe(route('fbrk.abswire1', w1, 5.5), 5.5, sp=True), 'rubber'), (box(12, 16, 12, tuple(k1), 2) + box(14, 3, 12, tuple(k1 + A(8, 5, 0))), 'steel_zinc')], SB, lr=True, mot='F{s}.kn', src='M', pg=[599])
    part('fbrk.abswire2', 'Front ABS sensor wire, strut to body {S}', [(pipe(route('fbrk.abswire2', w2, 5.5), 5.5, sp=True), 'rubber')], SB, lr=True, mot='F{s}.kn', flex=('body', w2), src='M', pg=[599])
    part('fbrk.absplug', 'Front ABS sensor connector {S}', [(tub(26, 5.6, 5, tuple(b1 + bn * 6.4), tuple(-bn)) + tub(21, 5.6, 9, tuple(b1 + bn * 2), tuple(-bn)) + tub(9, 5.6, 20, tuple(b1 + bn * 4), tuple(-bn)) + cyl(9, 8, tuple(b1 - bn * 14), tuple(-bn)), 'rubber')], SB, lr=True, mot='body', src='E', pg=[599])


def drive_shafts():
    ob, ir, cg, bl = cvjoint(); 
    for s, LEN, sg in (('L', d.shaft_L, 1), ('R', d.shaft_R, -1)):
        o = A(L.CVO[0], sg * L.CVO[1], L.CVO[2]); zc, xc = L.DIFF[2], L.DIFF[0]; dy = math.sqrt(LEN ** 2 - (o[0] - xc) ** 2 - (o[2] - zc) ** 2); i = A(xc, sg * (abs(o[1]) - dy), zc); u = unit(o - i); nm = 'left' if s == 'L' else 'right'
        Fo = frame((0, sg, 0), 'x', tuple(o)); Fs = frame(tuple(u), 'x', tuple(i)); P = dict(pg=[526, 528, 530, 532, 533]); w = f'F{s}.wh'; sm = f'F{s}.sh'; im = f'F{s}.in'
        part(f'drv.outer.{s}', f'Outer joint (Bell joint), {nm}', ob, SD, 'steel', at=Fo, mot=w, src='C/P', note='26 splines at the hub, M22x1.5, seal 56 mm, ABS ring 44 teeth (catalogue).', **P); part(f'drv.race.{s}', f'Outer joint inner race, {nm}', ir, SD, 'steel', at=Fs @ T(0, 0, LEN), mot=sm, **P); part(f'drv.cage.{s}', f'Joint cage, {nm}', cg, SD, 'steel_dark', at=Fs @ T(0, 0, LEN), mot=f'F{s}.cg', **P); part(f'drv.balls.{s}', f'Joint balls, {nm}', bl, SD, 'steel_chrome', at=Fs @ T(0, 0, LEN), mot=f'F{s}.cg', **P)
        g44 = tub(98, 87.2, 11, (0, 0, -20)) - [box(12, 4, 20, (50 * cosd(a), 50 * sind(a), -14)).rot('z', 0) if False else box(9, 3.6, 20, (49, 0, -14)).rot('z', a) for a in np.arange(0, 360, 360 / 44)]; part(f'drv.absring.{s}', f'ABS sensor rotor 44 teeth, {nm}', g44, SD, 'steel_zinc', at=Fo, mot=w, src='C', pg=[532])
        shf = rev([(0, -14), (11.5, -14), (11.5, 14), (13.2, 18), (13.2, 60), (11.5, 64), (11.5, LEN + 13), (0, LEN + 13)], lab='drive shaft 23'); part(f'drv.shaft.{s}', f'Drive shaft, {nm}', shf, SD, 'steel_dark', at=Fs, mot=sm, src='M', dims=[f'shaft_{s}', 'shaft_d'], pg=[512, 533], note=f'{LEN} mm between joint centres; total length {"633.4-643.4" if s == "L" else "640.5-650.5"} mm.')
        part(f'drv.boot_o.{s}', f'Outer joint boot, {nm}', boot(46.4, 13, 92, 6, amp=5), SD, 'rubber', at=Fs @ frame('-z', 'x', (0, 0, LEN - 18)), mot=w, flex=(sm, [tuple((Fs @ A(0, 0, LEN - q, 1))[:3]) for q in (18, 110)], (.08, .7)), **P); part(f'drv.boot_i.{s}', f'Inner joint boot, {nm}', boot(41.6, 13, 96, 5), SD, 'rubber', at=Fs @ T(0, 0, 16), mot=im, flex=(sm, [tuple((Fs @ A(0, 0, q, 1))[:3]) for q in (16, 112)], (.04, .72)), **P); part(f'drv.bands.{s}', f'Small boot bands, {nm}', tub(28, 25.6, 7, (0, 0, LEN - 109)) + tub(28, 25.6, 7, (0, 0, 104)), SD, 'steel_zinc', at=Fs, mot=sm, **P)
        part(f'drv.bando.{s}', f'Large boot band, outer joint, {nm}', tub(94.5, 92.4, 8, (0, 0, LEN - 28)), SD, 'steel_zinc', at=Fs, mot=w, **P); part(f'drv.bandi.{s}', f'Large boot band, inner joint, {nm}', tub(85, 82.8, 8, (0, 0, 19)), SD, 'steel_zinc', at=Fs, mot=im, **P)
        tri = tub(40, 23, 22, (0, 0, -11), c=1) + U([cyl(16, 30, (0, 0, 0), (cosd(a), sind(a), 0)) - cyl(23, 40, (0, 0, -20)) for a in (0, 120, 240)]); rol = U([rev([(8.4, -9), (15, -9), (17, -5, 3), (17, 5, 3), (15, 9), (8.4, 9)], (22 * cosd(a), 22 * sind(a), 0), (cosd(a), sind(a), 0), log=False) for a in (0, 120, 240)]); part(f'drv.tripod.{s}', f'Tripod joint, {nm}', [(tri, 'steel'), (rol, 'steel_chrome')], SD, at=Fs, mot=sm, src='M', **P)
        Fi = frame((0, sg, 0), 'x', tuple(i)); stub = 124 if s == 'L' else 46
        tl = rev([(0, -30), (39, -30), (39, 28), (0, 28)], log=False) - rev([(0, -22), (20, -22), (20, 40), (0, 40)], log=False) - [cyl(35.4, 70, (22 * cosd(a), 22 * sind(a), -22), 'z') for a in (0, 120, 240)] - [cyl(30, 80, (47 * cosd(a), 47 * sind(a), -40)) for a in (60, 180, 300)]
        tl = tl + (rev([(0, -stub), (13, -stub), (13, -78), (15, -76), (17.5, -64), (17.5, -46), (24, -44), (24, -30), (0, -30)], lab='stub') if s == 'L' else rev([(13.2, -74), (22, -74), (24, -70), (24, -30), (0, -30), (0, -34), (13.2, -36)], lab='splined socket')); part(f'drv.inner.{s}', f'Inner joint outer ring (tripod), {nm}', tl, SD, 'steel', at=Fi, mot=im, src='P', **P); part(f'drv.stopring.{s}', f'Stopper ring, {nm}', tor(75, 2.4, (0, 0, 25.5)) - box(20, 16, 10, (37, 0, 25)), SD, 'steel_spring', at=Fi, mot=im, pg=[530])
        if s == 'R':
            part('drv.damper', 'Dynamic damper (right shaft)', [(tub(56, 34, 50, (0, 0, 238), c=3), 'steel_dark'), (tub(34, 23, 74, (0, 0, 226)), 'rubber')], SD, at=Fs, mot=sm, src='M', pg=[532], note='Fitting position: 247-253 mm from the threaded end of the shaft to the wheel side edge of the damper.')
            y1 = i[1] - (-1) * 0; yr = i[1] + 38; yl = yr + d.jshaft; js = rev([(0, 0), (12.5, 0), (12.5, 34), (14, 36), (17.5, 44), (17.5, 64), (13, 68), (13, 232), (15, 236), (17.5, 238), (17.5, 268), (13, 284), (12.8, d.jshaft), (0, d.jshaft)], lab='joint shaft 26') + tub(46, 34, 4, (0, 0, 240)); SJ = 'Drive shafts/Joint shaft'
            part('drv.jshaft', 'Joint shaft (intermediate shaft)', js, SJ, 'steel', at=frame('y', 'x', (xc, yr, zc)), mot='FR.in', src='M', dims=['jshaft', 'jshaft_d'], pg=[512, 526], note='339.6 mm long, 26 mm diameter, 24+ splines.')
            yb = yr + 44; ye = yb - L.ENG[1]; dx, dz = -165., -95.; ex = -104.; HB_ = [(ex, ye - 3, z) for z in (6, 30, 54)]  # bracket on the rear face of the block (engine frame)
            with place(L.ENGINE):
                JB = Cast((dx - 48, ye - 26, dz - 48), (ex + 4, ye + 40, 82), 1.5); JB.cyl(84, 30, (dx, ye - 4, dz), 'y', r=3).cap((dx + 4, ye + 10, dz + 34), (ex - 10, ye - 3, 44), 30, 26, k=10).cap((dx + 26, ye + 10, dz + 14), (ex - 10, ye - 3, 6), 30, 26, k=10).box(14, 30, 76, (ex - 6, ye - 3, 30), 4, k=8)
                part('drv.jbracket', 'Joint shaft bearing bracket', JB.mesh(tol=.09).cut('x', ex) - [cyl(62, 60, (dx, ye - 8, dz), 'y', lab='bearing bore 62')] - [cyl(10.6, 60, (ex - 40, y, z), 'x', lab='M10') for _, y, z in HB_] - [cyl(20, 40, (ex - 53, y, z), 'x') for _, y, z in HB_], SJ, 'iron_cast', mot='eng', src='P', pg=[526, 527], note='Bolt positions on the block estimated.'); bolt('FB10x40', [(ex - 13.2, y, z) for _, y, z in HB_], 'x', (43, 61), SJ, 'eng', n='Joint shaft bracket bolt', pg=524)
            part('drv.jbearing', 'Joint shaft bearing', [(tub(62, 52, 16, (xc, yb, zc), 'y', c=1) + tub(43, 35, 16, (xc, yb, zc), 'y', c=1), 'steel_polished'), (tub(52, 43, 2, (xc, yb + 1, zc), 'y') + tub(52, 43, 2, (xc, yb + 13, zc), 'y'), 'rubber')], SJ, mot='eng', src='E', pg=[526]); part('drv.jseals', 'Joint shaft dust seals', tub(62, 34, 6, (xc, yb - 7, zc), 'y') + tub(62, 34, 6, (xc, yb + 18, zc), 'y'), SJ, 'rubber', mot='eng', pg=[526, 527])


def wheels():
    (w, cap, valve), t = alloy(), tyre(); P = dict(lr=False, pg=[613]); N_ = "7-spoke alloy wheel, 4 x 100, drawn from photos of your car. Width and offset are assumed to be those of the steel wheel (5.5J ET45); the real numbers are cast on the inside. Tighten nuts 89-127 Nm."
    for s, sg in (('L', 1), ('R', -1)):
        for a, x, m, n in (('F', 0., f'F{s}.wh', 'front'), ('R', -L.WB, f'R{s}.wh', 'rear')):
            F = frame((0, sg, 0), 'z', (x, sg * L.HT, 0)); nm = 'left' if sg > 0 else 'right'; part(f'whl.rim.{a}{s}', f'Alloy wheel 14 in, {n} {nm}', [(w, 'paint_silver'), (cap, 'paint_silver'), (valve, 'rubber')], SWh, at=F, mot=m, src='P', dims=['et', 'pcd'], note=N_, **P); part(f'whl.tyre.{a}{s}', f'Tyre 185/65 R14, {n} {nm}', t, SWh, 'rubber_tyre', at=F, mot=m, src='M', note='Pressure 220 kPa (2.2 bar) per manual; check the label on your car.', **P)
            bolt('WN12', [(x + 50 * sind(q), sg * (L.HUBF + 12.), 50 * cosd(q)) for q in range(45, 405, 90)], (0, -sg, 0), (89, 127), SWh, m, n=f'Wheel nut, {n} {nm}', pg=512)

if __name__ == '__main__':
    import sys, time; t = time.time(); build(); print(len(REG.parts), len(REG.bolts), round(time.time() - t, 1))
