"""Engine bay sheet metal, strut towers, side members, radiator support, floor.  Vehicle frame.  Boundaries: estimated, fixed to the known hard points."""
from core import *
import layout as L
SB, SF = 'Body/Engine bay', 'Body/Floor and rear'
FW, XF = L.FW, 470.; TW = 206.


def bay():
    """cavity of the engine bay as one solid; the sheet metal is its skin"""
    lo, hi = (-372, -712, -150), (520, 712, 590); h = 4.6; c = Cast(lo, hi, h, pad=5)
    c.box(1010, 1264, 480, (FW + 505, 0, 330), 34); c.ext([(-452, -170), (461, -170), (461, 130, 26), (-452, 130, 26)], 1010, (FW, 0, 0), 'x', x='y', r=6, k=26)
    c.box(1010, 1180, 70, (FW + 505, 0, 545), 20, k=10)
    # wheel arches and strut towers push into the bay
    for s in (-1, 1):
        c.cyl(690, 400, (0, s * 556, 8), 'y' if s > 0 else '-y', sub=True, r=30, k=26)
        for x0, y0 in ((-1, 462), (1, 492)):  # clearance for the tyre at full lock (swept from the steering geometry)
            a = Cast(lo, hi, h, pad=5); a.cyl(716, 400, (0, s * y0, 14), 'y' if s > 0 else '-y', r=30); b_ = Cast(lo, hi, h, pad=5); b_.box(420, 900, 900, (x0 * 270, s * 700, 0), 20); a.D = np.maximum(a.D, b_.D); c.cutby(a, 18)
        t = L.TOPM * A(1, s, 1); b = L.BJ * A(1, s, 1); ax_ = unit(t - b); p0 = t - ax_ * 420 + A(0, s * 12, 0); c.cyl(TW + 74, 424, tuple(p0), tuple(ax_), d2=TW, r=26, sub=True, k=26); c.box(200, 220, 900, (t[0] - 6, s * 706, 84), 40, sub=True, k=34)
    c.box(70, 420, 96, (FW + 8, 300, 440), 26, sub=True, k=22) if False else None
    c.box(60, 330, 330, (FW - 4, 20, -120), 60, k=26)  # tunnel mouth
    o = c.copy(); o.D = o.D - 1.7; b = o.mesh(tol=.35) - c.mesh(tol=.35)
    X = [box(1400, 1500, 200, (100, 0, 640)), box(400, 2000, 1000, (XF + 200, 0, 200)), box(1100, 1100, 300, (300, 0, -160)), box(900, 2000, 170, (390, 0, -102)), box(120, 300, 240, (FW - 6, 20, -150)), box(1300, 2000, 200, (200, 0, -260)), box(90, 1000, 120, (FW, 0, -118))]
    for s in (-1, 1):
        t = L.TOPM * A(1, s, 1); X += [cyl(82, 60, tuple(t - A(0, 0, 30)), 'z', lab='strut tower opening')] + [cyl(11, 60, tuple(t + A(62 * cosd(a), s * 62 * sind(a), -30)), 'z', lab='strut mount hole') for a in (90, 210, 330)]
        X += [box(190, 330, 250, (-14, s * 580, -40)), ]  # open to the strut and drive shaft
    X += [cyl(96, 60, (FW - 30, 290, 236), 'x', lab='steering shaft'), cyl(74, 60, (FW - 30, 392, 384), 'x', lab='brake booster')] + [cyl(9, 60, (FW - 30, 392 + a, 384 + q), 'x', lab='M8 booster stud') for a in (-45, 45) for q in (-38, 38)] + [cyl(38, 60, (FW - 30, 236, 372), 'x', lab='clutch master'), cyl(28, 60, (FW - 30, -70, 296), 'x', lab='heater'), cyl(28, 60, (FW - 30, -30, 258), 'x', lab='heater'), cyl(60, 60, (FW - 30, -380, 384), 'x', lab='A/C pipes'), cyl(36, 60, (FW - 30, 120, 420), 'x', lab='harness')]
    return b - X


def member(s):
    """front side member: closed box from the firewall to the radiator support"""
    P = np.array([[-336, 418, -44], [-262, 424, -6], [-170, 426, 44], [-86, 440, 72], [10, 468, 78], [300, 470, 80], [XF + 60, 470, 74]], float); P = fillet_path([tuple(p) for p in P], 160); P[:, 1] *= s
    o = sweep(rrect(118, 62, 8)[0], P, up=(0, 0, 1)); Q = P.copy(); Q[0] += A(-1, 0, 0); Q[-1] += A(1, 0, 0); i = sweep(rrect(114, 58, 6)[0], Q, up=(0, 0, 1)); nb = lambda g: box(330 + 2 * g, 60, 300, (155, 432 + g, 77))
    if s > 0: o = o - nb(0); i = i - nb(2)  # recess for the gearbox end cover
    return o - i - [cyl(14.6, 200, (-58, s * 452, -100), 'z', lab='M14 crossmember')]


def cavity(lo, hi, h, f, t, cut, tol=.5):
    c = Cast(lo, hi, h, pad=5); f(c); o = c.copy(); o.D = o.D - t; return o.mesh(tol=tol) - c.mesh(tol=tol) - cut


def build():
    G = dict(mot='body', src='E', note='Sheet metal placed around the known hard points; use it as the boundary of the bay, not for exact panel dimensions.')
    part('bod.bay', 'Engine bay panels with strut towers and firewall', bay(), SB, 'paint_body', **G)
    for s, n in ((1, 'left'), (-1, 'right')): part(f'bod.member.{n}', f'Front side member, {n}', member(s), SB, 'paint_body', **G)
    part('bod.grommet', 'Wiring grommet in the firewall', rev([(0, 0), (24, 0, 3), (24, 4), (17.6, 5), (17.6, 9), (22, 11), (12, 24), (0, 24)], (FW + 5, 120, 420), '-x'), SB, 'rubber', **G)
    # radiator support
    up = U([sweep(rrect(46, 74, 8)[0], np.array([[516, y, 364] for y in (-560, 0, 560)], float), up=(0, 0, 1)) - sweep(rrect(42, 70, 6)[0], np.array([[516, y, 364] for y in (-561, 0, 561)], float), up=(0, 0, 1))]); up = up - [cyl(30, 90, (516, y, 314), 'z') for y in np.arange(-450, 460, 150)]
    lo_ = sweep(rrect(52, 78, 8)[0], np.array([[574, y, -124] for y in (-480, 0, 480)], float), up=(0, 0, 1)) - sweep(rrect(48, 74, 6)[0], np.array([[574, y, -124] for y in (-481, 0, 481)], float), up=(0, 0, 1)); lo_ = lo_ + (box(92, 960, 2.4, (508, 0, -122)) - [cyl(22, 40, (505, y, -140), 'z') for y in (-290, 290)]) - [cyl(12.8, 90, (572, y, -180), 'z', lab='M12 mount member') for y in (108, 192)]
    sd = U([box(40, 3, 440, (514, s * 400, 122)) + box(3, 60, 440, (582 - 48, s * 372, 122)) for s in (-1, 1)]); lt = box(16, 42, 430, (570, 0, 122), c=2) - box(12, 38, 440, (570, 0, 122)); part('bod.radsup_u', 'Radiator support, upper', up.at(0, 0, 22), SB, 'paint_body', **G); part('bod.radsup_l', 'Radiator support, lower', lo_, SB, 'paint_body', **G); part('bod.radsup_s', 'Radiator support, sides and hood lock stay', sd + lt, SB, 'paint_body', **G)
    part('bod.cowl', 'Cowl top (wiper tray)', sweep(np.array([(-52, 0), (-50, -60), (56, -74), (62, -10), (60, -10), (54.2, -72), (-48.2, -58.2), (-50.2, 0)])[:, ::-1], np.array([[FW - 52, y, 580] for y in (-660, 0, 660)], float), up=(0, 0, 1)), SB, 'paint_body', **G)
    # floor: cabin tub
    def fl(c):
        c.box(1370, 1330, 420, (-1035, 0, 120), 40); c.box(240, 1500, 150, (-338, 0, -70), 50, sub=True, k=40); c.box(1500, 270, 250, (-1040, -10, -76), 60, sub=True, k=40)  # tunnel
        c.box(760, 1210, 380, (-2060, 0, 260), 50, k=60)
    cb = [box(3000, 2000, 700, (-1300, 0, 440)), cyl(120, 60, (-760, 60, 20), 'z')]; part('bod.floor', 'Front floor and tunnel', cavity((-2480, -690, -110), (-290, 690, 100), 7.0, fl, 1.6, cb), SF, 'paint_body', **G)
    def rf(c):
        c.box(1250, 1240, 700, (-2980, 0, 460), 50); c.cyl(620, 260, (-3110, -10, -60), 'z', r=40, k=20)
        for s in (-1, 1):
            c.cyl(720, 400, (-2605, s * 545, 10), 'y' if s > 0 else '-y', r=30, sub=True, k=26); t = L.R_TOP * A(1, s, 1); c.cyl(230, 330, tuple(t - A(0, -s * 12, 322)), 'z', d2=186, r=26, sub=True, k=30)
        c.box(620, 300, 160, (-3060, -450, 80), 30, sub=True, k=30)
    rc = [box(2000, 2000, 500, (-3000, 0, 752))] + [cyl(74, 60, tuple(L.R_TOP * A(1, s, 1) - A(0, 0, 30)), 'z', lab='rear strut opening') for s in (-1, 1)] + [cyl(11, 60, tuple(L.R_TOP * A(1, s, 1) + A(56 * cosd(a), s * 56 * sind(a), -30)), 'z') for s in (-1, 1) for a in (90, 210, 330)] + [box(300, 260, 420, (-2610, s * 630, 60)) for s in (-1, 1)]
    part('bod.rear', 'Rear floor, wheel houses and spare wheel well', cavity((-3640, -690, -90), (-2320, 690, 600), 7.0, rf, 1.6, rc), SF, 'paint_body', **G)
    for s, n in ((1, 'left'), (-1, 'right')):
        P = fillet_path([(-2330, s * 498, 30), (-2560, s * 498, 44), (-3100, s * 492, 30), (-3540, s * 488, 20)], 200); o = sweep(rrect(78, 62, 8)[0], P, up=(0, 0, 1)); part(f'bod.rearmember.{n}', f'Rear side member, {n}', o - sweep(rrect(74, 58, 6)[0], np.vstack([P[0] + A(1, 0, 0), P[1:-1], P[-1] - A(1, 0, 0)]), up=(0, 0, 1)), SF, 'paint_body', **G)
        o = sweep(rrect(120, 90, 10)[0], np.array([[-420, s * 714, -60], [-1200, s * 714, -62], [-2080, s * 714, -56]], float), up=(0, 0, 1)); part(f'bod.sill.{n}', f'Side sill, {n}', o - sweep(rrect(116, 86, 8)[0], np.array([[-419, s * 714, -60], [-1200, s * 714, -62], [-2081, s * 714, -56]], float), up=(0, 0, 1)), SF, 'paint_body', **G)


if __name__ == '__main__':
    import time; t = time.time(); build(); print(len(REG.parts), len(REG.bolts), round(time.time() - t, 1))
