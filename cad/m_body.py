"""Body structure under the outer panels: rails, engine bay, front panel, floor, wheel houses, boot.  Vehicle frame.
Engine bay and front panel: read from a photo of a 323 BA sedan.  Rails, floor and rear end: body dimension sheet of the 5-door 323 F (same wheelbase), front end shortened to the sedan."""
from core import *
import layout as L
from shellgeo import under_skin, skin
SB, SF, SR_ = 'Body/Engine bay', 'Body/Floor and sills', 'Body/Rear floor and boot'
TW = 206.; ST3 = L.ST3; RT3 = [(56 * cosd(a), 56 * sind(a)) for a in (270, 30, 150)]
G = dict(mot='body', src='E', note='Front from sedan photos (±25 mm); rails, floor and rear end from the dimension sheet of the 323 F with the same wheelbase. Pressed shapes simplified: do not take weld or drill positions from here.')
FLG = [(366, 684, 408), (325, 684, 428), (210, 684, 478), (95, 683, 520), (-60, 690, 541), (-227, 697, 556), (-340, 696, 566)]  # fender mounting flange of the apron (left)


def boxrail(st, t=2.6, r=9, close=False):
    """hollow member through stations (x, z centre, height, y inner, y outer) in the x-z plane"""
    st = np.array(st, float); P = np.c_[st[:, 0], st[:, 1]]; d = np.gradient(P, axis=0); d /= np.linalg.norm(d, axis=1)[:, None]; n = np.c_[-d[:, 1], d[:, 0]]; n *= np.sign(n[:, 1])[:, None]
    def rg(k, ex): 
        o = []
        for i, (x, z, h, y0, y1) in enumerate(st):
            q = rrect(abs(y1 - y0) - 2 * k, h - 2 * k, max(r - k, 1))[0]; c = P[i] + d[i] * (ex if i == len(st) - 1 else -ex if i == 0 else 0); o.append(np.c_[c[0] + n[i, 0] * q[:, 1], (y0 + y1) / 2 + q[:, 0], c[1] + n[i, 1] * q[:, 1]])
        return S(rings(o))
    return rg(0, 0) - rg(t, 1.)


def strip(line, t):
    """closed outline of a bent sheet from its centre line (2D)"""
    P = np.array(line, float); d = np.gradient(P, axis=0); e = np.diff(P, axis=0); e /= np.linalg.norm(e, axis=1)[:, None]; n = np.c_[-e[:, 1], e[:, 0]]; m = np.vstack([n[:1], (n[1:] + n[:-1]) / (1 + (n[1:] * n[:-1]).sum(1))[:, None], n[-1:]]); return np.vstack([P + m * t / 2, (P - m * t / 2)[::-1]])


def smooth(st, k=5):
    """dense, smooth stations"""
    st = np.array(st, float); return spline_n(st, k)
def spline_n(P, n):
    Q = np.vstack([2 * P[0] - P[1], P, 2 * P[-1] - P[-2]]); o = []
    for i in range(1, len(Q) - 2):
        a, b, c, d = Q[i - 1:i + 3]
        for t in np.linspace(0, 1, n, endpoint=False): o.append(.5 * ((2 * b) + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (3 * b - a - 3 * c + d) * t ** 3))
    o.append(Q[-2]); return np.array(o)


# wheel centre and axis (left) at straight ahead, both locks, full bump and droop: from viewer/src/kin.js
WHF = [((0, 725, 70), (0, 1, 0)), ((0, 722, -70), (-.01, 1, -.02)), ((-33, 716, 0), (-.638, .766, -.077)), ((-32, 711.5, 70), (-.602, .795, -.074)), ((-35, 706, -70), (-.69, .717, -.1)), ((29, 723, 0), (.544, .839, -.02)), ((29, 718, 70), (.522, .853, -.016)), ((28.6, 715.6, -70), (.549, .835, -.04)), ((-16, 727, 40), (-.3, .954, -.02)), ((15, 728, 40), (.282, .959, 0))]


def bay(us):
    """aprons, strut towers and firewall as the skin of one cavity"""
    lo, hi = (-430, -712, -90), (640, 712, 640); h = 4.8; c = Cast(lo, hi, h, pad=5)
    up = [(x, y) for x, y, _ in FLG]; c.ext([(700, 505, 0), (430, 640, 40)] + [(x, y, 40) for x, y in up] + [(-520, 696, 0)] + [(-520, -696, 0)] + [(x, -y, 40) for x, y in up[::-1]] + [(430, -640, 40), (700, -505, 0)], 420, (0, 0, 283), 'z', x='x', r=10)
    c.ext([(700, 446), (-140, 446, 60), (-300, 400, 60), (-520, 380), (-520, -380), (-300, -400, 60), (-140, -466, 60), (700, -466)], 420, (0, 0, -120), 'z', x='x', r=16, k=20)
    n = unit(A(-1, 0, .352)); c.plane(tuple(n), float(n @ A(-195., 0, 560.)), k=26)  # sloping firewall
    for s in (-1, 1):
        for (p, a) in WHF: a = unit(A(*a)); q = A(*p) - a * 104; c.cyl(616, 460, tuple(q * A(1, s, 1)), tuple(a * A(1, s, 1)), sub=True, r=26, k=30)  # wheel house: the tyre at both locks and full travel
        t = L.TOPM * A(1, s, 1); ax_ = unit(t - L.BJ * A(1, s, 1)); p0 = t - ax_ * 420; c.cyl(TW + 104, 396, tuple(p0), tuple(ax_), d2=TW + 2, r=26, sub=True, k=26).cyl(TW, 70, (t[0], t[1], t[2] - 66), r=20, sub=True, k=14)  # cone and flat top
        c.ext([(t[0] - 104, -370), (t[0] - 104, t[2] + 3, 30), (-60, t[2] + 3, 60), (30, t[2] - 2, 60), (t[0] + 104, t[2] - 16, 30), (t[0] + 104, -370)], 230, (0, 831 if s > 0 else -601, 0), '-y', x='x', r=12, sub=True, k=26)
    o = c.copy(); o.D = o.D - 1.7; b = o.mesh(tol=.35) - c.mesh(tol=.35)
    # upper edge follows the fender flange, open to the front and below; behind the headlamp only the side member runs on
    f = np.array(FLG, float); prf = [(x, z + 2) for x, _, z in f]; top = ext([(720, prf[0][1] - 6), *prf, (-600, 572), (-600, 900), (720, 900)], 1600, (0, 800, 0), '-y', x='x'); top = top - [cyl(TW + 18, 80, (L.TOPM[0], s * L.TOPM[1], L.TOPM[2] - 60)) for s in (-1, 1)]; X = [top, box(300, 2000, 1000, (L.RAIL['x1'] - 8 + 150, 0, 200)), box(2000, 2000, 300, (0, 0, -240)), box(330, 1040, 140, (520, 0, -50)), box(1200, 2000, 372, (440, 0, 95)), box(1300, 2000, 260, (380, 0, -130)), box(300, 2000, 500, (400 + 150, 0, 534))]
    X += [box(300, 262, 330, (-400, -8, -103), r=56, a='x', x='y') if False else ext(rrect(262, 330, 58)[0], 300, (-560, -8, -103), 'x', x='y')] + [ext([(-150, 285), (-225, 190), (-280, 95), (-338, 30), (-470, -40), (-470, -110), (-150, -110)], 160, (0, 535 if s > 0 else -375, 0), '-y', x='x') for s in (-1, 1)]  # tunnel; the side members close the lower corners
    for s in (-1, 1):
        t = L.TOPM * A(1, s, 1); X += [cyl(L.TWO, 60, tuple(t - A(0, 0, 30)), 'z', lab='strut tower opening')] + [cyl(11, 60, tuple(t + A(x, s * y, -30)), 'z', lab='strut mount hole') for x, y in ST3] + [box(196, 340, 420, (-14, s * 590, -60)), box(500, 400, 330, (20, s * 720, 60)), box(300, 300, 700, (400 + 150, s * 690, 100))]
    w = lambda y, z, d, lab='': cyl(d, 90, (L.fw(z) - 45, y, z), 'x', lab=lab)
    X += [w(*L.COLUMN, 96, 'steering shaft'), w(L.BRK_Y, 384, 74, 'brake booster')] + [w(L.BRK_Y + a, 384 + q, 9, 'M8 booster stud') for a in (-45, 45) for q in (-38, 38)] + [w(L.CLU_Y, 372, 38, 'clutch master'), w(-70, 296, 28, 'heater'), w(-30, 258, 28, 'heater'), w(-380, 400, 60, 'A/C pipes'), w(60, 470, 36, 'harness'), cyl(86, 110, (-143. - .943 * 34, 449., 528. + .332 * 34), (-.943, 0, .332), lab='wiper motor shaft'), *[cyl(18, 60, tuple((L.BHOLE - np.array([0, 30, 0])) * A(1, s, 1)), 'y' if s > 0 else '-y', lab='brake hose') for s in (1, -1)], *[cyl(22, 60, tuple((L.ABSH - L.ABSN * 30) * A(1, s, 1)), tuple(L.ABSN * A(1, s, 1)), lab='ABS wire') for s in (1, -1)], w(126, 476, 27, 'accelerator cable')]
    return (b - X) & us


def front(us):
    """radiator support of the sedan: upper panel (behind the radiator tank), lower crossmember, side plates, centre stay"""
    Q = np.array(L.PANEL); P = np.array([(x, y, z - 3) for y, x, z in np.vstack([Q[:0:-1] * [-1, 1, 1], Q])]); P = resample_(P, 41); px = lambda y: float(np.interp(abs(y), Q[:, 0], Q[:, 1])); pz = lambda y: float(np.interp(abs(y), Q[:, 0], Q[:, 2]))
    up = sweep(strip([(-43, -16), (-43, -1), (-39, 3), (38, 3), (43, -2), (43, -42)], 2.)[:, ::-1], P, up=(0, 0, 1))
    up = up - [cyl(d, 80, (px(y), y, 340), 'z', lab=n) for y, d, n in ((131, 9, 'M8'), (-131, 9, 'M8'), (300, 9, ''), (-300, 9, ''), (600, 26, 'bump stop'), (-600, 26, 'bump stop'))] - [cyl(6.8, 60, (px(y) + 20, y, pz(y) - 24), 'x', lab='M6') for y in BRKY] - [cyl(8.8, 60, (px(0) + 20, y, 378), 'x', lab='M8 lock') for y in (-34, 34)]
    zb = L.RADZ - 60; zl = -84.; lw = sheet([(548, zl), (548, zb, 8), (606, zb, 8), (606, zl, 8), (549.5, zl)], 940, 2., 8, a='-y', x='x', p=(0, 0, 0)) + sheet([(605, zb - 6), (616, zb - 6, 4), (616, zb + 26)], 940, 2, 4, a='-y', x='x')
    lw = lw - [cyl(24, 30, (L.RADC, s * 296, zb - 15), 'z', lab='radiator pin') for s in (-1, 1)] - [cyl(12.8, 20, (577, L.MMY + s * 42, zl - 12), 'z', lab='M12 mount member') for s in (-1, 1)] - [cyl(26, 20, (577, L.MMY + s * 42, zb - 10), 'z') for s in (-1, 1)]  # lower edge: nothing hangs below this line in the owner's low front photo
    sd = []; xp = L.RAIL['x1']
    for s, yc in ((1, L.RAIL['yl']), (-1, L.RAIL['yr'])):
        q = ext([(s * (abs(yc) - 40), 141), (s * (abs(yc) + 40), 141), (s * (abs(yc) + 40), 288), (s * (abs(yc) - 40), 288)] if s > 0 else [(s * (abs(yc) - 40), 288), (s * (abs(yc) + 40), 288), (s * (abs(yc) + 40), 141), (s * (abs(yc) - 40), 141)], 2., (xp + .5, 0, 0), 'x', x='y'); lg = box(2, 86, 211, (xp + 1.5, s * 428, 45.5)); hole = [cyl(74, 60, (xp - 30, yc, 214), 'x', lab='rail end'), cyl(34, 60, (xp - 30, s * 428, 60), 'x')]
        sd.append((q + lg - hole) + box(34, 2, 205, (xp - 16, s * 386, 42.5)))
    st = sheet([(px(0) + 47, 384), (px(0) + 47, 407, 8), (640, 402, 40), (654, 300, 60), (654, zb - 8, 10), (616, zb - 8)], 26, 2.5, 8, a='-y', x='x', p=(0, 44, 0)) - [cyl(6.8, 40, (600, 44, zb - 25), 'z')]
    return up & us, lw & us, U(sd) & us, st & us


BRKY = (-308., -284., 284., 308.)


def cavity(lo, hi, h, f, t, cut, us, tol=.5):
    c = Cast(lo, hi, h, pad=5); f(c); o = c.copy(); o.D = o.D - t; return (o.mesh(tol=tol) - c.mesh(tol=tol) - cut) & us


def build():
    us = under_skin(4.); GP = {**G}; part('bod.bay', 'Engine bay aprons, strut towers and firewall', bay(us), SB, 'paint_body', **GP); R = L.RAIL
    for s, n, yc in ((1, 'left', R['yl']), (-1, 'right', R['yr'])):
        yi = yc - s * 36; yo = yc + s * 36; zc = (R['z0'] + R['z1']) / 2; H = R['z1'] - R['z0']
        st = [(L.RAIL['x1'], zc, H, yi, yo), (500, zc, H, yi, yo), (380, zc, H, yi, yo), (290, zc, H, s * 456, s * 502), (230, zc, H, s * 450, s * 494), (170, zc, H, s * 446, s * 491), (90, zc, H, s * 442, s * 485), (0, zc, H, s * 440, s * 484), (-90, zc, H, s * 440, s * 485), (-160, zc - 20, H - 6, s * 424, s * 468), (-225, zc - 92, H - 22, s * 418, s * 463), (-280, zc - 174, H - 46, s * 408, s * 470), (-338, -16, 72, 380 * s, 458 * s), (-388, -33, 62, 374 * s, 454 * s), (-452, -74, 56, 362 * s, 446 * s), (-560, -79, 50, 330 * s, 404 * s), (-663, -80, 50, 318 * s, 394 * s)]
        b = boxrail(smooth(st, 4)); xm = L.XM_F * A(1, s, 1); br = S(rings([np.c_[xm[0] + rrect(w, d_, 10)[0][:, 0], xm[1] + rrect(w, d_, 10)[0][:, 1] + s * o, np.full(len(rrect(w, d_, 10)[0]), z)] for w, d_, o, z in ((96, 62, 12, 152), (76, 60, 4, 90), (54, 52, 0, 34), (50, 50, 0, -8))])); bi = S(rings([np.c_[xm[0] + rrect(w, d_, 8)[0][:, 0], xm[1] + rrect(w, d_, 8)[0][:, 1] + s * o, np.full(len(rrect(w, d_, 8)[0]), z)] for w, d_, o, z in ((90, 56, 12, 160), (70, 54, 4, 90), (48, 46, 0, 34), (44, 44, 0, -4))]))
        part(f'bod.member.{n}', f'Front side member, {n}', (b + (br - bi)) - [cyl(14.6, 60, tuple(xm - A(0, 0, 20)), 'z', lab='M14 crossmember'), cyl(14.6, 120, (-338, s * 398, -80), 'z', lab='M14 crossmember rear'), cyl(16, 60, (427, yc, 130), 'z', lab='reference hole B')], SB, 'paint_body', **GP)
        part(f'bod.apronrail.{n}', f'Fender mounting rail, {n}', main_part(sweep(strip([(-24 * s, 0), (3 * s, 0), (3 * s, -22)], 1.8)[:, ::-1], np.array([(x, s * (y + 4), z) for x, y, z in resample_(np.array(FLG + [(-400, 697, 567)], float), 26)]), up=(0, 0, 1)) - [cyl(7, 30, (x, s * (float(np.interp(x, [f[0] for f in FLG][::-1], [f[1] for f in FLG][::-1])) - 5), float(np.interp(x, [f[0] for f in FLG][::-1], [f[2] for f in FLG][::-1])) - 15), 'z', lab='M6 fender') for x in L.FENX] - cyl(9, 30, (-366, s * 680, 552), 'z', lab='M8') & us, .5), SB, 'paint_body', **GP)
    part('bod.grommet', 'Wiring grommet in the firewall', rev([(0, 0), (24, 0, 3), (24, 4), (17.6, 5), (17.6, 9), (22, 11), (12, 24), (0, 24)], (L.fw(470) + 5, 60, 470), tuple(unit(A(-1, 0, .352)))), SB, 'rubber', **GP)
    u_, l_, s_, st = front(us); part('bod.radsup_u', 'Radiator support, upper', u_, SB, 'paint_body', **GP); part('bod.radsup_l', 'Radiator support, lower crossmember', l_, SB, 'paint_under', **GP); part('bod.radsup_s', 'Radiator support, side plates', s_, SB, 'paint_body', **GP); part('bod.lockstay', 'Hood lock centre stay', st, SB, 'paint_black', **GP)
    part('bod.pumpcover', 'Fuel pump access cover (under the rear seat)', rev([(0, 0), (86, 0), (86, 1.4), (72, 1.4), (66, 26, 6), (0, 26), (0, 24.6), (64, 24.6, 5), (70, 0)][:1] + [(86, 0), (86, 1.4), (70, 1.4), (64, 27, 6), (0, 27)][0:]).at(-2010, 120, 91.8) - rev([(0, -1), (68, -1), (62.4, 25.6, 5), (0, 25.6)]).at(-2010, 120, 91.8), SF, 'steel_zinc', **GP)
    # cowl tray under the grille
    K = skin(); cw = K.L['cowl']; cw = cw if abs(cw[0][1]) < 5 else cw[::-1]; ys = np.linspace(0, 640, 15); xr = np.interp(ys, cw[:, 1], cw[:, 0]); zr = np.interp(ys, cw[:, 1], cw[:, 2]); P = np.c_[xr, ys, zr - 34]; P = np.vstack([P[:0:-1] * [1, -1, 1], P]); part('bod.cowl', 'Cowl top (wiper tray)', (sweep(strip([(27, 0), (20, 5), (11, 1), (7, -52), (-152, -64), (-170, 6)], 1.6)[:, ::-1], P, up=(0, 0, 1)) & us) - cyl(86, 110, (-143. - .943 * 34, 449., 528. + .332 * 34), (-.943, 0, .332)), SB, 'paint_body', **GP)
    # upper panel of the firewall: closes the gap to the cowl tray and carries the wiper motor
    z0, z1, yd = 546., 601., np.linspace(-640, 640, 65); xw = np.interp(abs(yd), ys, xr) + 10.4; fw = L.fw
    R_ = [np.c_[[fw(z0) + .06, fw(z0) + 1.66, fw(z1) + 1.66, min(xe, fw(z1) - 3), min(xe, fw(z1) - 3), fw(z1) + .06], np.full(6, y), [z0, z0, z1 + 1.6, z1 + 1.6, z1, z1]] for y, xe in zip(yd, xw)]
    dt = S(rings(R_)); dt = dt if dt.m.volume() > 0 else S(rings(R_[::-1])); part('bod.dashtop', 'Firewall, upper panel', (dt - cyl(86, 110, (-143. - .943 * 34, 449., 528. + .332 * 34), (-.943, 0, .332))) & us, SB, 'paint_body', **GP)
    # cabin floor: pan z -57, tunnel, rear seat step over the tank
    def fl(c):
        c.box(1350, 1290, 420, (-1055, 0, 153), 40); c.box(900, 1290, 340, (-2060, 0, 262), 46, k=70); c.box(1640, 262, 300, (-1040, -8, -88), 60, sub=True, k=40).pipe([(-1480, -60, -44), (-1610, -92, -44), (-1760, -188, -46), (-2120, -212, -44)], 108, Rb=90, k=30, sub=True); n = unit(A(-1, 0, .352)); c.plane(tuple(-n), float(-n @ A(-195. - 3.4, 0, 560.)), k=20)
    part('bod.floor', 'Cabin floor, tunnel and rear seat step', cavity((-2520, -668, -110), (-330, 668, 150), 7.0, fl, 1.6, [box(3000, 2000, 700, (-1300, 0, 146 + 350)), cyl(150, 80, (-2010, 120, 60), 'z', lab='fuel pump access'), box(400, 2000, 600, (-2560, 0, 100)), cyl(120, 60, (-760, 60, 32), 'z', lab='gear lever')] + [cyl(736, 200, (-2605, s * 616, 8), 'y' if s > 0 else '-y') for s in (-1, 1)], us), SF, 'paint_under', **GP)
    # sills: closed box behind the outer rocker panel
    for s, n in ((1, 'left'), (-1, 'right')):
        q = prof([(646, -44, 4), (646, 36, 6), (700, 44, 6), (752, 18, 6), (764, -12, 8), (742, -30, 8), (703.4, -36, 3), (703.4, -52), (700, -52), (700, -44, 3)])[0]; q = q * A(s, 1); rg = lambda k, e: S(rings([np.c_[np.full(len(q), x), (inset(q if area2(q) > 0 else q[::-1], k) if k else (q if area2(q) > 0 else q[::-1]))] for x in (-470 + e, -1300, -2150 - e)]))
        part(f'bod.sill.{n}', f'Side sill, {n}', (rg(0, 0) - S(rings([np.c_[np.full(len(q2 := prof([(s * 648.4, -41, 4), (s * 648.4, 33, 5), (s * 700, 41, 5), (s * 749.4, 16.6, 5), (s * 760.6, -11.6, 6), (s * 741, -27.8, 6), (s * 703, -33.6, 3), (s * 698, -41, 3)])[0]), x), q2] for x in (-469, -1300, -2151)]))) & us, SF, 'paint_under', **GP)
        fr = [(x, L.RRAIL(x) + 20.4, 48, s * (L.RRY(x) - 36), s * (L.RRY(x) + 36)) for x in np.linspace(-690, -2150, 13)]
        part(f'bod.floorrail.{n}', f'Floor rail, {n}', boxrail(smooth(fr, 3), 1.8, 7), SF, 'paint_under', **GP)
        nr = lambda x: 15 * max(0, 1 - max(0, abs(x + 2615) - 70) / 90); rr = [(x, L.RRAIL(x) + 35, 70, s * (L.RRY(x) - 33), s * (L.RRY(x) + 33 - nr(x))) for x in np.linspace(-2160, -3432, 22)]
        part(f'bod.rearmember.{n}', f'Rear side member, {n}', (boxrail(smooth(rr, 3), 2.2, 8) & us) - [cyl(12.6, 60, (x, s * y, L.RRAIL(x) - 20), 'z', lab='M12 crossmember') for x, y in ((L.XR + 58, 476), (L.XR - 98, 477))], SR_, 'paint_under', **GP)
    K = skin(); ar = K.L['arch_r']; ar = ar if ar[0][0] > ar[-1][0] else ar[::-1]; from shapely.geometry import Polygon; AR = np.asarray(Polygon(np.vstack([ar[:, [0, 2]], [(ar[-1][0], -140), (ar[0][0], -140)]])).buffer(-1.2).exterior.coords)[:-1]
    # boot floor, spare wheel well (offset to the left), rear wheel houses and strut towers
    def rf(c):
        c.box(1130, 1900, 760, (-2895, 0, 178 + 380), 44); c.cyl(600, 190, (-3078, 146, 22), 'z', r=40, k=22)
        for s in (-1, 1): c.cyl(724, 420, (-2605, s * 552, 6), 'y' if s > 0 else '-y', r=30, sub=True, k=26); c.cyl(620, 300, (-2605, s * 618, 72), 'y' if s > 0 else '-y', r=24, sub=True, k=26); c.ext(AR, 250, (0, 930 if s > 0 else -680, 0), '-y', x='x', r=8, k=30, sub=True); t = L.R_TOP * A(1, s, 1); c.cyl(236, 470, tuple(t - A(0, -s * 10, 462)), 'z', d2=190, r=26, sub=True, k=30)
    rc = [box(2400, 2400, 700, (-3000, 0, 690 + 350)), box(300, 2000, 700, (-3560, 0, 372 + 350)), box(200, 2400, 900, (-2290, 0, 520))] + [cyl(92, 60, tuple(L.R_TOP * A(1, s, 1) - A(0, 0, 30)), 'z', lab='rear strut opening') for s in (-1, 1)] + [cyl(11, 60, tuple(L.R_TOP * A(1, s, 1) + A(x, s * y, -30)), 'z', lab='strut mount hole') for s in (-1, 1) for x, y in RT3] + [box(330, 330, 420, (-2622, s * 690, 60)) for s in (-1, 1)] + [cyl(26, 40, (-3078, 146, 0), 'z', lab='drain'), ext(slot(170, 104, 0, 0, 0)[0], 90, (-2992, 672, 140), 'z', x='x'), box(150, 90, 200, (-2880, 720, 300), r=20)]
    part('bod.rear', 'Boot floor, spare wheel well, wheel houses and rear panel', cavity((-3560, -900, -30), (-2310, 900, 700), 7.4, rf, 1.6, rc, us), SR_, 'paint_under', **GP)
    part('bod.seatback', 'Rear seat back panel', (sheet([(-2390, 176), (-2420, 420, 60), (-2500, 679)], 1190, 1.4, 60, a='-y', x='x') - [ext(slot(330, 120)[0], 200, (-2320, y, 420), '-x', x='y') for y in (-300, 300)]) & us, SR_, 'paint_under', **GP)
    part('bod.shelf', 'Rear parcel shelf', (box(500, 1130, 1.6, (-2742, 0, 680), r=30) - [ext(slot(220, 140, y=0)[0], 40, (-2700, y, 660), 'z', x='y') for y in (-330, 330)] - [box(130, 24, 20, (-2950, y, 680), r=5) for y in (-512, 512)]) & us, SR_, 'paint_under', **GP)


def resample_(P, n): d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]; u = np.linspace(0, d[-1], n); return np.stack([np.interp(u, d, P[:, i]) for i in range(P.shape[1])], 1)


if __name__ == '__main__':
    import time, sys; t = time.time(); build(); print(len(REG.parts), len(REG.bolts), round(time.time() - t, 1))
    if len(sys.argv) > 1: import preview; T_, C_, I_ = preview.gather(REG.parts, REG.bolts); preview.render(T_, C_, I_, eval(sys.argv[2]), size=eval(sys.argv[3]) if len(sys.argv) > 3 else (900, 560), out=sys.argv[1], cols=2, ao=6)
