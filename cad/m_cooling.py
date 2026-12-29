"""Radiator, fans, hoses, reservoir, A/C condenser and lines, air cleaner and intake hose.  Vehicle frame."""
from core import *
import layout as L
from m_manifold import CHX
SR, SH, SA, SC = 'Cooling/Radiator and fans', 'Cooling/Hoses and reservoir', 'Intake/Air cleaner', 'Air conditioning/Condenser and lines'
SPY = {1: 322, -1: 268}  # splash shield centre lines
XR_, ZB, W_, H_ = L.RADC, -66., 670., 349.  # core plane, bottom of the core


def hx(x, w, h, t, z0, pt, pf, vert=True):
    """tube and fin core as two light bodies: tubes and fins"""
    n = int(w / pt) if vert else int(h / pt); tb = [box(t, 2.0, h, (x, -w / 2 + pt * (i + .5), z0 + h / 2)) if vert else box(t, w, 2.0, (x, 0, z0 + pt * (i + .5))) for i in range(n)]
    m = int(h / pf) if vert else int(w / pf); fn = [box(t * .92, w, .25, (x, 0, z0 + pf * (i + .5))) if vert else box(t * .92, .25, h, (x, -w / 2 + pf * (i + .5), z0 + h / 2)) for i in range(m)]
    a, b = U(tb), U(fn); a.f, b.f = [], []; a.t = b.t = None; return a, b


def fan(y, z, D, x, nb, name, id, wd, sys, mot):
    """fan with shroud and motor on the engine side of the radiator"""
    r = D / 2; hh = 336.; s = Cast((x - 62, y - wd / 2 - 6, z - hh / 2 - 8), (x + 12, y + wd / 2 + 6, z + hh / 2 + 8), 2.0); s.box(26, wd, hh, (x - 4, y, z), 6).cyl(D + 26, 46, (x + 4, y, z), '-x', r=3, k=16); i = s.copy(); i.D = i.D + 2.4
    b = s.mesh(tol=.14) - i.mesh(tol=.14) - [box(12, 900, 900, (x + 9 + 0, y, z)), cyl(D + 10, 160, (x + 60, y, z), '-x', lab='fan opening')]
    arms = U([box(8, 14, r + 12, (0, 0, (r + 12) / 2)).rot('x', a).at(x - 38, y, z) for a in (20, 140, 260)]) - cyl(70, 60, (x - 10, y, z), '-x') + tub(96, 70, 10, (x - 34, y, z), '-x'); part(id + '.shroud', name + ' shroud', b + arms, sys, 'plastic_black', mot='body', src='M/P', pg=[97, 101] if 'cond' not in id else [921])
    secs = []; bl = []
    for k in range(nb):
        R0 = []
        for q in np.linspace(38, r, 6):
            f = (q - 38) / (r - 38); c = 46 + 40 * f; tw = math.radians(52 - 26 * f); sw = .5 * f * f; u = np.linspace(-.5, .5, 7); top = [(a * c, 5 * (1 - (2 * a) ** 2) + 1.2) for a in u]; bot = [(a * c, 5 * (1 - (2 * a) ** 2) - 1.2) for a in u[::-1]]
            ring_ = []
            for a, h in top + bot: t, xx = a * math.cos(tw) - h * math.sin(tw), a * math.sin(tw) + h * math.cos(tw); an = t / q + sw; ring_.append((xx, q * math.sin(an), q * math.cos(an)))
            R0.append(np.array(ring_))
        bl.append(S(rings(R0)).rot('x', 360 / nb * k))
    fnb = U(bl + [cyl(82, 34, (-17, 0, 0), 'x', c=4)]) - cyl(8, 80, (-40, 0, 0), 'x'); part(id + '.fan', name + ' blade', fnb, sys, 'plastic_grey', at=T(x - 14, y, z), mot=mot, src='E', pg=[101]); part(id + '.motor', name + ' motor', [(cyl(68, 62, (x - 38, y, z), '-x', c=4), 'steel_zinc'), (cyl(8, 60, (x - 38, y, z), 'x'), 'steel')], sys, mot='body', src='E', pg=[101]); bolt('NH6', (x + 6, y, z), '-x', (4.3, 5.1), sys, mot, n=name + ' nut', pg=101)
    bolt('SC5x12', [(x - 45, y + 41 * sind(a), z + 41 * cosd(a)) for a in (80, 200, 320)], 'x', (1.8, 2.1), sys, 'body', n=name + ' motor screw', pg=101); bolt('FB6x16', [(x - 18, y + s * (wd / 2 - 22), z + hh / 2 - 4) for s in (-1, 1)], 'x', (7.9, 10.7), sys, 'body', n=name + ' shroud bolt', pg=97)


def hose(id, name, pts, D, d, sys, clamps=True, mot='body', **k):
    P = spline(pts, 10); b = [(pipe(pts, D, d, sp=True), 'rubber')]
    if clamps:
        c = []
        for a, q in ((P[1], P[3]), (P[-2], P[-4])): u = unit(q - a); c.append(tub(D + 2.6, D - .2, 9, tuple(a + u * 8), tuple(u)) + box(9, 12, 7, tuple(a + u * 12 + A(0, 0, D / 2 + 3)), a=tuple(u)))
        b.append((U(c), 'steel_zinc'))
    part(id, name, b, sys, mot=mot, **k)


def build():
    P = dict(mot='body', pg=[97], src='C/M'); a, b = hx(XR_, W_, H_, 20, ZB, 10.4, 2.9); part('cool.radiator', 'Radiator core', [(a, 'alu_mach'), (b, 'alu_fin')], SR, note='Core 670 x 349 x 22 mm (NRF 52017 for BA 1.8 16V manual).', **P)
    zt = ZB + H_; t = Cast((XR_ - 40, -352, zt - 14), (XR_ + 34, 352, zt + 66), 1.6); t.box(42, 688, 52, (XR_, 0, zt + 22), 12); t.box(46, 690, 9, (XR_, 0, zt + 5), 3)
    for y in np.arange(-310, 320, 38): t.box(50, 5, 50, (XR_, y, zt + 24), 2, k=2)
    t.cyl(33, 48, (XR_ - 6, 262, zt + 26), '-x', r=2, k=8).cyl(52, 30, (XR_, -252, zt + 34), 'z', r=2, k=6).cyl(12, 26, (XR_ - 10, -290, zt + 44), '-x', r=1, k=3)
    ut = t.mesh(tol=.12) - [box(38, 676, 44, (XR_, 0, zt + 18)), cyl(27, 80, (XR_ + 4, 262, zt + 26), '-x', lab='upper hose 33'), cyl(34, 60, (XR_, -252, zt + 30), 'z', lab='filler neck'), cyl(6, 60, (XR_, -290, zt + 44), '-x')]; part('cool.tank_u', 'Radiator upper tank', ut, SR, 'plastic_black', **P)
    l = Cast((XR_ - 70, -352, ZB - 58), (XR_ + 34, 352, ZB + 14), 1.6); l.box(46, 688, 46, (XR_, 0, ZB - 20), 12); l.box(46, 690, 9, (XR_, 0, ZB - 5), 3)
    for y in np.arange(-310, 320, 38): l.box(50, 5, 44, (XR_, y, ZB - 21), 2, k=2)
    l.cyl(33, 56, (XR_ - 6, -268, ZB - 20), '-x', r=2, k=8); 
    for y in (-290, 290): l.cyl(20, 16, (XR_, y, ZB - 40), '-z', r=3, k=4)
    part('cool.tank_l', 'Radiator lower tank', l.mesh(tol=.12) - [box(38, 676, 42, (XR_, 0, ZB - 18)), cyl(27, 90, (XR_ + 4, -268, ZB - 20), '-x', lab='lower hose 33')], SR, 'plastic_black', **P); part('cool.sides', 'Radiator side frames and seams', U([box(24, 3, H_, (XR_, s * (W_ / 2 + 4), ZB + H_ / 2)) for s in (-1, 1)]), SR, 'alu_mach', **P); part('cool.drain', 'Radiator drain cock', cyl(16, 20, (XR_ - 24, 250, ZB - 24), '-x') + box(8, 26, 5, (XR_ - 46, 250, ZB - 24)), SR, 'plastic_white', **P)
    part('cool.cap', 'Radiator cap', [(cyl(56, 9, (XR_, -252, zt + 66), c=2) + U([box(12, 16, 9, (XR_ + 27 * cosd(q), -252 + 27 * sind(q), zt + 70.5), a='z') for q in (0, 180)]), 'steel_zinc'), (cyl(33, 26, (XR_, -252, zt + 41)), 'rubber')], SR, note='Never open while the engine is hot.', **P)
    for s in (-1, 1): part(f'cool.bracket.{"l" if s > 0 else "r"}', 'Radiator upper bracket', sheet([(XR_ - 20, zt + 56), (XR_ + 24, zt + 56), (XR_ + 52, zt + 72)], 60, 3, 5, a='-y', x='x', p=(0, s * 316, 0)) + cyl(26, 14, (XR_, s * 316, zt + 44)), SR, 'steel_zinc', **P); bolt('FB6x16', [(XR_ + 46, s * 316 + q, zt + 71) for q in (-18, 18)], '-z', (7.9, 10.7), SR, 'body', n='Radiator bracket bolt', pg=97)
    fan(176, ZB + H_ / 2 + 4, 300, XR_ - 19, 5, 'Cooling fan', 'cool.fan1', 330, SR, 'fan'); fan(-166, ZB + H_ / 2 + 4, 280, XR_ - 19, 6, 'Condenser fan', 'cool.fan2', 320, 'Air conditioning/Condenser and lines', 'fan2')
    # hoses
    th = A(*L.e2v(52 + 50, 199 + 51, 207.7 + 62 + 25)); hose('cool.hose_u', 'Upper radiator hose', [tuple(th), tuple(th + A(24, 6, 10)), tuple(th + A(56, 24, -18)), (th[0] + 108, th[1] + 56, zt + 52), (XR_ - 96, 236, zt + 28), (XR_ - 40, 262, zt + 26)], 41, 33, SH, mot='body', src='P', pg=[97])
    wi = A(*L.e2v(152, -209, 127.4)); hose('cool.hose_l', 'Lower radiator hose', [tuple(wi), tuple(wi + A(30, -1, 1)), (390, -346, 200), (428, -372, 100), (424, -372, -30), (404, -318, ZB - 16), (XR_ - 90, -272, ZB - 20), (XR_ - 50, -268, ZB - 20)], 41, 33, SH, mot='body', src='P/E', pg=[97])
    r = Cast((392, 556, 100), (486, 660, 300), 1.8); r.box(74, 84, 170, (438, 606, 196), 12).cyl(44, 26, (438, 606, 276), r=2, k=5).box(80, 90, 6, (438, 606, 200), 2, k=2); rs = r.shell(2.2, tol=.14); part('cool.reservoir', 'Coolant reservoir', [(rs, 'plastic_clear'), (cyl(48, 14, (438, 606, 300), c=2) - [cyl(6, 30, (438 + 26 * cosd(q), 606 + 26 * sind(q), 296)) for q in range(0, 360, 30)], 'plastic_black')], SH, mot='body', src='P', pg=[96]); hose('cool.hose_r', 'Reservoir hose', [(XR_ - 34, -290, zt + 44), (XR_ - 58, -230, zt + 74), (XR_ - 60, 200, zt + 76), (XR_ - 40, 520, 322), (438, 596, 316)], 11, 6, SH, clamps=False, src='E', pg=[97])
    hx0 = A(*L.e2v(-20, 200, 247.7)); hose('cool.heater1', 'Heater hose, supply', [tuple(hx0), tuple(hx0 + A(-4, 40, 6)), (40, 128, 350), (-150, 116, 330), (-270, -60, 300), (L.FW + 6, -70, 296)], 24, 16, SH, src='E', pg=[902]); hose('cool.heater2', 'Heater hose, return', [tuple(L.e2v(96, 226, 215)), tuple(L.e2v(70, 262, 226)), (60, 160, 330), (-140, 146, 306), (-262, -20, 262), (L.FW + 6, -30, 258)], 24, 16, SH, src='E', pg=[902])
    # ---- A/C
    xc = XR_ + 42; a, b = hx(xc, 610, 322, 18, ZB + 6, 9.6, 3.0, vert=False); C = dict(mot='body', pg=[911, 912, 913, 914], src='M/P', note='Only if the car has air conditioning.'); part('ac.condenser', 'A/C condenser', [(a, 'alu_mach'), (b, 'alu_fin'), (U([cyl(22, 338, (xc, s * 316, ZB - 2), 'z', c=2) for s in (-1, 1)] + [box(20, 632, 2.5, (xc, 0, z)) for z in (ZB + 3, ZB + 331)] + [box(4, 30, 40, (xc - 6, s * 300, ZB + 350)) for s in (-1, 1)]), 'alu_cast')], SC, **C); bolt('FB6x16', [(xc - 9, s * 300, ZB + 358) for s in (-1, 1)], 'x', (7.9, 10.7), SC, 'body', n='Condenser bolt', pg=912)
    rd = A(570, 452, -40); part('ac.receiver', 'Receiver / drier', [(cyl(62, 190, tuple(rd), c=6), 'paint_black'), (cyl(62, 16, tuple(rd + A(0, 0, 190)), c=2) + cyl(20, 26, tuple(rd + A(16, -10, 200))), 'alu_cast'), (tub(68, 62.4, 26, tuple(rd + A(0, 0, 100))) + box(40, 6, 60, tuple(rd + A(0, -34, 113))), 'steel_zinc')], SC, **C); bolt('N6', [(570 + s * 12, 421.5, 73) for s in (-1, 1)], '-y', (7.9, 10.7), SC, 'body', n='Receiver/drier nut', pg=913)
    cp = A(*L.e2v(184, -152, 104)); part('ac.pipe_lo', 'Low pressure pipe (compressor to firewall)', [(pipe([tuple(cp), tuple(cp + A(6, 6, 50)), (392, -292, 262), (384, -400, 372), (300, -444, 440), (120, -448, 474), (-60, -430, 480), (-200, -410, 446), (L.FW + 6, -380, 384)], 26, 14, sp=True), 'rubber')], SC, **C); part('ac.pipe_hi', 'High pressure hose (compressor to condenser)', pipe([tuple(cp + A(10, 34, -2)), tuple(cp + A(24, 40, 30)), (396, -196, 190), (420, -346, 230), (474, -372, 250), (xc, -350, ZB + 304), (xc, -318, ZB + 300)], 16, 9, sp=True), SC, 'rubber', **C); part('ac.pipe_liq', 'Liquid pipes (condenser, drier, evaporator)', pipe([(xc, 318, ZB + 30), (xc, 350, ZB + 30), (560, 400, ZB + 90), (574, 436, 100), (580, 446, 160)], 9, 6.5, sp=True) + pipe([(588, 446, 160), (580, 470, 250), (500, 560, 380), (380, 620, 420), (60, 640, 500), (-180, 560, 526), (-266, 392, 530), (L.FW + 26, 190, 490), (L.FW + 24, -340, 440), (L.FW + 6, -360, 400)], 9, 6.5, sp=True), SC, 'alu_mach', **C)
    # ---- air cleaner (left front), battery sits behind it
    c0 = A(392, 446, 236); N = dict(mot='body', pg=[239], src='M/P'); lo = Cast((280, 330, 130), (504, 566, 276), 2.0); lo.ext([(-104, -96, 26), (104, -96, 26), (104, 96, 26), (-104, 96, 26)], 104, tuple(c0 - A(0, 0, 90)), 'z', x='x', r=8, draft=-5)
    for y in np.arange(-78, 90, 26): lo.box(214, 4, 84, tuple(c0 + A(0, y, -42)), 1, k=2)
    lb = lo.shell(2.4, tol=.16).cut('z', c0[2]) - cyl(66, 80, tuple(c0 + A(60, 40, -130)), 'z', lab='fresh air inlet'); rim = ext([rrect(228, 212, 28), rrect(213, 197, 23)], 7, tuple(c0 - A(0, 0, 7)), 'z', x='x'); part('int.airbox', 'Air cleaner case', lb + rim, SA, 'plastic_black', **N)
    hi = Cast((276, 316, 230), (508, 566, 384), 2.0); hi.ext([(-104, -96, 26), (104, -96, 26), (104, 96, 26), (-104, 96, 26)], 96, tuple(c0), 'z', x='x', r=16, draft=9)
    for y in np.arange(-60, 70, 20): hi.box(150, 5, 4, tuple(c0 + A(16, y, 97)), 1.5, k=2)
    hi.cyl(84, 56, tuple(c0 + A(-58, -60, 52)), '-y', r=3, k=8); part('int.airlid', 'Air cleaner cover', hi.shell(2.4, tol=.16).cut('-z', -c0[2] - 2.7).cut('-y', -(c0[1] - 112)) + ext([rrect(228, 212, 28), rrect(213, 197, 23)], 7, tuple(c0 + A(0, 0, .2)), 'z', x='x'), SA, 'plastic_black', **N)
    part('int.filter', 'Air filter element', [(U([box(196, 2.2, 34, tuple(c0 + A(0, -86 + i * 7.2, -4))) for i in range(25)]) + box(196, 182, 1.6, tuple(c0 + A(0, 0, -20))), 'paper'), (ext([rrect(211, 195, 22), rrect(190, 176, 16)], 12, tuple(c0 - A(0, 0, 6)), 'z', x='x'), 'rubber_grey')], SA, **N)
    m0 = c0 + A(-58, -112, 52); part('int.maf', 'Mass air flow sensor', [(tub(78, 68, 84, tuple(m0), '-y', lab='bore 68') + tub(92, 78, 7, tuple(m0), '-y') + tub(82, 74, 8, tuple(m0 - A(0, 76, 0)), '-y'), 'alu_cast'), (box(64, 52, 30, tuple(m0 + A(0, -42, 48)), 5) + box(26, 30, 18, tuple(m0 + A(0, -74, 50)), 3), 'plastic_black')], SA, **N); bolt('FB6x16', [tuple(m0 + A(43 * cosd(q), -7, 43 * sind(q))) for q in (45, 135, 225, 315)], 'y', (7.9, 10.7), SA, 'body', n='Air flow sensor bolt', pg=239)
    tb = A(*L.e2v(CHX, 237.8, 360)); h1 = m0 - A(0, 80, 0); mid = A(150, 200, 404); pts = [tuple(h1), tuple(h1 - A(6, 26, -4)), (246, 210, 334), tuple(mid), (52, 214, 440), (tb[0] + 14, tb[1] + 64, tb[2] + 6), tuple(tb + A(0, 34, 0)), tuple(tb)]
    Pd = spline(pts, 14); ss = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Pd, axis=0), axis=1))]; tt = np.linspace(0, ss[-1], 170); Pq = np.array([np.interp(tt, ss, Pd[:, k]) for k in range(3)]).T; f = tt / ss[-1]; bel = np.where((f > .1) & (f < .5), np.sin(tt * 2 * pi / 12.5) * .055, 0) + 1
    ot = sweep(circ(80, n=36), Pq, scale=bel); inn = sweep(circ(73, n=36), Pq, scale=bel); Pq2 = Pq.copy(); Pq2[0] += A(0, 1, 0); Pq2[-1] -= A(0, 1, 0); inn = sweep(circ(73, n=36), Pq2, scale=bel); part('int.hose', 'Air intake hose', [(ot - inn, 'rubber'), (tub(84.6, 79.6, 10, tuple(tb + A(0, 6, 0)), 'y') + tub(84.6, 79.6, 10, tuple(h1 - A(0, 14, 0)), 'y'), 'steel_zinc')], SA, **N)
    part('int.resonance', 'Resonance chamber', Cast((60, 120, 296), (200, 260, 400), 2.0).box(96, 84, 52, (128, 192, 332), 14).cap((132, 194, 336), (142, 200, 368), 34, 34, k=8).shell(2.2, tol=.14), SA, 'plastic_black', **N)
    part('int.duct', 'Fresh-air duct and resonator', [(pipe([tuple(c0 + A(60, 40, -84)), tuple(c0 + A(60, 42, -140)), (470, 540, 20), (490, 600, -30)], 62, 57, sp=True), 'plastic_black'), (Cast((420, 566, -170), (590, 720, 40), 2.2).box(110, 96, 170, (510, 640, -70), 16).shell(2.2, tol=.16), 'plastic_black')], SA, **N); bolt('FB6x20', [(470, 560, 60), (560, 640, 20)], '-z', (7.9, 10.7), SA, 'body', n='Fresh-air duct bolt', pg=239)
    for s, n in ((1, 'left'), (-1, 'right')): part(f'bod.splash.{n}', f'Engine splash shield, {n}', sheet([(-290, -176), (180, -176, 60), (360, -168, 40), (430, -120)], 210, 1.6, 20, a='-y', x='x', p=(0, s * SPY[s], 0)) - [cyl(34, 60, (100, s * SPY[s], -200), 'z')], 'Body/Engine bay', 'steel_zinc', mot='body', src='M/E', pg=[62, 77, 239]); bolt('FB6x16', [(x, s * y, -178) for x in (-240, 120) for y in (SPY[s] - 78, SPY[s] + 78)], 'z', (7.9, 10.7), 'Body/Engine bay', 'body', n='Splash shield bolt', pg=524)


if __name__ == '__main__':
    import time; t = time.time(); build(); print(len(REG.parts), len(REG.bolts), round(time.time() - t, 1))
