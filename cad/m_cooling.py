"""Radiator, fans, hoses, reservoir, A/C condenser and lines, air cleaner and intake hose of the sedan.  Vehicle frame."""
from core import *
import layout as L
from m_manifold import CHX
SR, SH, SA, SC = 'Cooling/Radiator and fans', 'Cooling/Hoses and reservoir', 'Intake/Air cleaner', 'Air conditioning/Condenser and lines'
SPY = {1: 322, -1: 268}  # splash shield centre lines
XR_, ZB, W_, H_ = L.RADC, L.RADZ, L.RCORE[0], L.RCORE[1]  # core plane, bottom of the core
FY, PINY = 154., 296.  # filler neck (sedan photo), mounting pins


def hx(x, w, h, t, z0, pt, pf, vert=True):
    """tube and fin core as two light bodies: tubes and fins"""
    n = int(w / pt) if vert else int(h / pt); tb = [box(t, 2.0, h, (x, -w / 2 + pt * (i + .5), z0 + h / 2)) if vert else box(t, w, 2.0, (x, 0, z0 + pt * (i + .5))) for i in range(n)]
    m = int(h / pf) if vert else int(w / pf); fn = [box(t * .92, w, .25, (x, 0, z0 + pf * (i + .5))) if vert else box(t * .92, .25, h, (x, -w / 2 + pf * (i + .5), z0 + h / 2)) for i in range(m)]
    a, b = U(tb), U(fn); a.f, b.f = [], []; a.t = b.t = None; return a, b


def fan(y, z, D, x, nb, name, id, wd, sys, mot):
    """fan with shroud and motor on the engine side of the radiator"""
    r = D / 2; hh = 336.; s = Cast((x - 62, y - wd / 2 - 6, z - hh / 2 - 8), (x + 12, y + wd / 2 + 6, z + hh / 2 + 8), 2.0); s.box(26, wd, hh, (x - 4, y, z), 6).cyl(D + 26, 46, (x + 4, y, z), '-x', r=3, k=16); i = s.copy(); i.D = i.D + 2.4
    b = s.mesh(tol=.14) - i.mesh(tol=.14) - [box(12, 900, 900, (x + 9 + 0, y, z)), cyl(D + 10, 160, (x + 60, y, z), '-x', lab='fan opening')]
    arms = U([box(8, 14, r + 12, (0, 0, (r + 12) / 2)).rot('x', a).at(x - 38, y, z) for a in (20, 140, 260)]) - cyl(70, 60, (x - 10, y, z), '-x') + tub(96, 70, 10, (x - 34, y, z), '-x'); b = b - box(130, 92, 76, (x - 30, y + wd / 2 - 24, z + hh / 2 - 14)) if id == 'cool.fan1' else b; part(id + '.shroud', name + ' shroud', b + arms, sys, 'plastic_black', mot='body', src='M/P', pg=[97, 101] if 'cond' not in id else [921])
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
    bolt('SC5x12', [(x - 45, y + 41 * sind(a), z + 41 * cosd(a)) for a in (80, 200, 320)], 'x', (1.8, 2.1), sys, 'body', n=name + ' motor screw', pg=101); part(id + '.ears', name + ' shroud ears on the radiator', U([box(30, 18, 18, (x - .5, y + s * (wd / 2 - 22), z + hh / 2 - 4), r=3) - cyl(5, 30, (x - 20, y + s * (wd / 2 - 22), z + hh / 2 - 4), 'x') for s in (-1, 1)]), sys, 'plastic_black', mot='body', src='E'); bolt('FB6x16', [(x - 18, y + s * (wd / 2 - 22), z + hh / 2 - 4) for s in (-1, 1)], 'x', (7.9, 10.7), sys, 'body', n=name + ' shroud bolt', pg=97)


def hose(id, name, pts, D, d, sys, clamps=True, mot='body', ab=(2, 2), **k):
    pts = route(id, pts, D, *ab); P = spline(pts, 10); b = [(pipe(pts, D, d, sp=True), 'rubber')]
    if clamps:
        c = []
        for a, q in ((P[1], P[3]), (P[-2], P[-4])): u = unit(q - a); c.append(tub(D + 2.6, D - .2, 9, tuple(a + u * 8), tuple(u)) + box(9, 12, 7, tuple(a + u * 12 + A(0, 0, D / 2 + 3)), a=tuple(u)))
        b.append((U(c), 'steel_zinc'))
    part(id, name, b, sys, mot=mot, **k)


def build():
    P = dict(mot='body', pg=[97], src='C/M'); a, b = hx(XR_, W_, H_, 20, ZB, 10.4, 2.9); fw = L.fw; EX, YE = A(*L.e2d(1, 0, 0)), A(0, 1, 0)
    part('cool.radiator', 'Radiator core', [(a, 'alu_mach'), (b, 'alu_fin')], SR, note='Downflow radiator as drawn in the manual, core 670 x 344 mm (catalogue: BA 1.8 16V; the 670 x 348 mm radiator NRF 52017 is listed for the 323 F).', **P)
    zt = ZB + H_; t = Cast((XR_ - 62, -352, zt - 14), (XR_ + 34, 352, zt + 66), 1.6); t.box(42, 688, 42, (XR_, 0, zt + 19), 12); t.box(46, 690, 9, (XR_, 0, zt + 5), 3); sd = A(-.8, 0, -.6); sp = A(XR_ - 8, 292, zt + 22)
    for y in np.arange(-310, 320, 38): t.box(50, 5, 40, (XR_, y, zt + 20), 2, k=2)
    t.cyl(33, 44, tuple(sp), tuple(sd), r=2, k=8).cyl(50, 24, (XR_ - 6, FY, zt + 28), 'z', r=2, k=6).cyl(7, 34, (XR_ - 8, FY + 14, zt + 43), (-.5, .86, 0), k=2)
    for s in (-1, 1): t.cyl(16, 26, (XR_, s * PINY, zt + 34), 'z', r=3, k=4)
    ut = t.mesh(tol=.12) - [box(38, 676, 34, (XR_, 0, zt + 15)), cyl(27, 90, tuple(sp - sd * 6), tuple(sd), lab='upper hose 33'), cyl(34, 60, (XR_ - 6, FY, zt + 26), 'z', lab='filler neck'), cyl(3.6, 60, (XR_ - 6, FY + 10, zt + 43), (-.5, .86, 0))]; part('cool.tank_u', 'Radiator upper tank', ut, SR, 'plastic_black', **P)
    l = Cast((XR_ - 70, -352, ZB - 66), (XR_ + 34, 352, ZB + 14), 1.6); l.box(46, 688, 40, (XR_, 0, ZB - 18), 12); l.box(46, 690, 9, (XR_, 0, ZB - 5), 3)
    for y in np.arange(-310, 320, 38): l.box(50, 5, 38, (XR_, y, ZB - 19), 2, k=2)
    l.cyl(33, 44, (XR_ - 6, -285, ZB - 19), '-x', r=2, k=8)
    for y in (-PINY, PINY): l.cyl(18, 34, (XR_, y, ZB - 34), '-z', r=3, k=4)
    part('cool.tank_l', 'Radiator lower tank', l.mesh(tol=.12) - [box(38, 676, 34, (XR_, 0, ZB - 15)), cyl(27, 90, (XR_ + 4, -285, ZB - 19), '-x', lab='lower hose 33')], SR, 'plastic_black', **P); part('cool.sides', 'Radiator side frames and seams', U([box(24, 3, H_, (XR_, s * (W_ / 2 + 4), ZB + H_ / 2)) for s in (-1, 1)]), SR, 'alu_mach', **P); part('cool.drain', 'Radiator drain cock', cyl(16, 20, (XR_ - 22, 250, ZB - 22), '-x') + box(8, 26, 5, (XR_ - 44, 250, ZB - 22)), SR, 'plastic_white', **P)
    part('cool.cap', 'Radiator cap', [(cyl(56, 9, (XR_ - 6, FY, zt + 53), c=2) + U([box(12, 16, 9, (XR_ - 6 + 27 * cosd(q), FY + 27 * sind(q), zt + 57.5), a='z') for q in (90, 270)]), 'steel_zinc'), (cyl(33, 26, (XR_ - 6, FY, zt + 28)), 'rubber')], SR, note='Left of the middle, reached through the opening in the seal board. Never open while the engine is hot.', **P)
    xf = float(np.interp(PINY, [q[0] for q in L.PANEL], [q[1] for q in L.PANEL])) + 44
    for s in (-1, 1):
        q = 'l' if s > 0 else 'r'; part(f'cool.bracket.{q}', 'Radiator upper bracket', [(sheet([(xf + 1.4, 352), (xf + 1.4, 398.5, 8), (607, 398.5, 8), (607, 344)], 46, 2.6, 6, a='-y', x='x', p=(0, s * PINY, 0)) - [cyl(30, 30, (XR_, s * PINY, 385), 'z'), cyl(7, 30, (595, s * PINY, 356), 'x')] - [cyl(7, 30, (xf - 10, s * PINY + e, 372), 'x') for e in (-12, 12)], 'steel_zinc'), (tub(38, 16.4, 5, (XR_, s * PINY, 400)) + tub(29.6, 16.4, 14, (XR_, s * PINY, 389)), 'rubber')], SR, **P)
        bolt('FB6x16', [(xf + 2.8, s * PINY + e, 372) for e in (-12, 12)], '-x', (7.9, 10.7), SR, 'body', n='Radiator bracket bolt', pg=97)
    fan(176, ZB + H_ / 2 + 2, 300, XR_ - 19, 5, 'Cooling fan', 'cool.fan1', 330, SR, 'fan'); fan(-166, ZB + H_ / 2 + 2, 280, XR_ - 19, 6, 'Condenser fan', 'cool.fan2', 320, 'Air conditioning/Condenser and lines', 'fan2')
    # seal board above radiator and front panel
    ol = [(402, -434, 12), (580, -410, 25), (640, -366, 14), (650, -230, 60), (650, 230, 60), (640, 366, 14), (580, 410, 25), (402, 420, 12)]; sb = ext(prof([(x, y, r) for x, y, r in ol])[0], 2.2, (0, 0, 0), 'z', x='x') + U([box(236, 4, 7, (520, y, -2.5), c=1) for y in (-330, -240, 330)]) - [ext(rrect(64, 128, 10, 484, -4), 40, (0, 0, -20)), ext(prof([(500, 96, 14), (604, 96, 26), (604, 218, 26), (540, 226, 30), (500, 200, 14)])[0], 40, (0, 0, -20)), box(60, 78, 40, (650, 0, 0))]
    part('cool.sealboard', 'Radiator seal board (cover)', sb.rot('y', 2.0, (402, 0, 0)).at(0, 0, 404.5), SR, 'plastic_black', mot='body', src='P', pg=[912], note='Black plastic cover between front panel and grille; openings for the bonnet lock and the radiator cap.'); bolt('FB6x16', [(x, y, 407 - (x - 402) * .035) for x, y in ((412, -330), (412, -120), (412, 180), (412, 350))], '-z', (3.0, 5.0), SR, 'body', n='Seal board screw')
    # hoses
    th = A(*L.e2v(52 + 48, 199 + 31 + 22, 207.7 + 62 - 10)); td = unit(A(*L.e2d(32, 1, -9))); se = sp + sd * 40; hose('cool.hose_u', 'Upper radiator hose', [tuple(th - td * 12), tuple(th + td * 12), (404, 150, 292), (446, 206, 292), (490, 262, 306), tuple(se + sd * 14), tuple(se - sd * 11)], 41, 33.6, SH, src='P', pg=[97])
    wi = A(*L.e2v(151, -209, 120.4)); wx = unit(A(*L.e2d(36, 2, -1))); hose('cool.hose_l', 'Lower radiator hose', [tuple(wi - wx * 16), tuple(wi + wx * 10), tuple(wi + wx * 52), (438, -352, 124), (456, -344, 44), (470, -300, ZB - 14), (XR_ - 58, -285, ZB - 19), (XR_ - 35, -285, ZB - 19)], 41, 33.6, SH, ab=(3, 2), src='P/E', pg=[97])
    C = L.CTANK; r = Cast((C[0] - 44, C[1] - 76, C[2] - 6), (C[0] + 44, C[1] + 76, C[2] + 176), 1.8); r.ext([(-30, -53, 14), (30, -53, 14), (30, 53, 14), (-30, 53, 14)], 123, tuple(C), 'z', x='x', r=9, draft=2.2).cyl(44, 24, (C[0] + 14, C[1] - 20, C[2] + 113), r=2, k=5).box(70, 114, 5, (C[0], C[1], C[2] + 58), 2, k=2)
    cp_ = A(C[0] + 14, C[1] - 20, C[2] + 133); part('cool.reservoir', 'Coolant reservoir', [(r.shell(2.2, tol=.14), 'plastic_clear'), ((cyl(48, 13, tuple(cp_), c=2) - [cyl(6, 30, tuple(cp_ + A(26 * cosd(q), 26 * sind(q), -4))) for q in range(0, 360, 30)]) + cyl(6.4, 16, tuple(cp_ + A(0, 0, 12))), 'plastic_black')], SH, mot='body', src='P', pg=[96], note='Between air cleaner and fuse box (sedan photo). Keep the level between LOW and FULL.')
    nn = A(XR_ - 8, FY + 14, zt + 43); nd = A(-.5, .86, 0); hose('cool.hose_r', 'Reservoir hose', [tuple(nn + nd * 16), tuple(nn + nd * 40), (500, 226, 426), (430, 240, 440), (388, 300, 436), (330, 430, 452), tuple(cp_ + A(14, 0, 60)), tuple(cp_ + A(0, 0, 40)), tuple(cp_ + A(0, 0, 14))], 12, 7.2, SH, clamps=False, src='P', pg=[97])
    hx0 = A(*L.e2v(-20, 199, 247.7)); fh = lambda y, z, o: (fw(z) + o, y, z); hose('cool.heater1', 'Heater hose, supply', [tuple(hx0 + YE * 4), tuple(hx0 + YE * 26), (150, 118, 330), (20, 120, 330), (-120, 20, 334), (-210, -56, 312), fh(-70, 296, 34), fh(-70, 296, 8)], 24, 16, SH, src='E', pg=[902]); part('cool.heatnip', 'Heater outlet pipe on the cylinder head', tub(15.8, 12, 23, tuple(hx0 - YE * .3), 'y') + tub(26, 12.2, 3, tuple(hx0 - YE * .2), 'y'), SH, 'steel_zinc', mot='eng', src='E', pg=[902]); hr0, hr1, hr2, hr3, hr4 = [A(*L.e2v(*q)) for q in ((118.6, 218, 207.5), (115, 239, 202), (96, 254, 192), (56, 256, 190), (0, 250, 201))]; hose('cool.heater2', 'Heater hose, return', [tuple(hr0), tuple(hr1), tuple(hr2), tuple(hr3), tuple(hr4), (60, 130, 290), (-110, 70, 296), (-220, -14, 270), fh(-30, 258, 34), fh(-30, 258, 8)], 24, 16, SH, src='E', pg=[902])
    part('cool.heaterstubs', 'Heater pipes through the firewall', U([tub(16, 13.6, 60, fh(y, z, -34), 'x') + tub(27, 17, 6, fh(y, z, -3), 'x') for y, z in ((-70, 296), (-30, 258))]), SH, 'steel_zinc', mot='body', src='E', pg=[902])
    # ---- A/C
    xc = XR_ + 43; a, b = hx(xc, 610, 322, 18, ZB + 6, 9.6, 3.0, vert=False); C = dict(mot='body', pg=[911, 912, 913, 914], src='M/P'); part('ac.condenser', 'A/C condenser', [(a, 'alu_mach'), (b, 'alu_fin'), (U([cyl(22, 338, (xc, s * 316, ZB - 2), 'z', c=2) for s in (-1, 1)] + [box(20, 632, 2.5, (xc, 0, z)) for z in (ZB + 3, ZB + 331)] + [box(4, 26, 44, (xc - 5.6, s * PINY, ZB + 348)) - cyl(7, 30, (xc - 15, s * PINY, 356), 'x') for s in (-1, 1)] + [box(14, 20, 26, (xc, s * 250, ZB - 11)) for s in (-1, 1)]), 'alu_cast')], SC, **C); bolt('FB6x16', [(xc - 3.5, s * PINY, 356) for s in (-1, 1)], '-x', (7.9, 10.7), SC, 'body', n='Condenser bolt', pg=912)
    rd = A(654, 388, -30); part('ac.receiver', 'Receiver / drier', [(cyl(62, 180, tuple(rd), c=6), 'paint_black'), (cyl(62, 16, tuple(rd + A(0, 0, 180)), c=2) + cyl(20, 20, tuple(rd + A(0, 0, 194))), 'alu_cast'), (tub(68, 62.4, 26, tuple(rd + A(0, 0, 90))) + box(14, 78, 40, tuple(rd + A(-39, 0, 103)), 2), 'steel_zinc')], SC, **C); bolt('FB6x16', [tuple(rd + A(-32, s * 29, 103)) for s in (-1, 1)], '-x', (7.9, 10.7), SC, 'body', n='Receiver/drier bolt', pg=913)
    cp = A(*L.e2v(180, -146, 116)); up = A(*L.e2d(0, 0, 1)); wh = A(fw(400), -380, 400); FS = frame(tuple(unit(A(1, 0, -.352))), 'y', (fw(415) + .4, -402, 415)); part('ac.fwseal', 'A/C connection at the firewall', [(ext(rrect(104, 84, 14)[0], 7).xf(FS), 'rubber'), (ext(rrect(74, 50, 8)[0], 16, (0, 0, 7)).xf(FS), 'alu_cast')], SC, mot='body', src='E', pg=[911], note='The expansion valve sits behind it on the cabin side.'); ch = A(*L.e2v(184, -120, 116)); part('ac.ports', 'Compressor hose fittings', [(U([cyl(24, 9, tuple(q - up * .3), tuple(up), c=1) + tub(o, o - 4, 30, tuple(q), tuple(up)) for q, o in ((cp, 15), (ch, 9))]) + box(26, 50, 9, tuple((cp + ch) / 2 + up * 4.2), 3, a=tuple(up), x=tuple(EX)), 'alu_mach')], SC, mot='eng', pg=[911], src='E')
    part('ac.pipe_lo', 'Low pressure line (compressor to firewall)', [(pipe(route('ac.pipe_lo', [tuple(cp + up * 11), tuple(cp + up * 38), (400, -330, 214), (446, -420, 268), (452, -484, 318), (396, -570, 332), (330, -640, 366), (256, -642, 430), (196, -632, 484), (130, -604, 512), (108, -520, 516), (84, -428, 504), (-60, -398, 494), (-170, -386, 450), tuple(wh + A(44, 0, 0)), tuple(wh + A(12, 0, 0))], 26), 26, 15, sp=True), 'rubber'), (tub(36, 15, 5, tuple(wh + A(6, 0, 0)), 'x') + tub(15, 11, 50, tuple(wh - A(24, 0, 0)), 'x'), 'alu_cast')], SC, note='Runs around the front of the right strut tower as on the sedan photo; the part near the compressor is estimated.', **C)
    part('ac.pipe_hi', 'High pressure hose (compressor to condenser)', pipe(route('ac.pipe_hi', [tuple(ch + up * 11), tuple(ch + up * 34), (424, -300, 206), (470, -372, 238), (560, -400, 256), (xc, -388, 280), (xc, -358, 288), (xc, -327.2, 288)], 16), 16, 9, sp=True), SC, 'rubber', **C)
    part('ac.pipe_liq1', 'Liquid pipe (condenser to drier)', pipe(route('ac.pipe_liq1', [(xc, 327.2, ZB + 30), (xc, 342, ZB + 30), (xc + 6, 352, 60), (640, 366, 150), (648, 384, 196), tuple(rd + A(-6, 4, 212))], 9), 9, 6.5, sp=True), SC, 'alu_mach', **C)
    part('ac.pipe_liq2', 'Liquid pipe (drier to evaporator)', pipe(route('ac.pipe_liq2', [tuple(rd + A(6, 4, 212)), tuple(rd + A(6, 14, 232)), (610, 420, 246), (540, 436, 272), (460, 500, 306), (380, 598, 340), (300, 652, 404), (200, 658, 462), (112, 652, 508), (60, 652, 545), (-60, 652, 550), (-140, 626, 548), (-176, 540, 538), (-180, 400, 534), (-180, 0, 534), (-184, -300, 530), (-204, -410, 484), (fw(430) + 34, -424, 430), (fw(430) + 8, -424, 430)], 9), 9, 6.5, sp=True), SC, 'alu_mach', note='Along the left inner wing, around the strut tower and across the firewall (sedan photo).', **C)
    # ---- air cleaner between battery and radiator, air flow sensor at its rear corner
    c0 = A(*L.AIRC); N = dict(mot='body', pg=[239], src='M/P'); X2, Y2 = 104., 80.; foot = c0 + A(66, -42, 0); lo = Cast(tuple(c0 - A(116, 92, 142)), tuple(c0 + A(116, 92, 8)), 2.0); lo.ext([(-X2 + 6, -Y2 + 6, 24), (X2 - 6, -Y2 + 6, 24), (X2 - 6, Y2 - 6, 24), (-X2 + 6, Y2 - 6, 24)], 104, tuple(c0 - A(0, 0, 100)), 'z', x='x', r=16, draft=-4); lo.cyl(70, 60, tuple(foot - A(0, 0, 124)), 'z', r=3, k=10)
    for y in np.arange(-60, 66, 20): lo.box(206, 4, 70, tuple(c0 + A(0, y, -36)), 1, k=2)
    lb = lo.shell(2.4, tol=.16).cut('z', c0[2]) - cyl(63, 60, tuple(foot - A(0, 0, 140)), 'z', lab='fresh air inlet'); rim = ext([rrect(222, 174, 26), rrect(207, 159, 21)], 7, tuple(c0 - A(0, 0, 7)), 'z', x='x'); part('int.airbox', 'Air cleaner case', lb + rim, SA, 'plastic_black', **N)
    dM = unit(A(.56, .79, -.25)); m0 = c0 + A(-62, -74, 50)
    hi = Cast(tuple(c0 - A(150, 112, 10)), tuple(c0 + A(116, 92, 92)), 2.0); hi.ext([(-X2, 0), (-X2, 58, 16), (-30, 64, 60), (40, 48, 90), (X2, 14, 16), (X2, 0)], 2 * Y2, tuple(c0 + A(0, Y2, 0)), '-y', x='x', r=9); hi.cap(tuple(m0 + dM * 10), tuple(m0 + dM * 150 - A(0, 0, 18)), 82, 46, k=16)
    for y in np.arange(-60, 66, 20): hi.box(26, 5, 22, tuple(c0 + A(92, y, 10)), 1.5, k=2)
    lid = hi.shell(2.4, tol=.16).cut('-z', -c0[2] - .2) - [cyl(120, 90, tuple(m0), tuple(-dM))]; lid = lid + (tub(92, 70, 6, tuple(m0), tuple(dM)))
    part('int.airlid', 'Air cleaner cover', lid + ext([rrect(222, 174, 26), rrect(207, 159, 21)], 7, tuple(c0 + A(0, 0, .2)), 'z', x='x'), SA, 'plastic_black', **N)
    part('int.filter', 'Air filter element', [(U([box(190, 2.2, 34, tuple(c0 + A(0, -70 + i * 7.0, -14))) for i in range(21)]) + box(190, 146, 1.6, tuple(c0 + A(0, 0, -31))), 'paper'), (ext([rrect(205, 157, 20), rrect(184, 140, 14)], 10, tuple(c0 - A(0, 0, 7)), 'z', x='x'), 'rubber_grey')], SA, **N)
    for s in (-1, 1): part(f'int.clip{"l" if s > 0 else "r"}', 'Air cleaner clips', U([sheet([(0, -22), (4 * s, -4, 3), (7 * s, 0, 3), (3 * s, 10)], 24, 1, 2, a='x', x='y').at(c0[0] + x, c0[1] + s * (84.2 if s > 0 else 87.6), c0[2]) for x in (-70, 70)]), SA, 'steel_spring', **N)
    FM = frame(tuple(-dM), 'z', tuple(m0)); part('int.maf', 'Mass air flow sensor', [((tub(78, 68, 84, lab='bore 68') + tub(92, 78, 7)).xf(FM), 'alu_cast'), ((box(30, 52, 50, (48, 0, 33), 5) + box(18, 26, 26, (44, 38, 33), 3)).xf(FM), 'plastic_black')], SA, **N); bolt('FB6x16', [tuple((FM @ A(43 * cosd(q), 43 * sind(q), 7, 1))[:3]) for q in (45, 135, 225, 315)], tuple(dM), (7.9, 10.7), SA, 'body', n='Air flow sensor bolt', pg=239)
    tb = A(*L.e2v(CHX, 237.8, 360)); h1 = m0 - dM * 80; pts = [tuple(h1 + dM * 16), tuple(h1 - dM * 10), tuple(h1 - dM * 40 + A(4, -4, 4)), tuple(tb + A(34, 82, 2)), tuple(tb + A(10, 48, 2)), tuple(tb + A(0, 20, 0)), tuple(tb - A(0, 14, 0))]; pts = route('int.hose', pts, 88, 3, 4)
    Pd = spline(pts, 14); ss = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Pd, axis=0), axis=1))]; tt = np.linspace(0, ss[-1], 170); Pq = np.array([np.interp(tt, ss, Pd[:, k]) for k in range(3)]).T; f = tt / ss[-1]; bel = np.where((f > .2) & (f < .56), np.sin(tt * 2 * pi / 12.5) * .055, 0) + 1
    ot = sweep(circ(87, n=36), Pq, scale=bel); Pq2 = Pq.copy(); u0, u1 = unit(Pq[0] - Pq[1]), unit(Pq[-1] - Pq[-2]); Pq2[0] += u0; Pq2[-1] += u1; inn = sweep(circ(80.7, n=36), Pq2, scale=bel); mi = int(170 * .7); T0 = Pq[mi]; T1 = unit(A(.1, -.2, 1))
    part('int.hose', 'Air intake hose', [((ot + cyl(13, 68, tuple(T0), tuple(T1))) - inn - cyl(9, 80, tuple(T0), tuple(T1)), 'rubber'), (tub(91.6, 86.6, 10, tuple(tb - A(0, 8, 0)), 'y') + tub(91.6, 86.6, 10, tuple(h1 + dM * 2), tuple(dM)), 'steel_zinc')], SA, **N)
    nb = A(*L.e2v(64, 193, 343.5 + 35)); te = T0 + T1 * 68; ub_ = A(*L.e2d(-.15, 0, 1)); hose('eng.breather', 'Crankcase breather hose (head cover to intake hose)', [tuple(nb - YE * 12), tuple(nb + YE * 2), tuple(nb + YE * 13 + ub_ * 5), tuple(nb + YE * 16 + ub_ * 22), (262, 90, 500), (190, 124, 532), tuple(te + A(34, 0, 26)), tuple(te + T1 * 12), tuple(te - T1 * 13)], 19, 13.2, SA, ab=(4, 2), src='P', pg=[62])
    rc = Cast((60, 128, 300), (160, 222, 432), 2.0); rc.box(80, 64, 48, (106, 172, 334), 12).cap((98, 175, 344), (101, 153, 413), 26, 26, k=8); part('int.resonance', 'Resonance chamber', rc.shell(2.2, tol=.14), SA, 'plastic_black', **N)
    R0 = A(470, 616, 52); dk = [tuple(foot - A(0, 0, 122)), tuple(foot - A(0, 0, 160)), (334, 322, 150), (372, 420, 100), (400, 500, 76), (R0[0] - 60, 540, 66), (R0[0] - 56, 566, 66)]
    part('int.duct', 'Fresh-air duct', [(pipe(route('int.duct', dk, 64), 64, 59, sp=True), 'plastic_black')], SA, **N); part('int.resonator', 'Lower resonance chamber with inlet (behind the bumper)', [(Cast(tuple(R0 - A(76, 70, 96)), tuple(R0 + A(76, 70, 150)), 2.2).box(136, 116, 150, tuple(R0), 16).cap(tuple(R0 + A(30, 20, 40)), tuple(R0 + A(36, 26, 128)), 56, 56, k=8).shell(2.2, tol=.16) - cyl(60, 40, tuple(R0 - A(56, 70, -14)), 'y'), 'plastic_black')], SA, **N)
    for s, n in ((1, 'left'), (-1, 'right')): part(f'bod.splash.{n}', f'Engine splash shield, {n}', sheet([(-140, -134), (390, -134, 60), (520, -121, 40), (560, -112.6), (606, -112.6)], 210, 1.6, 20, a='-y', x='x', p=(0, s * SPY[s], 0)) - [cyl(34, 60, (100, s * SPY[s], -160), 'z'), box(220, 200, 90, (-90, s * 432, -120), r=12)] - [cyl(27, 30, (-100, s * 300, -150), 'z'), *[cyl(6.6, 30, (582, s * SPY[s] + a, -125), 'z') for a in (-78, 78)]] + (tub(30, 26.8, 25.8, (-100, s * 300, -134.4)) + tub(30, 6.6, 1.8, (-100, s * 300, -109.4))), 'Body/Engine bay', 'plastic_black', mot='body', src='M/E', pg=[62, 77, 239]); bolt('FB6x16', [(-100, s * 300, -109.6)] + [(582, s * SPY[s] + a, -113.5) for a in (-78, 78)], 'z', (7.9, 10.7), 'Body/Engine bay', 'body', n='Splash shield bolt', pg=524)


if __name__ == '__main__':
    import time; t = time.time(); build(); print(len(REG.parts), len(REG.bolts), round(time.time() - t, 1))
