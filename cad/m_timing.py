"""Timing drive, front accessories, water pump, belts, RH engine mount.  Engine frame."""
from core import *
from dims import d
from m_bottom import CY, DK, YF
from m_head import CX, CZ, HZ, TZ, SPB
from scipy.optimize import brentq
import layout as L
ST, SA, SW = 'Engine/Timing drive', 'Engine/Belt-driven accessories', 'Cooling/Water pump'
Rcam, Rcrk = d.cam_t * 8 / (2 * pi), d.crk_t * 8 / (2 * pi); ID = (84., 176.); PR = 30.0; YB = YF - 24 - 11.5  # belt centre plane
# belt pitch line runs 0.7 mm outside the toothed pulleys' tip = pitch radius; back side pulleys touch the outer face (pitch + 1.6)


def path(xt, zt):  # (x,z) pulleys ccw seen in x-z: crank, idler(+x, back), cam ex, cam in, tensioner (-x, back)
    return tangent_loop([(0, 0, Rcrk, 1), (ID[0], ID[1], PR + 1.6, -1), (CX, CZ, Rcam, 1), (-CX, CZ, Rcam, 1), (xt, zt, PR + 1.6, -1)])


def plen(q): return float(np.hypot(*(np.roll(q, -1, 0) - q).T).sum())


def solve():
    f = lambda x: plen(path(x, 170.)) - d.belt_z * 8.
    a, b = -112., -55.; return brentq(f, a, b)


def belt_teeth(q, w):
    """toothed belt: body 1.3 mm outside the pitch line + real teeth inside"""
    L = plen(q); n = int(round(L / 8)); s = np.r_[0, np.cumsum(np.hypot(*(np.roll(q, -1, 0) - q).T))]; P = np.vstack([q, q[:1]]); f = lambda t: A(np.interp(t % L, s, P[:, 0]), np.interp(t % L, s, P[:, 1]))
    o = []
    for i in range(n):
        for u, h in ((0, .7), (1.5, .7), (2.5, 3.0), (3.3, 3.9), (4.7, 3.9), (5.5, 3.0), (6.5, .7)):
            t = (i + u / 8) * L / n; g = f(t + .4) - f(t - .4); g /= np.hypot(*g); o.append(f(t) + A(-g[1], g[0]) * h)
    return np.array(o), q


def mesh_phase(tt, x, z, n, R_=None):
    """angle by which a toothed pulley has to be turned so that its grooves meet the belt teeth (the pulley has separate pin holes marked I and E)"""
    c = np.array(tt).reshape(-1, 7, 2)[:, 2:5].mean(1); q = c - A(x, z); q = q[(np.abs(np.hypot(*q.T) - (R_ or Rcam)) < 5)]; F = frame('-y', 'z'); u = np.c_[q[:, 0], 0 * q[:, 0], q[:, 1]] @ F[:3, :3]; a = np.arctan2(u[:, 1], u[:, 0]) * n; return math.degrees(np.angle(np.exp(1j * a).mean()) / n)


def pulley_t(z, w, body):
    """toothed pulley, groove form of the 8 mm round tooth belt"""
    r = z * 8 / (2 * pi) - .7; P = []
    for i in range(z):
        c = 2 * pi * i / z
        for a, h in ((-3.1, 0), (-2.4, 1.0), (-1.7, 2.7), (-.8, 3.5), (.8, 3.5), (1.7, 2.7), (2.4, 1.0), (3.1, 0)): t = c + a / r; P.append(((r - h) * math.cos(t), (r - h) * math.sin(t)))
    s = ext(np.array(P), w); s.f = [[0, 0, 0, 0, 0, 0, 1, 2 * r, w, f'{z} teeth, 8 mm pitch']]; return s


def cam_pulley():
    p = pulley_t(46, 24, None) - [cyl(100, 30, (0, 0, 8)), cyl(100, 20, (0, 0, -16))] + rev([(0, -2), (19, -2), (19, 8), (0, 8)]) + cyl(100.5, 5, (0, 0, 3)); X = []
    for i in range(6): X.append(ext(slot(22, 12)[0], 40, (33 * cosd(60 * i + 30), 33 * sind(60 * i + 30), -20), x=(-sind(60 * i + 30), cosd(60 * i + 30), 0)))
    pads = [ext([(18, -4.5, 2), (31, -6.5, 2), (31, 6.5, 2), (18, 4.5, 2)], 4, (0, 0, 7.5), x=(cosd(60 * i), sind(60 * i), 0)) for i in range(6)]
    return p - X + U(pads) + ext([(41, -2), (50, -1.2), (50, 1.2), (41, 2)], 3, (0, 0, 7.5)) - [cyl(24.05, 40, (0, 0, -10), lab='pulley bore 24'), cyl(4.2, 30, (9, 0, -10))]


def vpulley(D, n, w, z0=0, pk=3.56):
    """multi-rib rim profile outer polyline (r,z)"""
    P = [(D / 2 + 2.2, z0), (D / 2 + 2.2, z0 + 1.8)]; m = (w - n * pk) / 2; P += [(D / 2, z0 + m)]
    for i in range(n): P += [(D / 2 - 2.6, z0 + m + (i + .45) * pk), (D / 2 - 2.6, z0 + m + (i + .55) * pk), (D / 2, z0 + m + (i + 1) * pk)]
    return P + [(D / 2 + 2.2, z0 + w - 1.8), (D / 2 + 2.2, z0 + w)]


ALT, PS, AC, WPC = (-173., 94.), (180., 190.), (184., 44.), (6., 128.)  # accessory axes (x,z)
Y1, Y2 = YF - 68, YF - 90  # centre planes of the alternator belt (inner) and P/S + A/C belt (outer)
DC1, DC2, DW, DA, DP, DK_ = 128., 140., 118., 62., 126., 116.


def fbelt(pul, y, n=4, pk=3.56):
    """multi-rib belt: ribs on the inner side fill the grooves of the pulleys"""
    q = tangent_loop(pul, 4); q = inset(q, 1.7) if area2(q) > 0 else inset(q[::-1], 1.7); w = n * pk; sec = [(-w / 2, 1.7), (-w / 2, .05)]
    for i in range(n): a = -w / 2 + i * pk; sec += [(a + .5 * pk - .22, -2.3), (a + .5 * pk + .22, -2.3), (a + pk, .05)]
    sec += [(w / 2, 1.7)]
    P = np.c_[q[:, 0], np.full(len(q), y), q[:, 1]]; c = q.mean(0); T_ = np.roll(P, -1, 0) - np.roll(P, 1, 0); T_ /= np.linalg.norm(T_, axis=1)[:, None]; N = np.cross(T_, [0, 1, 0]); N *= np.sign(np.sum(N[:, [0, 2]] * (q - c), axis=1).mean())
    R_ = [P[k] + np.outer([a for a, _ in sec], [0, 1, 0]) + np.outer([b for _, b in sec], N[k]) for k in range(len(P))]; s = S(rings(R_, closed=True)); return s if s.m.volume() > 0 else S(rings([r[::-1] for r in R_], closed=True))


def covers():
    zU = CZ
    lo, hi = (-156, YF - 62, HZ + 40), (156, YF + 6, CZ + 6); c = Cast(lo, hi, 1.6)  # upper cover: from below cam centre
    c.ext([(-142, zU + 4, 4), (142, zU + 4, 4), (140, HZ + 112, 30), (113, HZ + 51, 5), (-113, HZ + 51, 5), (-140, HZ + 112, 30)], 52, (0, YF - 2, 0), '-y', x='x', r=6)
    i = c.copy(); i.D = i.D + 2.6; b = c.mesh(tol=.1) - i.mesh(tol=.1) - [box(300, 20, 200, (0, YF + 4, CZ - 40)), box(330, 130, 40, (0, YF - 30, CZ - 1 + 20))]
    for k in range(5): b = b + box(262 - k * 3, 1.8, 2, (0, YF - 54.6, zU - 8 - k * 7))
    b = b - box(104, 200, 62, (6, YF - 60, 268)) - box(219, 48.6, 12, (0, YF - 26, HZ + 52.5)); U_ = b; tabs = [(-122, HZ + 66), (122, HZ + 66), (-146, CZ - 14), (146, CZ - 14)]
    for x, z in tabs: U_ = U_ + (cyl(17, 9, (x, YF - 7, z), '-y') + box(16, 9, 12, (x * .95, YF - 11.5, z)) - cyl(7, 30, (x, YF, z), '-y'))
    m = Cast((-138, YF - 62, 96), (138, YF + 2, HZ + 62), 1.6); m.ext([(-113, HZ + 52, 6), (113, HZ + 52, 6), (124, 214, 26), (124, 150, 28), (88, 118, 16), (-92, 118, 16), (-128, 150, 28), (-126, 214, 26)], 52, (0, YF - 2, 0), '-y', x='x', r=6)
    i = m.copy(); i.D = i.D + 2.6; M_ = m.mesh(tol=.1) - i.mesh(tol=.1) - [box(300, 20, 400, (0, YF + 4, 200)), cyl(98, 80, (WPC[0], YF + 5, WPC[1]), '-y'), box(300, 100, 30, (0, YF - 20, 118 - 12)), box(300, 100, 30, (0, YF - 20, HZ + 50.5 + 15)), box(104, 200, 62, (6, YF - 60, 268)), box(219, 48.6, 12, (0, YF - 26, HZ + 50))]
    for k in range(7): M_ = M_ + box(70, 1.8, 2, (-62, YF - 54.6, 228 - k * 8))
    l = Cast((-98, YF - 62, -62), (98, YF + 2, 122), 1.6); l.ext([(-80, 118, 6), (80, 118, 6), (92, 60, 24), (62, -20, 30), (40, -50, 26), (-40, -50, 26), (-62, -20, 30), (-92, 60, 24)], 52, (0, YF - 2, 0), '-y', x='x', r=6)
    i = l.copy(); i.D = i.D + 2.6; L_ = l.mesh(tol=.1) - i.mesh(tol=.1) - [box(300, 20, 400, (0, YF + 4, 50)), cyl(76, 80, (0, YF + 5, 0), '-y', lab='crank opening'), box(300, 100, 30, (0, YF - 20, 118 + 12)), cyl(98, 80, (WPC[0], YF + 5, WPC[1]), '-y')]
    for k in range(3): L_ = L_ + tub(98 + k * 14, 95 + k * 14, 2, (0, YF - 53.6, 0), '-y')
    LT = [(-90, 34), (90, 34), (-60, -36), (60, -36)]; MT = [(-131, 172), (128, 172)]
    for x, z in LT: L_ = L_ + (cyl(17, 9, (x, YF - 7, z), '-y') + box(18, 9, 12, (x * .93, YF - 11.5, z)) - cyl(7, 30, (x, YF, z), '-y'))
    for x, z in MT: M_ = M_ + (cyl(17, 9, (x, YF - 7, z), '-y') + box(16, 9, 12, (x * .95, YF - 11.5, z)) - cyl(7, 30, (x, YF, z), '-y'))
    return U_, M_, L_, tabs + LT + MT


def waterpump():
    c = Cast((-70, YF - 34, 84), (100, YF + 4, 190), 1.3)
    c.cyl(74, 14, (WPC[0], YF, WPC[1]), '-y', r=3).cyl(38, 30, (WPC[0], YF, WPC[1]), '-y', r=2, k=8); c.ext([(-24, 88, 9), (30, 84, 9), (82, 92, 11), (82, 110, 9), (56, 140, 14), (74, 158, 10), (70, 176, 10), (-18, 176, 10), (-32, 130, 16)], 10, (0, YF, 0), '-y', x='x', r=2, k=5)
    c.pipe([(28, YF - 10, 128), (58, YF - 12, 128), (92, YF - 12, 122)], 34, k=7)
    for x, z in WPB_: c.cyl(19, 13.5, (x, YF, z), '-y', r=2, k=4)
    return c.mesh(tol=.08).cut('y', YF).cut('x', 90) - [cyl(66, 11.6, (WPC[0], YF + .1, WPC[1]), '-y', lab='impeller chamber'), cyl(30, 60, (WPC[0], YF - 7, WPC[1]), '-y', lab='pump bearing 30')] - [cyl(8.4, 40, (x, YF + 1, z), '-y', lab='pump bolt hole') for x, z in WPB_] - [pipe([(40, YF - 11, 128), (58, YF - 12, 128), (95, YF - 12, 121)], 25, log=False)]


WPB_ = [(-8, 166), (64, 166), (72, 100), (-14, 96)]


def build():
    xt = solve(); q = path(xt, 170.); tt, bk = belt_teeth(q, 22)
    ou = q - 0; body = ext([inset(q, -1.6), tt], d.belt_w, (0, YB + d.belt_w / 2, 0), '-y', x='x')
    part('eng.timingbelt', 'Timing belt', body, ST, 'belt', mot='tbelt', src='C/D', pg=[62, 64, 65], dims=['belt_z', 'belt_w', 'cam_t', 'crk_t'], note=f'Real belt length 1160 mm; the tensioner position ({-xt:.1f} mm behind the crank) is solved so the belt fits exactly. Deflection 9.0-11.5 mm at 98 N.', path=q.round(2).tolist())
    cp = cam_pulley(); part('eng.campulley', 'Camshaft pulley', cp, ST, 'plastic_grey', at=[frame('-y', 'z', (s * CX, YB + 12, CZ)) @ R('z', mesh_phase(tt, s * CX, CZ, 46)) for s in (-1, 1)], mot=['cam_in', 'cam_ex'], src='P', pg=[62, 70], dims=['cam_t'], note='46 teeth, counted. Marks I (intake) and E (exhaust) up at TDC.')
    for s, m, n in ((-1, 'cam_in', 'intake'), (1, 'cam_ex', 'exhaust')):
        part(f'eng.camwasher_{n}', 'Pulley washer', tub(36, 12.5, 4, (s * CX, YB + 4, CZ), '-y', c=.5), ST, 'zinc', mot=m); bolt('HB12x34', (s * CX, YB - .2, CZ), 'y', (50, 60), ST, m, n='Camshaft pulley lock bolt', pg=70)
    cs = pulley_t(23, 25, None) + cyl(66, 1.6, (0, 0, -1.6)) + cyl(66, 1.6, (0, 0, 25)) - [cyl(36.05, 60, (0, 0, -10), lab='crank bore 36'), box(5.2, 40, 60, (0, 18, 0))]; part('eng.crksprocket', 'Timing belt pulley (crank)', cs, ST, 'steel_dark', at=frame('-y', 'z', (0, YB + 12.5, 0)) @ R('z', mesh_phase(tt, 0, 0, 23, Rcrk)), mot='crank', src='P', pg=[62], dims=['crk_t'])
    for n, (x, z), m in (('tensioner', (xt, 170.), 'tens'), ('idler', ID, 'idl')):
        pu = tub(60, 47, 27, (x, YB + 13.5, z), '-y', c=1); bs = tub(47, 30, 14, (x, YB + 7, z), '-y') ; part(f'eng.{n}', f'Timing belt {n} pulley', [(pu, 'steel_polished'), (tub(46.8, 42, 1, (x, YB - 8, z), '-y') + tub(42, 31, 1.5, (x, YB - 7.5, z), '-y'), 'rubber_green'), (bs, 'steel')], ST, mot=m, pg=[62, 64], src='P', note='Outside diameter 60 mm.')
        part(f'eng.{n}_hub', f'{n.capitalize()} hub', cyl(30, YF - YB + 5.5, (x, YF - .1, z), '-y', c=.5) + (ext([(-14, -14, 13), (16, -14, 13), (44, -30, 7), (50, -22, 7), (16, 14, 13), (-14, 14, 13)], 4, (x, YB + 18.5, z), '-y', x='x') if n == 'tensioner' else cyl(34, 4, (x, YB + 18.5, z), '-y')) - cyl(10.6, 60, (x, YB + 30, z), '-y', lab='M10 bolt hole'), ST, 'steel', mot='eng')
        bolt('FB10x60', (x, YB - 5.75, z), 'y', (38, 51), ST, 'eng', n=f'Timing belt {n} lock bolt', pg=62)
    ts = spring(2.2, 14, 58, 16, n=16, k=6).xf(frame((-.35, 0, -1), None, (xt + 52, YB + 20.4, 146))) ; part('eng.tensspring', 'Tensioner spring', ts, ST, 'steel_spring', mot='eng', src='M', pg=[64], note='Free length 59.2 mm.')
    sp = ext(region(prof([(-112, HZ + 50, 14), (112, HZ + 50, 14), (140, HZ + 112, 26), (141, CZ - 1, 4), (-141, CZ - 1, 4), (-140, HZ + 112, 26)])[0], neg=[circ(56, -CX, CZ), circ(56, CX, CZ), rrect(124, 92, 6, 5, 254)[0]] + [circ(7, x, z) for x, z in SPB]), 1.6, (0, YF - .4, 0), '-y', x='x'); part('eng.sealplate', 'Seal plate behind the camshaft pulleys', sp, ST, 'paint_black', mot='eng', pg=[70], src='E'); bolt('FB6x12', [(x, YF - 2, z) for x, z in SPB], 'y', (7.9, 10.7), ST, 'eng', n='Seal plate bolt', pg=70)
    a, b, c, tb = covers()
    for n, s, k in (('upper', a, 8), ('middle', b, 10), ('lower', c, 11)): part(f'eng.tcover_{n}', f'Timing belt cover, {n}', s, ST, 'plastic_black', mot='eng', pg=[62], src='P', note='Shape simplified from photos.')
    bolt('FB6x20', [(x, YF - 16, z) for x, z in tb], 'y', (7.9, 10.7), ST, 'eng', n='Timing belt cover bolt', pg=62)
    # crank pulley: boss + double groove damper
    bossF = frame('-y', 'z', (0, YB - 13.8, 0)); boss = rev([(18.05, .4), (33, .4), (33, 3), (24, 5), (24, 18), (35, 19), (35, 26), (24, 27), (24, 30), (18.05, 30)], lab='pulley boss') - box(5.2, 40, 80, (18, 0, 0)) - [cyl(5, 20, (28.5 * cosd(a), 28.5 * sind(a), 12), lab='M6x1.0') for a in range(45, 405, 90)]
    part('eng.pulleyboss', 'Crank pulley boss', boss, ST, 'steel', at=bossF, mot='crank', pg=[62]); bolt('HB14x40b', (0, YB - 13.8 - 31.5, 0), 'y', (157, 166), ST, 'crank', n='Crank pulley boss lock bolt', pg=62); part('eng.bosswasher', 'Lock bolt washer', tub(36, 14.6, 2, (0, YB - 13.8 - 29.6, 0), '-y'), ST, 'steel_dark', mot='crank')
    y0 = YB - 13.8 - 8; o1, o2 = vpulley(DC1, 4, 19, 0), vpulley(DC2, 4, 20, 21.5); rim = [(57, -2)] + [(r - 0, z) for r, z in o1] + [(r, z) for r, z in o2] + [(60, 44), (60, 12), (53, 12), (53, -2)]
    pr = rev([(52, 0)] + o1 + o2 + [(60, 42), (60, 30), (52, 30)], log=False); wb = rev([(24.2, 21), (48, 21), (48, 40), (52, 40), (52, 2), (44, 2), (44, 17), (24.2, 17)]) - [cyl(6.8, 40, (28.5 * cosd(a), 28.5 * sind(a), 5), lab='pulley bolt hole') for a in range(45, 405, 90)] - [cyl(14, 40, (37 * cosd(a), 37 * sind(a), 5)) for a in range(0, 360, 60)]
    wb.f.append([0, 0, 0, 0, 0, 0, 1, DC2, 42, 'crank pulley, P/S + A/C belt']); wb.f.append([0, 0, 0, 0, 0, 0, 1, DC1, 20, 'crank pulley, alternator belt'])
    zz = -(Y1) - 9.5; Fp = frame('-y', 'z', (0, Y1 + 9.5, 0)); part('eng.crkpulley', 'Crankshaft pulley with rubber damper', [(pr, 'paint_black'), (tub(104, 103.9 - 8, 24, (0, 0, 4)) * 1 if False else wb, 'steel_dark')], SA, at=Fp, mot='crank', src='P', pg=[59, 62], note='Diameters estimated from photos. Four small bolts; the big bolt in the middle holds the pulley boss.')
    bolt('FB6x16', [(28.5 * sind(a), Y1 + 9.5 - 21, 28.5 * cosd(a)) for a in range(45, 405, 90)], 'y', (12.3, 17.1), SA, 'crank', n='Crank pulley bolt', pg=62)
    # water pump
    part('eng.waterpump', 'Water pump', waterpump(), SW, 'alu_cast', mach=[((0, 1, 0), YF), ((1, 0, 0), 90)], mot='eng', src='P', pg=[100]); bolt('FB8x30', [(x, YF - 13.5, z) for x, z in WPB_], 'y', (19, 25), SW, 'eng', n='Water pump bolt', pg=100)
    im = cyl(58, 2, (0, 0, 2)) + cyl(20, 9, (0, 0, 0)) + U([sheet([(9, 0), (18, 2.5), (28.5, 8)], 7, 1.8, a='z', p=(0, 0, 6.5)).rot('z', 60 * i) for i in range(6)]); part('eng.wpshaft', 'Water pump shaft, impeller and flange', [(im, 'steel_zinc'), (cyl(16, 62, (0, 0, 8)) + cyl(29.9, 34, (0, 0, 12)) + cyl(56, 5, (0, 0, -(Y1) + YF - 11 - 5)), 'steel_polished')], SW, at=frame('-y', 'x', (WPC[0], YF - 1, WPC[1])), mot='wp', pg=[100])
    wv = vpulley(DW, 4, 18, 0); wp = rev([(DW / 2 - 6, 0)] + wv + [(DW / 2 - 6, 18), (DW / 2 - 6, 14), (30, 5), (13, 5), (13, 2), (DW / 2 - 6, 2)], log=False) - [cyl(6.8, 30, (21 * cosd(a), 21 * sind(a), -5), lab='pulley bolt') for a in range(45, 405, 90)]; wp.f.append([0, 0, 0, 0, 0, 0, 1, DW, 18, 'water pump pulley'])
    part('eng.wppulley', 'Water pump pulley', wp, SA, 'paint_black', at=frame('-y', 'x', (WPC[0], Y1 + 9, WPC[1])), mot='wp', src='P', pg=[62]); bolt('FB6x12', [(WPC[0] + 21 * cosd(a), Y1 + 9 - 5, WPC[1] + 21 * sind(a)) for a in range(45, 405, 90)], 'y', (7.9, 10.7), SA, 'wp', n='Water pump pulley bolt', pg=62)
    part('eng.wpgasket', 'Water pump gasket', ext(region(prof([(-24, 88, 9), (30, 84, 9), (82, 92, 11), (82, 110, 9), (56, 140, 14), (74, 158, 10), (70, 176, 10), (-18, 176, 10), (-32, 130, 16)])[0], neg=[circ(60, *WPC)] + [circ(8.6, x, z) for x, z in WPB_]), .8, (0, YF + .02, 0), 'y', x='x').mir('x') if False else ext(region(prof([(-24, 88, 9), (30, 84, 9), (82, 92, 11), (82, 110, 9), (56, 140, 14), (74, 158, 10), (70, 176, 10), (-18, 176, 10), (-32, 130, 16)])[0], neg=[circ(60, *WPC)] + [circ(8.6, x, z) for x, z in WPB_]), .6, (0, YF, 0), '-y', x='x'), SW, 'gasket', mot='eng', pg=[100])
    # belts
    r = lambda D: D / 2 + 1.6
    b1 = [(0, 0, r(DC1), 1), (*WPC, r(DW), 1), (*ALT, r(DA), 1)]; b2 = [(0, 0, r(DC2), 1), (*AC, r(DK_), 1), (*PS, r(DP), 1)]
    for n, b, y, t, m in (('alt', b1, Y1, 'Alternator / water pump belt (4-rib)', 'abelt'), ('ps', b2, Y2, 'Power steering / A/C belt (4-rib)', 'pbelt')):
        qq = tangent_loop(b, 4); part(f'eng.belt_{n}', t, fbelt(b, y), SA, 'belt', mot=m, src='M/E', pg=[59], note=f'Outside length in the model {plen(qq):.0f} mm (pulley sizes are estimates, use the part number when ordering).', path=qq.round(2).tolist())
    alternator(); pspump(); compressor(); mount3()


def rotor_pulley(D, w, bore, y, x, z, name, id, mot, spokes=0, mat='paint_black', pg=None):
    v = vpulley(D, 4, w, 0)
    if spokes: s = rev([(D / 2 - 6, 0)] + v + [(D / 2 - 6, w)], log=False) + tub(44, bore, 16, (0, 0, 1)) + U([box(D / 2 - 24, 9, 5, (D / 4 + 7, 0, 7)).rot('z', a) for a in range(0, 360, 360 // spokes)])
    else: s = rev([(bore / 2, 0)] + v + [(bore / 2, w)], log=False)
    s.f.append([0, 0, 0, 0, 0, 0, 1, D, w, f'{name} diameter']); part(id, name, s, SA, mat, at=frame('-y', 'x', (x, y + w / 2, z)), mot=mot, src='P', pg=pg)


def alternator():
    x, z = ALT; F = frame('-y', 'x', (x, Y1 + 9, z)); y0 = 16  # local z towards the pulley (0 = front of pulley plane inner side)
    with place(F):
        fr = Cast((-72, -80, -46), (72, 80, 2), 1.4); fr.cyl(130, 38, (0, 0, -40), r=8).cyl(44, 7, (0, 0, -8), r=2, k=5)
        for a in range(0, 360, 20): fr.box(22, 6.5, 40, (46 * cosd(a), 46 * sind(a), -10), 2, sub=True, k=1, x=(cosd(a), sind(a), 0))
        fr.cyl(24, 20, (0, -70, -24), r=2, k=8).cyl(20, 14, (0, 70, -18), r=2, k=8); fb = fr.mesh(tol=.1) - [cyl(112, 40, (0, 0, -47)), cyl(17.2, 60, (0, 0, -30), lab='front bearing'), cyl(10.4, 60, (0, -70, -40), lab='pivot bolt'), cyl(8.4, 60, (0, 70, -40), lab='adjuster bolt')]
        rr = Cast((-72, -80, -122), (72, 80, -66), 1.4); rr.cyl(128, 48, (0, 0, -116), r=9)
        for a in range(0, 360, 20): rr.box(24, 6.5, 30, (44 * cosd(a), 44 * sind(a), -112), 2, sub=True, k=1, x=(cosd(a), sind(a), 0)); rr.box(12, 7, 24, (63 * cosd(a), 63 * sind(a), -92), 2, sub=True, k=1, x=(cosd(a), sind(a), 0))
        rr.cyl(24, 18, (0, -70, -84), r=2, k=8); rb = rr.mesh(tol=.1) - [cyl(112, 44, (0, 0, -109)), cyl(10.4, 60, (0, -70, -100), lab='pivot bolt')]
        st = tub(126, 92, 27, (0, 0, -67)); cu = U([box(20, 6, 14, (52 * cosd(a), 52 * sind(a), -34)).rot('z', 0) for a in ()] or [tub(112, 96, 13, (0, 0, -40)), tub(112, 96, 13, (0, 0, -81))])
        part('eng.alternator', 'Alternator 12 V 70 A', [(fb, 'alu_cast'), (rb, 'alu_cast'), (st, 'steel_dark'), (cu, 'copper'), (box(26, 34, 16, (40, 22, -121), 3) + cyl(6, 22, (-20, 40, -136), c=.5), 'plastic_black')], SA, mot='eng', src='M/P', pg=[371, 372, 373], note='12 V, 70 A (manual). Case size from photos.')
        part('eng.altrotor', 'Alternator rotor and shaft', [(cyl(90, 38, (0, 0, -73), c=3) - [ext([(26, -5), (50, -9), (50, 9), (26, 5)], 60, (0, 0, -80), x=(cosd(a), sind(a), 0)) for a in range(0, 360, 30)] + cyl(17, 130, (0, 0, -112), c=1), 'steel_dark'), (tub(26, 17, 3, (0, 0, -100)) + tub(26, 17, 3, (0, 0, -106)), 'copper'), (U([box(16, 1.6, 14, (32 * cosd(a), 32 * sind(a), -30), x=(cosd(a), sind(a), 0)).rot('z', 0) for a in range(0, 360, 36)]), 'steel_zinc')], SA, mot='alt', src='P')
        for k, a in enumerate((60, 150, 240, 330)): bolt('SC5x60', (59 * cosd(a), 59 * sind(a), -.5), '-z', (3.2, 4.4), SA, 'eng', n='Alternator through screw', pg=372)
    rotor_pulley(DA, 18, 17, Y1, x, z, 'Alternator pulley', 'eng.altpulley', 'alt'); bolt('NH16s', (x, Y1 - 10, z), 'y', (59, 98), SA, 'alt', n='Alternator pulley nut', pg=372)
    # brackets
    yp = Y1 + 9 + 24; b = Cast((-160, -262, 0), (-80, -100, 110), 1.6); b.cap((x, yp + 4, z - 70), (x, yp + 78, z - 70), 24, k=0).cap((x, yp + 20, z - 70), (-104, YF + 48, 60), 20, 28, k=9).cap((x, yp + 62, z - 70), (-104, YF + 48, 60), 20, 28, k=9).cap((-104, YF + 20, 60), (-104, YF + 100, 60), 26, k=8) if False else None
    pb = Cast((x - 16, yp - 30, z - 90), (-90, yp + 124, z + 10), 1.6); pb.cyl(26, 34, (x, yp + 14, z - 70), 'y', r=2).cap((x, yp + 20, z - 70), (-108, yp + 70, 30), 20, 20, k=6).cap((x, yp + 44, z - 70), (-108, yp + 87, 30), 20, 20, k=6).box(12, 82, 27, (-109, yp + 78, 30), 4, k=6)
    part('eng.altbracket', 'Alternator lower bracket', pb.mesh(tol=.1).cut('x', -103.9) - [cyl(134, 200, (x, Y1 + 5, z), 'y'), cyl(28, 24, (x, yp - 23.4, z - 70), 'y'), cyl(28, 20, (x, yp + 41.4, z - 70), 'y')] - [cyl(10.4, 120, (x, yp - 40, z - 70), 'y', lab='pivot bolt M10')] - [cyl(10.4, 60, (-140, yy, 30), 'x', lab='M10') for yy in (yp + 46, yp + 111)], SA, 'iron_cast', mot='eng', src='E', pg=[373]); bolt('FB10x40', [(-115.2, yy, 30) for yy in (yp + 46, yp + 111)], 'x', (38, 51), SA, 'eng', n='Alternator bracket bolt', pg=83)
    bolt('SB10x100', (x, yp - 20.2, z - 70), 'y', (38, 51), SA, 'eng', n='Alternator pivot bolt A', pg=59)
    # adjusting stay: the alternator swings outwards (to the rear) when the belt is tightened, so the slot and the adjusting bolt point that way; the stay hangs on the engine mount bracket (manual p. 83)
    ux = A(-1., 0, 0); uz = A(0, 0, 1.); ys = Y1 + 8; o = A(x, ys, z + 70); P_ = lambda a, b, y=0: tuple(o + ux * a + uz * b + A(0, y, 0)); Fs = frame('y', ux, o)
    sl = ext(region(prof([(-11, -11, 10), (46, -11, 8), (46, 15, 5), (6, 15, 6), (-3, 23, 6), (-3, 36, 10), (-25, 36, 10), (-25, 14, 10)])[0], neg=[slot(38, 9, 11, 0)[0], circ(9, *STAY)]), 5, (0, 0, 0), 'z').xf(Fs) + box(5, 17, 20, (0, 0, 0)).xf(frame('y', ux, P_(39, 7, -7))) - cyl(8.4, 30, P_(25, 9, -7), tuple(ux)); part('eng.altstay', 'Alternator adjusting stay', sl, SA, 'steel_zinc', mot='eng', src='M/E', pg=[83, 373]); bolt('FB8x45', P_(0, 0, -14.2), 'y', (19, 25), SA, 'eng', n='Alternator adjuster lock bolt B', pg=59)
    tb = box(18, 25, 14, (0, 0, 0)).xf(frame('y', ux, P_(0, 4.5, -7.1))) - cyl(8.6, 40, P_(0, 0, -30), 'y'); part('eng.altadj', 'Alternator belt tension block', tb, SA, 'steel_zinc', mot='eng', src='E', pg=[59]); bolt('FB8x45', P_(41.6, 9, -7), tuple(-ux), None, SA, 'eng', n='Alternator belt adjusting bolt', pg=59)
    bolt('FB8x25', P_(*STAY, -.2), 'y', (38, 51), SA, 'eng', n='Alternator stay bolt', pg=83)

def pspump():
    x, z = PS; F = frame('-y', 'x', (x, Y2 + 9, z)); loc = lambda p: (np.linalg.inv(F) @ A(*L.v2e(*p), 1))[:3]; hp, lq = loc(L.PSHI[0]), loc(L.PSLO); hd = unit(loc(A(*L.PSHI[0]) + A(*L.PSHI[1]) * 10) - hp)  # both ports: where the measured hoses end
    with place(F):
        c = Cast((-62, -62, -104), (62, 72, -4), 1.4); c.cyl(76, 62, (0, 0, -92), r=5).cyl(48, 34, (0, 0, -36), r=3, k=8).box(46, 40, 50, (0, 34, -62), 6, k=8).cyl(25, 40, (-36, 42, -84), 'z', r=2, k=10).cyl(23, 20, (-43, -34, -96), 'z', r=2, k=10).cap((8, 38, -90), tuple(hp - hd * 11), 26, k=6).cap((16, 34, -74), (lq[0], lq[1], -76), 29, k=6)
        for a in (30, 120, 210, 300): c.cyl(18, 40, (36 * cosd(a), 36 * sind(a), -96), r=2, k=5)
        part('eng.pspump', 'Power steering pump', [(c.mesh(tol=.09) - [cyl(18, 60, (0, 0, -50), lab='shaft 18')], 'alu_cast'), (tub(19, 15, 44, (lq[0], lq[1], -80), 'z'), 'steel_zinc'), (hexa(24, 12, tuple(hp - hd * 12), tuple(hd)), 'steel')], SA, mot='eng', src='P/M', pg=[557, 558]); part('eng.psswitch', 'Pressure switch of the power steering pump', [(hexa(19, 7, (-14, 53.6, -50), 'y') + cyl(13, 5, (-14, 60, -50), 'y', c=.6), 'steel'), (cyl(12, 11, (-14, 64.9, -50), 'y', c=1), 'plastic_black')], SA, mot='eng', src='P/E', pg=[557], note='Tells the engine computer when the steering needs power, so the idle speed can be raised. Its place on the pump is estimated.'); part('eng.psshaft', 'Power steering pump shaft', cyl(17.9, 66, (0, 0, -46), c=1), SA, 'steel_polished', mot='ps')
        for k, a in enumerate((30, 120, 210, 300)): bolt('FB8x55', (36 * cosd(a), 36 * sind(a), -96), 'z', (18, 21), SA, 'eng', n='Power steering pump body bolt', pg=558)
    rotor_pulley(DP, 18, 18, Y2, x, z, 'Power steering pump pulley', 'eng.pspulley', 'ps', spokes=6, pg=[557]); bolt('NH14', (x, Y2 - 8, z), 'y', (54, 63), SA, 'ps', n='Power steering pulley nut')
    y = Y2 + 9 + 40; b = Cast((90, -262, 120), (236, -106, 262), 1.7); b.box(14, 58, 66, (107, -143, 178), 5).cap((113, -152, 196), (134, -178, 218), 27, k=10).cap((134, -178, 218), (144, -183, 230), 26, k=10).cyl(27, 23, (144, -196, 232), 'y', r=2, k=5).cap((113, -152, 162), (132, -172, 156), 23, k=10).cyl(24, 17, (137, -186, 156), 'y', r=2, k=6)
    part('eng.psbracket', 'Power steering pump bracket', main_part(b.mesh(tol=.12).cut('-x', -103.8) - [cyl(76, 100, (x, -284.5, z), 'y'), box(30, 40, 34, (144, -214.6, 232)), box(30, 40, 30, (137, -204.2, 156))] - [cyl(10.4, 60, (90, yy, zz), 'x', lab='M10') for yy, zz in ((-160, 176), (-126, 176))] - [cyl(8.8, 40, (144, -196, 232), 'y', lab='pivot M10'), cyl(8.8, 40, (137, -186, 156), 'y', lab='M10')]), SA, 'iron_cast', mot='eng', src='E', pg=[557]); bolt('SB10x60', (144, -236.2, 232), 'y', (44, 60), SA, 'eng', n='Power steering pump pivot bolt A', pg=59); bolt('FB10x35', (137, -204.2, 156), 'y', (38, 51), SA, 'eng', n='Power steering pump lock bolt B', pg=59); bolt('FB10x35', [(114.2, -160, 176), (114.2, -126, 176)], '-x', (38, 51), SA, 'eng', n='Power steering bracket bolt', pg=557)


def compressor():
    x, z = AC; F = frame('-y', 'x', (x, Y2 + 9, z)); S_ = 'Air conditioning/Compressor'
    with place(F):
        c = Cast((-84, -72, -196), (76, 76, -26), 1.8); c.cyl(106, 60, (0, 0, -92), r=6).cyl(118, 74, (0, 0, -166), r=6, k=4).cyl(108, 20, (0, 0, -184), r=6, k=3).box(60, 40, 56, (0, 52, -150), 8, k=8)
        for a in range(54, 414, 72): c.cyl(17, 130, (56 * cosd(a), 56 * sind(a), -172), r=3, k=5)
        for yy, zz in ((-50, -46), (-50, -150), (50, -46), (50, -150)): c.cap((-76, yy, zz), (-54, yy, zz), 24, k=5).cap((-56, yy * .92, zz), (-22, yy * .7, zz), 18, k=9)
        part('ac.compressor', 'A/C compressor', c.mesh(tol=.13).cut('-x', 66.5) - [cyl(9, 30, (-72, yy, zz), 'x', lab='M8 mounting') for yy, zz in ((-50, -46), (-50, -150), (50, -46), (50, -150))] - [cyl(19, 24, (-46, yy, zz), 'x') for yy, zz in ((-50, -46), (-50, -150), (50, -46), (50, -150))] - [cyl(28, 60, (0, 0, -60), lab='shaft')], S_, 'alu_cast', mot='eng', src='P', pg=[911], note='Only if the car has air conditioning.')
        part('ac.clutch', 'A/C compressor clutch plate', rev([(0, 6), (12, 6), (12, 14), (46, 14), (48, 11), (48, 9), (14, 9), (14, 0), (0, 0)]).at(0, 0, 10.6) - [cyl(12, 30, (32 * cosd(a), 32 * sind(a), 10)) for a in range(0, 360, 60)], S_, 'steel_zinc', mot='eng', pg=[918]); part('ac.coil', 'A/C clutch coil', tub(86, 48, 23.4, (0, 0, -31.3)), S_, 'paint_black', mot='eng')
    v = vpulley(DK_, 4, 20, 0); s = rev([(DK_ / 2 - 7, 2)] + v + [(DK_ / 2 - 7, 20), (20, 20), (20, 14), (DK_ / 2 - 9, 14)], log=False); part('ac.pulley', 'A/C compressor pulley', s, S_, 'paint_black', at=frame('-y', 'x', (x, Y2 + 10, z)), mot='ac', src='P')
    yb = [(-160, 30), (-100, 30), (-160, 116), (-100, 116)]; ye = [(-234, -6), (-234, 94), (-130, -6), (-130, 94)]  # bolts to the block, bolts of the compressor
    c = Cast((84, -254, -26), (122, -78, 140), 1.6); c.box(20, 104, 108, (108, YF + 60, 74), 6).box(20, 72, 104, (108, -212, 44), 6, k=5).box(20, 64, 40, (108, -132, 6), 6, k=5)
    for yy, zz in yb + ye: c.cyl(27, 16, (102, yy, zz), 'x', r=2, k=5)
    c.box(40, 30, 40, (110, -130, 74), 6, sub=True, k=4).box(40, 26, 44, (110, -210, 44), 6, sub=True, k=4)
    part('ac.bracket', 'A/C compressor bracket', c.mesh(tol=.1).cut('-x', -104.1).cut('x', 117.4) - [cyl(10.4, 60, (90, yy, zz), 'x', lab='M10') for yy, zz in yb] - [cyl(18.5, 20, (113, yy, zz), 'x') for yy, zz in yb] - [cyl(6.8, 40, (90, yy, zz), 'x', lab='M8x1.25') for yy, zz in ye] - box(10.2, 14, 220, (108.6, -186, 60)), S_, 'iron_cast', mot='eng', src='E', pg=[83], note='Shape estimated. The dipstick tube runs in the groove on the block side.'); bolt('FB10x30', [(113, yy, zz) for yy, zz in yb], '-x', (38, 51), S_, 'eng', n='A/C bracket bolt', pg=83); bolt('FB8x35', [(184 - 46, yy, zz) for yy, zz in ye], '-x', (19, 25), S_, 'eng', n='A/C compressor bolt', pg=911)


STAY = (-14., 25.)  # hole of the alternator stay, from its lock bolt
ZP3 = 311.; MS3 = [(101., -430.5), (147., -429.5)]; MC3 = (190., -428.)  # No.3 mount, car frame: height of the pad, the two upright studs (measured on photos of the owner's car), bolt through pad and brace (manual p. 62)
MB3 = [(-24, 240), (24, 240), (0, 268)]  # brace on the head, inside the belt loop


def mount3():
    """engine side of the No.3 mount (manual p. 62, 79, 83): casting on the rear corner of the block with a pad outside the belt covers, two upright studs, brace to the belt end of the head"""
    import layout as L_
    S_ = 'Engine/Engine mounts'; q = lambda *p: A(*L_.v2e(*p)); up, fw = unit(q(0, 0, 1) - q(0, 0, 0)), unit(q(1, 0, 0) - q(0, 0, 0)); e = A(ALT[0] - STAY[0], Y1 + 13, ALT[1] + 70 + STAY[1]); yb = (-172, -134, -96); zb = 188.
    c = Cast((-184, -314, 168), (12, -76, 244), 1.7); c.box(128, 42, 15, tuple(q(144, -428, ZP3 - 7.4)), 6, a=tuple(up), x=tuple(fw))  # pad
    c.cap(tuple(q(106, -424, ZP3 - 11)), (-161, -248, 209), 22, 27, k=9).cap((-161, -248, 209), (-141, -190, 200), 27, 27, k=7).cap((-141, -190, 200), (-118, -170, zb), 26, 26, k=9).cap((-138, -186, 199), (-117, -100, zb), 20, 20, k=9)
    c.box(13, 104, 27, (-110.5, -134, zb), 5, k=8).cap(tuple(q(150, -428, ZP3 - 12)), (-150, -262, 208), 13, 17, k=8)
    c.cyl(23, 26, tuple(e + A(0, .2, 0)), 'y', r=1.5).cap(tuple(e + A(0, 15, 0)), (-159, -238, 206), 21, 24, k=7)
    b = c.mesh(tol=.09) - box(164, 203, 130, (-22.1, -161.5, 206)); b = b - box(300, 200, 60, tuple(q(144, -428, ZP3 + 30)), a=tuple(up), x=tuple(fw)) - [cyl(12.6, 60, (-150, y, zb), 'x', lab='M12') for y in yb] - [cyl(27, 60, (-117.2, y, zb), '-x') for y in yb] - cyl(6.8, 22, tuple(e - A(0, 1, 0)), 'y', lab='M8x1.25') - [cyl(11.8, 40, tuple(q(x, y, ZP3 - 30)), tuple(up), lab='stud M12') for x, y in MS3] - cyl(12.8, 60, tuple(q(*MC3, ZP3 - 40)), tuple(up), lab='M12')
    part('mnt.no3_base', 'No.3 engine mount bracket (engine side)', main_part(b, .02), S_, 'iron_cast', mach=[(tuple(up), float(up @ q(144, -428, ZP3)))], mot='eng', src='M/P', pg=[62, 79, 83], note='Sits on the rear corner of the block at the belt end. Studs measured on photos of your car; the shape below the pad follows the drawing in the manual.')
    bolt('ST12x76', [tuple(q(x, y, ZP3 - 19)) for x, y in MS3], tuple(up), None, S_, 'eng', n='No.3 engine mount stud', pg=62); bolt('FB12x40', [(-117.4, y, zb) for y in yb], 'x', (94, 116), S_, 'eng', n='No.3 engine mount bracket bolt', pg=83)
    c = Cast((-86, -312, 188), (48, -196, 296), 1.5); w = q(*MC3, ZP3 - 15.2); c.cyl(34, 17, tuple(w), tuple(-up), r=2).cap(tuple(w - up * 9), (-28, -266, 226), 17, 20, k=7).cap((-28, -266, 226), (0, -250, 246), 20, 26, k=8).box(24, 56, 42, (0, -229, 250), 5, k=8)
    c.box(76, 13, 56, (0, YF - 6.5, 252), 5, k=6); r = c.mesh(tol=.09).cut('y', YF) - cyl(10.4, 60, tuple(w + up * 5), tuple(-up), lab='M12x1.25') - [cyl(8.6, 60, (x, YF + 5, z), '-y', lab='M8') for x, z in MB3] - [cyl(19, 60, (x, YF - 13.2, z), '-y') for x, z in MB3]
    r = r - box(80, 80, 40, tuple(w + up * 20.05), a=tuple(up), x=tuple(fw)); part('mnt.no3_brace', 'Brace of the No.3 engine mount bracket', main_part(r, .02), S_, 'iron_cast', mach=[((0, 1, 0), YF)], mot='eng', src='M/E', pg=[62], note='Reaches through the belt covers to the head, so it must come off to change the belt. Shape after the drawing in the manual.')
    bolt('FB8x25', [(x, YF - 13.3, z) for x, z in MB3], 'y', (19, 22), S_, 'eng', n='No.3 mount brace bolt', pg=62); bolt('FB12x30', tuple(q(*MC3, ZP3 + .05)), tuple(-up), (67, 93), S_, 'eng', n='No.3 mount bracket and brace bolt', pg=62)


if __name__ == '__main__':
    import sys, time, preview; t = time.time(); build(); xt = solve(); print('tensioner x', round(xt, 2), 'belt', round(plen(path(xt, 170.)), 2)); print('built', len(REG.parts), 'parts', len(REG.bolts), 'bolts', round(time.time() - t, 1), 's'); tot = {}
    for p in REG.parts: tot[p['geo']] = sum(s.m.num_tri() for s, _ in p['bodies'])
    print(sorted(tot.items(), key=lambda x: -x[1])[:10], sum(tot.values())); o = sys.argv[1]; hide = ('eng.tcover', )
    preview.show(REG.parts, [(-60, 20), (-90, 5)], o, REG.bolts, cols=2, size=(900, 640)); preview.show([p for p in REG.parts if not p['geo'].startswith(hide)], [(-60, 20), (-90, 0)], o.replace('.', '_b.'), REG.bolts, cols=2, size=(900, 640))
