"""Exhaust from manifold to tailpipe, fuel tank, filler, lines and filter.  Vehicle frame."""
from core import *
import layout as L
from m_manifold import EXO
SE, SFT, SFL = 'Exhaust/Pipes and silencers', 'Fuel/Tank', 'Fuel/Lines and filter'
O = A(*L.e2v(*EXO)); D1 = 45.
DN = A(*L.e2d(0, 0, -1)); J1 = A(128, -100, -58); P1 = [tuple(O + DN * 6), tuple(O + DN * 60), (O[0] - 24, O[1], J1[2])]  # short elbow under the shallow end of the oil pan
CAT0, CAT1 = A(-414, -10, -82), A(-682, -8, -62); J2 = A(-800, -8, -54); PS0, PS1 = A(-1080, -26, -46), A(-1480, -54, -42)
J3 = A(-2440, -214, 40); MU0, MU1 = A(-2800, -300, 84), A(-3370, -316, 86); TIP = A(-3530, -378, 77)  # end of the tail pipe on the owner's car (photo from behind, good to about 20 mm; the other measured car had it at -3489, -340, 71)


def ballflange(p, dirn, D=D1, m='steel_exh'):
    """spring loaded ball joint: two flanges, ring gasket, 2 bolts with springs along dirn"""
    F = frame(dirn, 'z', tuple(p)); ov = lambda t, z: S(MF.extrude(CS.batch_hull([CS([circ(76)]), CS([circ(24, 0, -48)]), CS([circ(24, 0, 48)])]), t)).at(0, 0, z) - [cyl(D - 2, 40, (0, 0, z - 10)), cyl(10.6, 40, (0, -48, z - 10)), cyl(10.6, 40, (0, 48, z - 10))]
    fl = [(ov(7, 8).xf(F), m), (ov(7, -15).xf(F), m)]; g = (rev([(27, -8), (34.7, -8), (34.7, 2), (30, 8), (27, 8)], lab='ring gasket 54x69.5')).xf(F); sp = U([spring(3, 17, 26, 5, n=16, k=6).at(0, s * 48, 15) for s in (-1, 1)]).xf(F); return fl, g, sp, F


def perforated(D, L_, n=26, m=9):  # inner tube with real holes (kept light)
    t = tub(D, D - 2.4, L_); return t - [cyl(6, D + 10, (0, 0, L_ * (i + 1) / (m + 1)), (cosd(a), sind(a), 0)) for i in range(m) for a in (0, 60, 120)]


def oval(w, h, L_, r=14, t=1.6):
    """silencer shell: rounded oval w x h x L along z, folded end seams"""
    q = rrect(w, h, min(w, h) * .46); s = ext(q, L_, c=5) - ext(rrect(w - 2 * t, h - 2 * t, min(w, h) * .46 - t), L_ - 14, (0, 0, 7)); sm = [ext([rrect(w + 5, h + 5, min(w, h) * .48), rrect(w - 4, h - 4, min(w, h) * .45)], 7, (0, 0, z)) for z in (0, L_ - 7)]; return U(s, sm)


def hanger(p, ang=0):
    """rubber O-ring type hanger with two holes, p = lower hole"""
    b = CS.batch_hull([CS([circ(28)]), CS([circ(28, 0, 40)])]) - CS([circ(11)]) - CS([circ(11, 0, 40)]); return S(MF.extrude(b, 14)).at(0, 0, -7).xf(frame('x', 'y', tuple(p)) @ R('y', ang))


def tank():
    lo, hi = (-2372, -150, -150), (-1750, 500, 70); c = Cast(lo, hi, 3.2); X0, X1 = -2330., -1790.
    c.ext([(-120, X0, 40), (470, X0, 40), (470, X1, 50), (-60, X1, 60), (-120, X1 + 90, 50)], 92, (0, 0, -136), 'z', x='y', r=26) if False else c.ext([(X0, -120, 40), (X1 - 90, -120, 50), (X1, -60, 60), (X1, 470, 50), (X0, 470, 40)], 92, (0, 0, -136), 'z', x='x', r=26)
    c.ext([(X0 + 110, -96, 40), (X1 - 90, -96, 40), (X1 - 30, -40, 50), (X1 - 30, 440, 50), (X0 + 110, 440, 40)], 96, (0, 0, -50), 'z', x='x', r=26, k=16)
    c.box(700, 34, 14, (-2060, 40, -136), 6, sub=True, k=5).box(700, 34, 14, (-2060, 215, -136), 6, sub=True, k=5)
    for x in (-2180, -1950): c.box(16, 560, 8, (x, 180, 45), 3, k=5)
    c.box(566, 616, 4, (-2060, 175, -46), 1, k=3)
    return c.shell(1.2, tol=.25) - cyl(116, 60, (-2010, 150, 20), lab='pump opening')


def build():
    G = dict(pg=[260, 261], src='M/P')
    # front pipe with bracket
    g3 = [(43 * cosd(a), 43 * sind(a)) for a in (90, 210, 330)]; tri = lambda D, d_: CS.batch_hull([CS([circ(D, x, y)]) for x, y in g3] + [CS([circ(d_)])]); Fe = L.ENGINE @ T(*EXO)
    fl = (S(MF.extrude(tri(26, 66), 10)).at(0, 0, -16) - [cyl(10.8, 40, (x, y, -30)) for x, y in g3] - cyl(43, 40, (0, 0, -30))).xf(Fe); fa, ga, sa, Fj = ballflange(J1, (-1, 0, 0))
    part('exh.front', 'Front exhaust pipe', [(pipe(P1 + [tuple(J1 + A(12, 0, 0))], D1, D1 - 4, 64), 'steel_exh'), (fl, 'steel_exh'), fa[1]], SE, mot='eng', note='Pipe 45 mm (estimated). Short elbow below the gearbox end of the oil pan (manual F2-26/27, photo of the bare engine).', **G)
    with place(Fe):
        part('exh.frontgasket', 'Manifold to front pipe gasket', S(MF.extrude(tri(24, 64) - CS([circ(43)]) - CS.batch_boolean([CS([circ(10.8, x, y)]) for x, y in g3], m3.OpType.Add), 2)).at(0, 0, -6), SE, 'gasket_steel', mot='eng', **G)
        bolt('ST10x44r', [(x, y, 12) for x, y in g3], '-z', None, SE, 'eng', n='Manifold outlet stud'); bolt('N10r', [(x, y, -16) for x, y in g3], 'z', (38, 51), SE, 'eng', n='Front pipe nut (renew)', pg=260)
    bx, bz = L.e2v(115.1, 0, -128.3)[0], L.e2v(115.1, 0, -128.3)[2]  # lower bell housing bolt carries the bracket
    hb = sheet([(-134, J1[2] + 26), (30, J1[2] + 26, 8), (43, J1[2] + 8, 8), (43, bz - 14)], 30, 3, 6, a='x', x='y', p=(bx, 0, 0)) - [cyl(10.8, 40, (bx, 20, bz), 'y', lab='M10')] - [cyl(8.8, 40, (bx, J1[1] + s * 27, J1[2]), 'z') for s in (-1, 1)]
    ub = tor(54, 8, (bx, J1[1], J1[2]), 'x').cut('-z', -J1[2]) if False else (tor(54, 8, (bx, J1[1], J1[2]), 'x') - box(30, 80, 40, (bx, J1[1], J1[2] + 20))) + U([cyl(8, 34, (bx, J1[1] + s * 27, J1[2]), 'z', c=1) for s in (-1, 1)])
    part('exh.bracket', 'Front pipe bracket and U-bolt', hb + ub, SE, 'steel_zinc', mot='eng', **G); bolt('N8', [(bx, J1[1] + s * 27, J1[2] + 29.2) for s in (-1, 1)], '-z', (10, 16), SE, 'eng', n='U-bolt nut, front pipe', pg=261); bolt('N10', (bx, 41.4, bz), 'y', (38, 51), SE, 'eng', n='Front pipe bracket nut', pg=261)
    part('exh.ring1', 'Ball joint gasket 54x69.5', ga, SE, 'gasket_steel', mot='body', src='C', note='Walker 82414: 54 inside, 69.5 outside, 14.5 high.'); part('exh.springs1', 'Ball joint springs', sa, SE, 'steel_spring', mot='body', **G); 
    # local z of the joint frame points backwards (-x): bolts from the front half
    for s in (-1, 1): p = (Fj @ A(0, s * 48, 42, 1))[:3]; bolt('SB10x64r', tuple(p), (1, 0, 0), (38, 51), SE, 'body', n='Ball joint bolt', pg=260)
    # catalytic converter assembly
    u = unit(CAT1 - CAT0); Lc = float(np.linalg.norm(CAT1 - CAT0)); Fc = frame(tuple(u), 'z', tuple(CAT0)); sh = ext(rrect(78, 148, 36), Lc - 70, (0, 0, 35), c=2) - ext(rrect(75, 145, 34.5), Lc - 90, (0, 0, 45)); cn = [S(rings([np.c_[(D1 / 2) * np.cos(t := np.linspace(0, 2 * pi, 40, endpoint=False)), (D1 / 2) * np.sin(t), t * 0 + z0], np.c_[np.sign(np.cos(t)) * 38 * np.abs(np.cos(t)) ** .75, np.sign(np.sin(t)) * 73 * np.abs(np.sin(t)) ** .75, t * 0 + z1]])) for z0, z1 in ((0, 38), (Lc, Lc - 38))]
    fb, gb, sb, Fk = ballflange(J2, (-1, 0, 0)); part('exh.cat', 'Catalytic converter with pipes', [(U(sh, cn).xf(Fc), 'steel_exh'), (pipe([tuple(J1 - A(12, 0, 0)), (40, -78, -86), (-150, -36, -101), (-290, -16, -99), tuple(CAT0 + u * 2)], D1, D1 - 4, 80) + pipe([tuple(CAT1 - u * 2), tuple(J2 + A(12, 0, 0))], D1, D1 - 4), 'steel_exh'), fa[0], fb[1]], SE, mot='body', **G)
    hc = ext(rrect(73, 143, 33.5), 128, (0, 0, 60)); part('exh.monolith', 'Catalyst monolith (ceramic honeycomb)', hc - [box(1.6, 134 - abs(i) * 10, 9, (i * 4.4, 0, 187)) for i in range(-7, 8)] - [box(66, 1.6, 9, (0, i * 4.4, 187)) for i in range(-14, 15)], SE, 'ceramic_cat', at=Fc, mot='body', src='E')
    sld = Cast((-660, -120, -40), (-350, 100, 10), 3.0); sld.ext([(-100, -34), (-92, -10, 26), (80, -10, 26), (88, -34), (88, -60), (-100, -60)], 270, (-642, -4, -14), 'x', x='y', r=4) if False else None
    part('exh.catshield', 'Heat insulator above the catalyst', sweep(np.array([(-100, -5), (-80, 0), (80, 0), (100, -5), (99.6, -6.4), (79.8, -1.4), (-79.8, -1.4), (-99.6, -6.4)])[:, ::-1], np.array([[-400, -10, 50], [-550, -10, 50], [-700, -10, 50]], float), up=(0, 0, 1)) + U([tub(16, 6.6, 12, (x, -10 + s * 91, 45.4)) for x in (-430, -670) for s in (-1, 1)]) - [cyl(6.6, 30, (x, -10 + s * 91, 30)) for x in (-430, -670) for s in (-1, 1)], SE, 'steel_alum', mot='body', **G); bolt('FB6x16', [(x, -10 + s * 91, 44.6) for x in (-430, -670) for s in (-1, 1)], 'z', (7.9, 10.7), SE, n='Heat insulator bolt'); part('exh.ring2', 'Rear ball joint gasket', gb, SE, 'gasket_steel', mot='body', src='C'); part('exh.springs2', 'Rear ball joint springs', sb, SE, 'steel_spring', mot='body', **G)
    for s in (-1, 1): p = (Fk @ A(0, s * 48, 42, 1))[:3]; bolt('SB10x64r', tuple(p), (1, 0, 0), (38, 51), SE, 'body', n='Ball joint bolt, rear', pg=260)
    # presilencer and centre pipe
    u = unit(PS1 - PS0); Lp = float(np.linalg.norm(PS1 - PS0)); Fp = frame(tuple(u), 'z', tuple(PS0)); rte = [tuple(PS1 - u * 8), (-1610, -92, -44), (-1760, -188, -46), (-2120, -212, -44), (-2330, -214, 24), tuple(J3 + A(10, 0, 0))]
    f2 = lambda x, m: S(MF.extrude(CS.batch_hull([CS([circ(70)]), CS([circ(24, 0, -44)]), CS([circ(24, 0, 44)])]), 9)).xf(frame('x', 'y', (x, J3[1], J3[2]))) - [cyl(D1 - 3, 40, (x - 15, J3[1], J3[2]), 'x')] - [cyl(10.6, 40, (x - 15, J3[1], J3[2] + s * 44), 'x') for s in (-1, 1)]
    part('exh.centre', 'Centre pipe with presilencer', [(oval(96, 168, Lp).xf(Fp) - [cyl(D1 - 1, 60, (0, 0, -20)).xf(Fp), cyl(D1 - 1, 60, (0, 0, Lp - 40)).xf(Fp)], 'steel_exh'), (pipe([tuple(J2 - A(12, 0, 0)), tuple(PS0 + u * 8)], D1, D1 - 4) + pipe(rte, D1, D1 - 4, 90), 'steel_exh'), fb[0], (f2(J3[0] + 1, 0), 'steel_exh')], SE, mot='body', note='Presilencer box about 400 x 168 x 96; overall length per catalogue 1740 mm (Walker 23145).', src='C/P', pg=[260, 261]); part('exh.centre_in', 'Presilencer inner tube', perforated(46, Lp - 25.4).at(0, 0, 12.7).xf(Fp), SE, 'steel_exh', mot='body', src='E')
    part('exh.gasket3', 'Main silencer gasket', S(MF.extrude(CS.batch_hull([CS([circ(66)]), CS([circ(22, 0, -44)]), CS([circ(22, 0, 44)])]) - CS([circ(44)]) - CS([circ(10.6, 0, 44)]) - CS([circ(10.6, 0, -44)]), 2)).xf(frame('x', 'y', (J3[0] - 1, J3[1], J3[2]))), SE, 'gasket_steel', mot='body', **G); bolt('FB10x36r', [(J3[0] + 10, J3[1], J3[2] + s * 44) for s in (-1, 1)], '-x', (43, 60), SE, 'body', n='Main silencer flange bolt', pg=260); bolt('N10r', [(J3[0] - 10.2, J3[1], J3[2] + s * 44) for s in (-1, 1)], 'x', (43, 60), SE, 'body', n='Main silencer flange nut', pg=260)
    # main silencer, longitudinal at the right rear
    u = unit(MU1 - MU0); Lm = 570.; Fm = frame(tuple(u), 'z', tuple(MU0)); inl = [tuple(J3 - A(10, 0, 0)), (-2540, -222, 52), (-2660, -262, 70), (-2745, -298, 84), tuple(MU0 + u * 8)]; te = A(-3424, -364, 78); tl = [tuple(MU1 - u * 8 + A(0, -20, -8)), (-3396, -352, 78), tuple(te + unit(TIP - te) * 14)]; ut = unit(TIP - te); Lt = float(np.linalg.norm(TIP - te))
    part('exh.main', 'Main silencer with tail pipe', [(oval(140, 198, Lm).xf(Fm) - [cyl(D1 - 1, 60, (0, 0, -20)).xf(Fm)], 'steel_exh'), (pipe(inl, D1, D1 - 4, 80) + f2(J3[0] - 11, 0), 'steel_exh'), (pipe(tl, 40, 36.4, 40) + (rev([(20, 0), (22, 0), (32, 14), (32, Lt - .6), (31.4, Lt), (30, Lt), (30, 15), (20, 3)], tuple(te), tuple(ut), log=False)), 'steel_exh')], SE, mot='body', src='C/P', pg=[260, 261], note='Length 590 mm with seams (Walker 23038). Right of the spare wheel well, along the car.')
    for z in (190., 380.): part(f'exh.baffle{int(z)}', 'Silencer baffle', (ext(rrect(136, 194, 62), 1.4) - [cyl(46, 9, (x, y, -4)) for x, y in ((0, 40), (0, -44))]).at(0, 0, z).xf(Fm), SE, 'steel_exh', mot='body', src='E')
    part('exh.main_in', 'Silencer inner pipes', (perforated(46, 420, m=14).at(0, 40, 6) + perforated(46, 420, m=14).at(0, -44, 144)).xf(Fm), SE, 'steel_exh', mot='body', src='E')
    for n, p in enumerate(((-1240, 78, -22), (-2380, -262, 40), (-3010, -424, 66), (-3345, -196, 60))):
        p = A(*p); part(f'exh.hanger{n + 1}', 'Exhaust rubber hanger', [(hanger(tuple(p)), 'rubber')], SE, mot='body', **G); tgt = [(-1240, 26, -42), (-2380, -230, 34), (-3010, -394, 66), (-3345, -226, 62)][n]; part(f'exh.hook{n + 1}', 'Hanger hooks', pipe([(p[0] - 14, p[1], p[2]), (p[0] + 16, p[1], p[2]), tuple(tgt)], 9, Rb=9) + pipe([(p[0] + 14, p[1], p[2] + 40), (p[0] - 16, p[1], p[2] + 40), (p[0] - 16, p[1], p[2] + (66 if n != 1 else 58))], 9, Rb=9), SE, 'steel_zinc', mot='body', **G)
    # ---- fuel tank
    F = dict(pg=[246, 248, 249], src='P/E')
    with place(T(0, -30, 8)):
        part('fuel.tank', 'Fuel tank 55 l', tank() + tub(146, 106, 4, (-2010, 150, 42)) + tub(40, 36, 108, (-2208, 330, 26), '-x') + tub(10.8, 8, 128, (-2208, 390, 36), '-x'), SFT, 'paint_black', mot='body', note='Capacity 55 l (catalogue). Outline estimated from underbody photos.', **F)
        for n, y in ((1, 40), (2, 215)): part(f'fuel.strap{n}', 'Fuel tank strap', sheet([(-2349, 79, 4), (-2347, -132, 26), (-1776, -132, 26), (-1764, 70, 4)], 30, 2, 24, a='-y', x='x', p=(0, y, 0)) + (box(32, 30, 3, (-2333, y, 80.2)) - cyl(10.6, 20, (-2331, y, 70))) + (box(40, 30, 3, (-1781, y, 71)) - cyl(10.6, 20, (-1784, y, 62))), SFT, 'steel_zinc', mot='body', **F); part(f'fuel.strapboss{n}', 'Tank strap spacer on the floor', tub(22, 10.8, 13, (-1784, y, 72.6)), SFT, 'steel_zinc', mot='body', **F); bolt('FB10x20', (-2331, y, 78.6), 'z', (44, 60), SFT, 'body', n='Fuel tank strap bolt', pg=248); bolt('FB10x30', (-1784, y, 69.4), 'z', (44, 60), SFT, 'body', n='Fuel tank strap bolt', pg=248)
        part('fuel.pump', 'Fuel pump and level sender', [(cyl(134, 3, (-2010, 150, 46)) + cyl(40, 24, (-2010, 150, 46), c=2) + pipe([(-1990, 150, 48), (-1990, 150, 74), (-1920, 150, 78)], 8, Rb=10) + pipe([(-2030, 170, 48), (-2030, 170, 72), (-1920, 172, 74)], 8, Rb=10), 'steel_zinc'), (cyl(38, 104, (-2010, 150, -90), c=2), 'steel_polished'), (box(60, 60, 16, (-2010, 150, -98), 8) + tub(62, 38, 6, (-2010, 150, 2)) + U([cyl(5, 44, (-2010 + s_ * 26, 150, 2.5)) for s_ in (-1, 1)]), 'plastic_white'), (box(40, 26, 14, (-2030, 126, 58), 3), 'plastic_black')], SFT, mot='body', **F); bolt('SC5x12', [(-2010 + 61 * cosd(a), 150 + 61 * sind(a), 49) for a in range(30, 360, 60)], '-z', (1.1, 1.6), SFT, 'body', n='Fuel pump flange screw', pg=250)
    FD = A(*L.FILL); FX = unit(A(*L.FILLX)); fil = [(-2318, 300, 34), (-2352, 300, 36), (-2396, 304, 66), (-2470, 318, 108), (-2600, 332, 118), (-2760, 352, 104), (-2880, 420, 60), (-2950, 540, 44), (-2992, 650, 108), (-2976, 706, 250), (-2900, 722, 390), tuple(FD - FX * 34 - A(10, 0, 0)), tuple(FD - FX * 6), tuple(FD + FX * 4)]
    part('fuel.filler', 'Fuel filler pipe', [(pipe(route('fuel.filler', fil, 40, 3, 3), 40, 36, sp=True), 'paint_black'), (tub(47, 40.4, 56, (-2290, 300, 34), '-x'), 'rubber'), (tub(50, 47.2, 9, (-2296, 300, 34), '-x') + tub(50, 47.2, 9, (-2331, 300, 34), '-x'), 'steel_zinc'), (tub(74, 40.4, 6, tuple(FD - FX * 6), tuple(FX)), 'rubber'), (cyl(62, 18, tuple(FD), tuple(FX), c=3) + box(40, 9, 9, tuple(FD + FX * 21), a=tuple(FX), x='x'), 'plastic_black')], SFT, mot='body', src='E', pg=[246, 248], note='Route behind the left rear wheel up to the fuel door is an estimate; the position of the door was measured on photos.')
    part('fuel.breather', 'Filler breather hose', pipe(route('fuel.breather', [(-2318, 360, 44), (-2350, 362, 48), (-2440, 360, 118), (-2600, 376, 128), (-2780, 402, 104), (-2900, 476, 60), (-2984, 580, 60), (-3020, 656, 140), (-3000, 690, 280), (-2930, 700, 400), tuple(FD - FX * 40 - A(44, 6, 0)), tuple(FD - FX * 34 - A(29.5, 8, 0))], 16), 16, 11, sp=True), SFT, 'rubber', mot='body', src='E', pg=[246])
    fw = L.fw; FU = A(*L.FU); up = lambda z, y, d=14: (fw(z) + d, y, z)
    for i, (n, y0, y1, zt) in enumerate((('supply', 120, 260, 262), ('return', 142, 276, 262), ('vapour', 160, 292, 262))): part(f'fuel.line_{n}', f'Fuel line, {n}', pipe([(-1920, y0, 86), (-1757, y1, 84), (-1757, y1, -66), (fw(-66) + 14, y1, -66), up(zt - 60, y1 - 22), up(zt, y1 - 28)], 8, 6, Rb=22), SFL, 'steel_zinc', mot='body', src='E', pg=[247])
    fp = A(fw(300) + 40, 96, 300); FF = frame(tuple(FU), 'y', tuple(fp)); FB_ = frame(tuple(FU), tuple(unit(A(1, 0, -.352))), tuple(fp)); part('fuel.filter', 'High-pressure fuel filter', [((rev([(0, 0), (22, 0, 5), (27, 8), (27, 104), (22, 112, 5), (0, 112)]) + cyl(9, 26, (0, 0, 110)) + cyl(9, 26, (0, 0, 2), '-z')).xf(FF), 'paint_black'), ((tub(60, 54.4, 26, (0, 0, 40)) + box(9, 34, 26, (0, 0, 53)).at(-31, 0, 0) - cyl(54.4, 60, (0, 0, 20)) + (box(2.5, 96, 26, (-35.9, 0, 53)) - [cyl(7, 20, (-45, q, 53), 'x', lab='M6') for q in (-38, 38)])).xf(FB_), 'steel_zinc')], SFL, mot='body', src='M/P', pg=[251, 252], note='On the firewall, left of the throttle body. Release the fuel pressure first.'); bolt('N6', [tuple((FB_ @ A(-34.6, q, 53, 1))[:3]) for q in (-38, 38)], tuple(-FB_[:3, 0]), (7.9, 10.7), SFL, n='Fuel filter bracket nut', pg=251)
    ft, fb = fp + FU * 134, fp - FU * 22; NW = unit(A(-1, 0, .352))
    part('fuel.hose0', 'Fuel hose, line to filter', pipe(route('fuel.hose0', [up(252, 232), up(276, 232), (fw(290) + 24, 214, 296), (fw(262) + 36, 140, 262), tuple(fb - FU * 26), tuple(fb - FU * 8), tuple(fb + FU * 10)], 13), 14, 9, sp=True), SFL, 'rubber', mot='body', src='E', pg=[251])
    rl = A(-133.9, 0, 353.4); e_ = lambda *q: tuple(L.e2v(*q)); rr = A(*L.e2v(rl[0] - 23, -154, rl[2] + 3 - 26)); YE = A(0, 1, 0); DZ = A(*L.e2d(0, 0, -1))
    part('fuel.hose1', 'Fuel hose, filter to rail', pipe(route('fuel.hose1', [tuple(ft - FU * 14), tuple(ft + FU * 8), tuple(ft + A(16, 8, 34)), (-110, 128, 432), (-20, 148, 350), (50, 152, 338), (84, 128, 352), e_(-148, 236, 300), e_(-140.2, 206, 308.6), e_(-139.4, 185, 311)], 13), 14, 9.2, sp=True), SFL, 'rubber', mot='body', src='E', pg=[251])
    with place(L.ENGINE): part('fuel.railend', 'Fuel rail inlet pipe', pipe([(-133.9, 153.5, 344.2), (-133.9, 153.5, 326), (-137, 166, 314), (-140, 203, 309)], 9, 6, Rb=9), 'Fuel/Injection', 'steel_zinc', mot='eng', src='P', pg=[253])
    RP = [(-160, -64, 374), (-160, 176, 374), (-150, 196, 374), (-148, 210, 374)]
    with place(L.ENGINE): part('fuel.returnpipe', 'Fuel return pipe above the rail', pipe(RP, 8, 6, Rb=16) + tub(9.4, 8, 3, (-160, -56, 374), 'y'), 'Fuel/Injection', 'steel_zinc', mot='eng', src='P', pg=[253])
    r0, r1 = A(*L.e2v(*RP[0])), A(*L.e2v(*RP[-1])); rd1 = unit(A(*L.e2d(*(A(*RP[-1]) - A(*RP[-2])))))
    part('fuel.hose3', 'Fuel return hose, regulator to pipe', pipe(route('fuel.hose3', [tuple(rr - DZ * 6), tuple(rr + DZ * 12), e_(-190, -170, 322), e_(-196, -140, 352), e_(-170, -100, 374), tuple(r0 - YE * 8), tuple(r0 + YE * 20)], 13), 14, 9.2, sp=True), SFL, 'rubber', mot='eng', src='P', pg=[253])
    part('fuel.hose2', 'Fuel return hose, pipe to line', pipe(route('fuel.hose2', [tuple(r1 - rd1 * 18), tuple(r1 + rd1 * 4), tuple(r1 + rd1 * 26), (90, 122, 440), (72, 148, 400), (36, 172, 366), (-20, 200, 330), (-110, 226, 300), (fw(290) + 40, 250, 296), up(276, 248), up(252, 248)], 12), 13, 9.2, sp=True), SFL, 'rubber', mot='body', src='E', pg=[251])
    # fuel tank vapour: line on the firewall, purge valve, nipple on the intake chamber
    pv = A(fw(420) + 30, -20, 420); vn = A(*L.e2v(-245, 154, 439)); vd_ = unit(A(*L.e2d(-12, -7, 17)))
    part('ele.sol_purge', 'Purge solenoid valve (fuel tank vapour)', [(cyl(26, 40, tuple(pv - FU * 20), tuple(FU), c=2) + cyl(8, 20, tuple(pv - FU * 38), tuple(FU)) + cyl(8, 20, tuple(pv + FU * 18), tuple(FU)) + box(20, 16, 18, tuple(pv + A(18, 0, 0)), 2), 'plastic_black'), (ext([rrect(22, 34, 4)], 2.5, tuple(A(fw(420), -20, 420) + unit(A(1, 0, -.352)) * .2), tuple(unit(A(1, 0, -.352))), x=tuple(FU)) + cyl(12, 18, tuple(A(fw(420), -20, 420) + unit(A(1, 0, -.352)) * 1), tuple(unit(A(1, 0, -.352)))), 'steel_zinc')], SFL, mot='body', src='M/E', pg=[11], note='Position on the firewall is an estimate.')
    part('fuel.hose4', 'Vapour hose, line to purge valve', pipe(route('fuel.hose4', [up(246, 264), up(268, 264), (fw(256) + 46, 236, 252), (fw(226) + 30, 140, 222), (fw(240) + 24, 40, 240), (fw(320) + 24, -14, 320), tuple(pv - FU * 48), tuple(pv - FU * 24)], 10), 11.4, 7.6, sp=True), SFL, 'rubber', mot='body', src='E')
    part('fuel.hose5', 'Vapour hose, purge valve to intake chamber', pipe(route('fuel.hose5', [tuple(pv + FU * 24), tuple(pv + FU * 46), (fw(500) + 46, -16, 506), (-110, -4, 564), tuple(vn + vd_ * 32), tuple(vn + vd_ * 6), tuple(vn - vd_ * 12)], 9), 10.4, 6.2, sp=True), SFL, 'rubber', mot='body', src='P', pg=[241])

if __name__ == '__main__':
    import time; t = time.time(); build(); print(len(REG.parts), len(REG.bolts), round(time.time() - t, 1))
