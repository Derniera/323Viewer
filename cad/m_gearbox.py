"""5-speed transaxle (F25M-R), clutch and release system.  Engine frame; Y() = distance from the bell face."""
from core import *
from dims import d
from bellgeo import *
from m_bottom import YR, MB
SG, SGI, SGD, SCL = 'Gearbox/Housing', 'Gearbox/Gears and shafts', 'Gearbox/Differential', 'Clutch/Clutch'
Y = lambda q: YR + q
IN, OU, DF = (0., 0.), (-47.3, -54.3), (-165., -95.); AO, AF_ = 72., 124.4; YD = 100.; NO1X, NO1Z, NO2X = -158., 41., 149.
CRZ = -165.
FKD = (cosd(22.5), 0., sind(22.5)); SLR = 194.; FKP = 52.  # clutch fork: direction, radius of the release cylinder, radius of the pivot
fkp = lambda r, q, t=0.: A(FKD[0] * r - FKD[2] * t, Y(q), FKD[2] * r + FKD[0] * t)  # point at radius r, depth q, t sideways
RI = (-37.4, 20.1)  # meshes with the 12T input gear (42.5 mm) and the 38T sleeve gear (75 mm)
GR = {1: (12, 41, 2.25), 2: (19, 35, 2.25), 3: (31, 40, 1.75), 4: (37, 34, 1.75), 5: (41, 30, 1.75)}; FD = (19, 78, 2.25)
ST_ = {1: (157, 19), 2: (212, 18), 3: (235, 16), 4: (287, 16), 5: (333, 15)}  # start, width
def ax_at(P, q): return (P[0], Y(q), P[1])


def housings():
    lo, hi = (-300, YR - 2, -215), (212, Y(335), 232); h = 2.4; c = Cast(lo, hi, h); v = Cast(lo, hi, h)
    f = [(x, z, 14) for x, z in BELL]; c.ext(f, 13, (0, Y(0), 0), 'y', x='-x', r=2) if False else c.ext([(x, -z, r) for x, z, r in f], 13, (0, Y(0), 0), 'y', x='x', r=2)
    c.ext([(x * .965, -z * .965, 20) for x, z in BELL], 55, (0, Y(4), 0), 'y', x='x', r=9, k=3)
    c.cyl(330, 74, (0, Y(40), 0), 'y', d2=236, r=8, k=18); c.cyl(236, 46, (0, Y(108), 0), 'y', d2=196, r=8, k=10)
    v.ext([(x * .9, -z * .9, 22) for x, z in BELL], 60, (0, Y(-10), 0), 'y', x='x', r=8); v.cyl(306, 80, (0, Y(30), 0), 'y', d2=212, r=8, k=10); v.cyl(214, 22, (0, Y(98), 0), 'y', d2=196, r=8, k=6)
    # gear case
    cs = [(IN, 66), (OU, 72)]
    for P, r in cs: c.cyl(2 * r, 214, ax_at(P, 114), 'y', r=10, k=20)
    c.cyl(228, 88, ax_at(DF, 82), 'y', r=16, k=22); c.cyl(138, 158, ax_at(DF, 14), 'y', r=5, k=20); c.cyl(104, 40, ax_at(DF, 160), 'y', r=4, k=14)
    c.cap(ax_at(OU, 150), ax_at(DF, 132), 112, 112, k=20); c.cyl(84, 74, ax_at(RI, 146), 'y', r=8, k=14)
    c.ext([(-128, 64), (74, 64), (80, 20), (60, 6), (-128, 6)], 13, (0, Y(146), 0), 'y', x='x', r=3, k=8) if False else None
    for P, r in ((IN, 82), (OU, 88), (DF, 126)): c.cyl(2 * r, 13, ax_at(P, 146), 'y', r=3, k=26)
    for P, r in cs: c.cyl(2 * r + 22, 10, ax_at(P, 318), 'y', r=3, k=14)
    for a in range(20, 380, 40): c.box(5, 180, 24, (66 * cosd(a), Y(235), 66 * sind(a)), 2, k=6, x=(cosd(a), 0, sind(a))) if -40 < a - 90 < 110 else None
    for a in (-60, -20, 25, 70, 115): c.box(64, 96, 6, (118 * cosd(a), Y(78), 118 * sind(a)), 2, k=6, a=(-sind(a), 0, cosd(a)), x=(cosd(a), 0, sind(a)))
    c.box(120, 62, 16, (14, Y(270), 64), 4, k=8)  # pad for the no.4 mount
    for y, z in ((Y(39), NO1Z), (Y(84), NO1Z), (Y(61.5), NO1Z + 32)): c.cyl(30, 64, (-98, y, z), '-x', r=2, k=12)
    for x, z in STB: c.cyl(28, 34, (x, Y(0), z), 'y', r=3, k=9)
    for q in (49, 109):
        for z in (-87, -51): c.cyl(24, 80, (72, Y(q), z), 'x', r=2, k=10)
    c.cyl(36, 24, (-92, Y(158), -148), 'y', r=2, k=8); c.cyl(34, 40, (-200, Y(136), 0), 'z', r=2, k=8); c.cap((-196, Y(140), -140), (-250, Y(148), CRZ), 60, 46, k=16)
    c.cyl(46, 47, tuple(fkp(SLR, 14)), 'y', r=4, k=5, sub=True)
    for t in (-33, 33): c.cap(tuple(fkp(166, 46, t * .94)), tuple(fkp(SLR, 51, t)), 24, 20, k=6).cyl(21, 21, tuple(fkp(SLR, 40, t)), 'y', r=2, k=4)
    # cavity of the gear case
    for P, r in cs: v.cyl(2 * r - 12, 212, ax_at(P, 121), 'y', r=8, k=12)
    v.cyl(70, 60, ax_at(RI, 153), 'y', r=5, k=5); v.cyl(216, 68, ax_at(DF, 90), 'y', r=12, k=12); v.cyl(112, 116, ax_at(DF, 34), 'y', r=4, k=10); v.cyl(124, 92, ax_at(DF, 64), 'y', r=4, k=6); v.cyl(82, 50, ax_at(DF, 140), 'y', r=3, k=6); v.cap(ax_at(OU, 150), ax_at(DF, 132), 98, 98, k=10)
    w = Cast(lo, hi, h); w.box(420, 11, 400, (0, Y(121.9), 0), 3); w2 = Cast(lo, hi, h); w2.cyl(240, 24, (0, Y(104), 0), 'y', r=2); w.D = np.maximum(w.D, w2.D); v.cutby(w, 2)
    for P, D in ((IN, 74), (OU, 86)): 
        t = Cast(lo, hi, h); t.cyl(D, 22, ax_at(P, 117 if P == IN else 100), 'y', r=2); v.cutby(t, 3); t = Cast(lo, hi, h); t.cyl(D + 6, 30, ax_at(P, 304.6), 'y', r=2); v.cutby(t, 3)
    w3 = Cast(lo, hi, h); w3.box(300, 11, 300, (-20, Y(321.5), -30), 3); v.cutby(w3, 2)  # end wall that carries the bearings
    c.cutby(v); b = c.mesh(tol=.24).cut('-y', -YR).cut('y', Y(327))
    X = [cyl(66, 300, ax_at(IN, 90), 'y', lab='input shaft bore') & box(400, 60, 400, (0, Y(126), 0)), cyl(28, 60, ax_at(IN, 95), 'y'), cyl(62, 24, ax_at(IN, 304), 'y', lab='bearing seat 62'), cyl(72, 21, ax_at(OU, 98), 'y', lab='bearing seat 72'), cyl(72, 24, ax_at(OU, 304), 'y', lab='bearing seat 72'), cyl(80, 26, ax_at(DF, 28), 'y', lab='diff bearing 80'), cyl(80, 26, ax_at(DF, 148), 'y', lab='diff bearing 80'), cyl(56, 60, ax_at(DF, -2), 'y', lab='seal seat 56'), cyl(56, 60, ax_at(DF, 160), 'y', lab='seal seat 56')]
    X += [cyl(12.6, 60, (x, YR - 1, z), 'y', lab='M12 to engine') for x, z in BOLT_H] + [cyl(10.6, 60, (x, YR - 1, z), 'y', lab='M10 to engine') for x, z in BOLT_L] + [cyl(26, 60, (x, Y(17), z), 'y') for x, z in BOLT_H] + [cyl(22, 60, (x, Y(17), z), 'y') for x, z in BOLT_L]
    X += [cyl(8.8, 26, (14 + a, Y(270) + e, 74), '-z', lab='M10x1.25 no.4 mount') for a, e in M4] + [cyl(78, 80, (-99.2, Y(-5), 112.5), 'y', lab='starter opening')] + [cyl(8.8, 30, (x, Y(-1), z), 'y', lab='M10x1.25 starter') for x, z in STB] + [cyl(64, 40, ax_at(OU, 104), 'y') & box(400, 34, 400, (0, Y(117), 0)), cyl(214, 12.6, ax_at(DF, 116.5), 'y'), cyl(70, 3.7, ax_at(IN, 112.8), 'y')] + [cyl(20, 70, (-290, Y(148), CRZ), 'x', lab='change rod bore'), cyl(30, 40, (-280.6, Y(148), CRZ), '-x')] + [cyl(17.5, 50, (-92, Y(190), -148), '-y', lab='filler M18'), cyl(40, 20, (-92, Y(181), -148), 'y')] + [cyl(20, 60, (-200, Y(136), 42), '-z', lab='speed sensor')] + [ext(slot(54, 34)[0], 60, tuple(fkp(100, 104)), FKD, x='y'), box(70, 48, 40, tuple(fkp(150, 104)), a=FKD, x='y')] + [cyl(6.8, 26, tuple(fkp(SLR, 62, t)), '-y', lab='M8x1.25 release cylinder') for t in (-33, 33)] + [box(80, 120, 60, tuple(fkp(SLR, 61 + 60)), a='y', x=FKD)] + [cyl(18, 30, (-118, Y(134), -190), 'z', lab='drain M18')]
    X += [cyl(10.8, 28, (NO1X - 1, y, z), 'x', lab='M12x1.25 no.1 mount') for y, z in ((Y(39), NO1Z), (Y(84), NO1Z), (Y(61.5), NO1Z + 32))] + [cyl(8.8, 26, (NO2X + 1, Y(q), z), '-x', lab='M10x1.25 no.2 mount') for q in (49, 109) for z in (-87, -51)] + [box(60, 110, 84, (NO1X - 30, Y(62), NO1Z + 14)), box(60, 120, 80, (NO2X + 30, Y(79), -69))]
    b = b - X; return b.cut('y', Y(152)), b.cut('-y', -Y(152))


M4 = [(-44, -20), (-44, 20), (44, -20), (44, 20)]
SPL = [(cosd(a) * r + P[0], sind(a) * r + P[1]) for P, r, al in ((IN, 76, (5, 50, 95, 140)), (OU, 82, (-75, -30)), (DF, 119, (100, 140, 180, 220, 260, 300))) for a in al]


def bearing(di, D, w): return [(tub(D, D - (D - di) * .3, w, c=.8) + tub(di + (D - di) * .3, di, w, c=.8), 'steel_polished'), (tub(di + (D - di) * .7 - 1, di + (D - di) * .3 + 1, w * .5, (0, 0, w * .25)), 'steel_dark')]


def synchro(D, dh, w):
    sl = tub(D, D - 13, w * .52, (0, 0, w * .24)) - tor(D + 1, 6.4, (0, 0, w / 2)) - box(0, 0, 0) if False else tub(D, D - 13, w * .52, (0, 0, w * .24)) - tub(D + 2, D - 5, 7, (0, 0, w / 2 - 3.5)); hb = tub(D - 13.4, dh, w * .42, (0, 0, w * .29)) - [box(9, D, w, (0, 0, w / 2)).rot('z', a) - cyl(D - 26, w * 2, (0, 0, -w / 2)) for a in (0, 60, 120)]
    return sl, hb, tub(D - 13.8, D - 26, w * .2, (0, 0, w * .02)) + tub(D - 13.8, D - 26, w * .2, (0, 0, w * .78))


def build():
    ch, tc = housings(); pg = [397, 399, 400]
    import layout as L_; sb_ = [A(*L_.v2e(*L_.mv(*p))) for p in ((137.6, 61.3, 229.2), (42., 61.3, 170.8))]; n1 = A(*L_.v2e(*L_.mv(*(A(6.5, 101, 142.1) + A(.985, 0, -.174) * 13.3)))); BOSS_ = U([cyl(26, 53, tuple(p), 'y', c=1) - cyl(8.6, 40, tuple(p - A(0, 1, 0)), 'y', lab='M10x1.25 starter') for p in sb_]) + (cyl(28, 17, tuple(n1), 'x', c=1) - cyl(10.8, 30, tuple(n1 - A(1, 0, 0)), 'x', lab='M12x1.25'))  # bosses for starter and rear mount
    part('gbx.bell', 'Clutch housing', ch + BOSS_, SG, 'alu_cast', mach=[((0, -1, 0), -YR), ((0, 1, 0), Y(152))], mot='eng', src='P', pg=pg, note='Flange outline and bolt positions traced from a photo of the same gearbox type (about ±3 mm). Compare with your part before drilling an adapter.'); part('gbx.case', 'Transaxle case', tc, SG, 'alu_cast', mach=[((0, -1, 0), -Y(152)), ((0, 1, 0), Y(327)), ((0, 0, 1), 72)], mot='eng', src='P', pg=pg)
    e = Cast((-150, Y(322), -150), (90, Y(402), 90), 2.0); e.cyl(144, 57, ax_at(IN, 327), 'y', r=14, k=14).cyl(140, 44, ax_at(OU, 327), 'y', r=14, k=16); i = e.copy(); i.D = i.D + 1.6; f = Cast((-150, Y(322), -150), (90, Y(402), 90), 2.0); f.cyl(154, 5, ax_at(IN, 327), 'y', r=1, k=10).cyl(166, 5, ax_at(OU, 327), 'y', r=1, k=10)
    cv = (e.mesh(tol=.12) + f.mesh(tol=.1)) - [i.mesh(tol=.14), box(400, 20, 400, (0, Y(317.2), 0)), cyl(140.6, 12, ax_at(IN, 321), 'y'), cyl(136.6, 12, ax_at(OU, 321), 'y')]; EC = [(cosd(a) * r + P[0], sind(a) * r + P[1]) for P, r, al in ((IN, 72, (-10, 35, 80, 125)), (OU, 78, (185, 230, 275, 320))) for a in al]
    part('gbx.endcover', 'Rear cover (5th gear)', cv - [cyl(6.8, 30, (x, Y(320), z), 'y') for x, z in EC], SG, 'paint_black', mot='eng', src='P', pg=[397]); bolt('FB6x14', [(x, Y(332), z) for x, z in EC], '-y', (7.9, 10.7), SG, 'eng', n='Rear cover bolt')
    bolt('FB12x55', [(x, Y(17), z) for x, z in BOLT_H], '-y', (64, 89), SG, 'eng', n='Gearbox to engine bolt (upper)', pg=399); bolt('FB10x45', [(x, Y(17), z) for x, z in BOLT_L], '-y', (38, 51), SG, 'eng', n='Gearbox to engine bolt (lower)', pg=399); bolt('FB8x45', (SPL[1][0], Y(163.98), SPL[1][1]), '-y', (19, 25), SG, 'eng', n='Case bolt (with clutch pipe bracket)'); bolt('FB8x40', [(x, Y(159), z) for x, z in SPL[:1] + SPL[2:]], '-y', (19, 25), SG, 'eng', n='Case bolt')
    bolt('PL18x14', (-92, Y(181.05), -148), '-y', (40, 58), SG, 'eng', n='Gearbox oil level / filler plug', pg=395); bolt('PL18x14', (-118, Y(134), -211), 'z', (40, 58), SG, 'eng', n='Gearbox drain plug', pg=395)
    # shafts and gears; local z = +y direction
    f = lambda P, q: frame('y', 'x', ax_at(P, q))
    b = {g: math.degrees(math.acos(mn * (z1 + z2) / 2 / AO)) for g, (z1, z2, mn) in GR.items()}; bf = math.degrees(math.acos(FD[2] * sum(FD) / 2 / AF_))
    ang = math.degrees(math.atan2(-(OU[1] - IN[1]), OU[0] - IN[0]))  # direction input->output in the local x,y (y_local = -z)
    def mesh(z1, ph1, z2, a):  # phase of gear 2 for a contact in direction a (deg) seen from gear 1
        f1 = ((a - ph1) / (360 / z1)) % 1; return a + 180 - (.5 - f1) * 360 / z2
    s = rev([(0, 25), (7.5, 25), (7.5, 46), (10, 48), (10, 84), (11.5, 86), (11.5, 118), (15, 118), (15, 138), (19, 139), (19, 149), (13.8, 153), (13.8, 179), (12.5, 181), (12.5, 212.6), (18, 213), (18, 214), (17.5, 233), (17.5, 304), (15, 305), (15, 328), (13, 329), (13, 379), (0, 380)], lab='input shaft') + spline_teeth(20, 22, 19.6, 42, (0, 0, 44)).at(0, 0, 0)
    for g in (1, 2): z1, z2, mn = GR[g]; y0, w = ST_[g]; s = s + gear(z1, mn, w, b[g], (0, 0, y0), hand=-1, ph=0, x=.38 if g == 1 else .15)
    s = s + gear(12, 2.5, 18, 0, (0, 0, 183), x=.38); part('gbx.input', 'Input (primary) shaft with 1st, 2nd and reverse gears', s, SGI, 'steel_gear', at=frame('y', 'x', (0, YR, 0)), mot='gin', src='C/P', note='Clutch splines 20 teeth x 22 mm (catalogue). Axial gear positions from a cross-section drawing.')
    o = rev([(0, 100), (17, 100), (17, 116), (22, 117), (22, 152), (20, 154), (20, 212), (19, 232), (19, 304), (17.5, 305), (17.5, 326), (15, 327), (15, 352), (0, 353)], lab='output shaft'); o = o + gear(FD[0], FD[2], 33, bf, (0, 0, 118), hand=1, ph=0)
    for g in (3, 4, 5): z1, z2, mn = GR[g]; y0, w = ST_[g]; o = o + gear(z2, mn, w, b[g], (0, 0, y0), hand=1, ph=mesh(z1, 0, z2, ang))
    part('gbx.output', 'Output (secondary) shaft with 3rd, 4th, 5th gears and final drive pinion', o, SGI, 'steel_gear', at=frame('y', 'x', ax_at(OU, 0)), mot='gout', src='P')
    for g, P, m in ((1, OU, 'g1'), (2, OU, 'g2'), (3, IN, 'g3'), (4, IN, 'g4'), (5, IN, 'g5')):
        z1, z2, mn = GR[g]; y0, w = ST_[g]; z = z2 if g < 3 else z1; D = {1: 40, 2: 40, 3: 35, 4: 35, 5: 26}[g]
        G = gear(z, mn, w, b[g], x={1: -.38, 2: -.15}.get(g, 0), ha=.86 if g == 1 else 1., hand=1 if g < 3 else -1, ph=mesh(z1, 0, z2, ang) if g < 3 else 0) - cyl(D, 60, (0, 0, -10), lab='gear bore'); dr = {1: 60, 2: 60, 3: 54, 4: 54, 5: 48}[g]
        dg = {1: 5, 2: 3.4, 3: 5, 4: 3.4, 5: 2.2}[g]; G = G + (tub(dr, D, dg, (0, 0, w)) if g in (1, 3, 5) else tub(dr, D, dg, (0, 0, -dg)))
        if w > 14 and z * mn > 60: G = G - [tub(z * mn * 1.02 - 14, D + 20, 4.5, (0, 0, w - 4.4 if g not in (1, 3, 5) else -.1))]
        part(f'gbx.gear{g}', f'{ {1: "1st", 2: "2nd", 3: "3rd", 4: "4th", 5: "5th"}[g]} gear ({z} teeth, runs on the shaft)', G, SGI, 'steel_gear', at=f(P, y0), mot=m, src='C', note=f'Ratio {z2}/{z1} = {z2 / z1:.3f}')
    for n, P, q, D, m, m2 in (('12', OU, 181, 84, 'gout', 'sl12'), ('34', IN, 256, 74, 'gin', 'sl34'), ('5', IN, 350, 66, 'gin', 'sl5')):
        sl, hb, rg = synchro(D, 40.1 if n == '12' else 35 if n == '34' else 26, 28 if n != '5' else 23)
        if n == '12': sl = (gear(38, 2.5, 13, 0, (0, 0, 8)) - cyl(71, 40, (0, 0, -5))) - tub(110, 82, 5.5, (0, 0, 8.2)) * 1 if False else gear(38, 2.5, 13, 0, (0, 0, 8), x=.3, ph=mesh(22, mesh(12, 0, 22, math.degrees(math.atan2(-(RI[1] - IN[1]), RI[0] - IN[0]))), 38, math.degrees(math.atan2(-(OU[1] - RI[1]), OU[0] - RI[0])))) - cyl(71, 40, (0, 0, -5))
        part(f'gbx.sleeve{n}', f'Synchronizer sleeve {n[0]}-{n[1]}' + (' with reverse gear' if n == '12' else '') if len(n) > 1 else 'Synchronizer sleeve 5th', sl, SGI, 'steel', at=f(P, q), mot=[m2] if False else m2); part(f'gbx.hub{n}', 'Synchronizer hub', hb, SGI, 'steel_dark', at=f(P, q), mot=m); part(f'gbx.rings{n}', 'Synchronizer rings', rg, SGI, 'brass', at=f(P, q), mot=m)
    ri = RI; ari = math.degrees(math.atan2(-(ri[1] - IN[1]), ri[0] - IN[0])); part('gbx.revidler', 'Reverse idler gear', gear(22, 2.5, 10, x=-.38, ha=.84, ph=mesh(12, 0, 22, ari)) - cyl(16, 40, (0, 0, -5)), SGI, 'steel_gear', at=f(ri, 201.7), mot='rev', note='Slides 12 mm to engage reverse.'); part('gbx.revshaft', 'Reverse idler shaft', cyl(15.9, 64, (0, 0, 0), c=1), SGI, 'steel_polished', at=f(ri, 156), mot='eng')
    for k, (P, q, a, D, w, m) in enumerate(((IN, 119, 30, 62, 17, 'gin'), (IN, 305, 30, 62, 18, 'gin'), (OU, 99, 34, 72, 17, 'gout'), (OU, 305, 35, 72, 19, 'gout'), (DF, 36, 45, 80, 18, 'diff'), (DF, 149, 45, 80, 18, 'diff'))): part(f'gbx.brg{k}', 'Taper roller bearing', bearing(a, D, w), SGI if k < 4 else SGD, at=f(P, q), mot='eng', src='E', note='Bearing size estimated from the drawing.')
    # differential
    adf = math.degrees(math.atan2(-(DF[1] - OU[1]), DF[0] - OU[0])); tw = math.degrees(math.tan(math.radians(bf)) * 1.5 / (FD[1] * FD[2] / math.cos(math.radians(bf)) / 2)); cr = gear(FD[1], FD[2], 30, bf, hand=-1, ph=mesh(FD[0], 0, FD[1], adf) - tw) - cyl(150, 60, (0, 0, -10)); w_ = tub(156, 118, 9, (0, 0, 16)) - [cyl(10.2, 40, (66 * cosd(a), 66 * sind(a), 5)) for a in range(0, 360, 45)]
    part('gbx.crown', f'Final drive ring gear (78 teeth)', cr + w_, SGD, 'steel_gear', at=f(DF, 119.5), mot='diff', src='C', note='Final drive 78/19 = 4.105'); bolt('HB10x24b', [(DF[0] + 66 * cosd(a), Y(144.5), DF[1] - 66 * sind(a)) for a in range(0, 360, 45)], '-y', (69, 83), SGD, 'diff', n='Ring gear bolt')
    dc = rev([(22.5, 36), (22.5, 56), (30, 58), (52, 70, 6), (57, 84), (57, 124), (75, 125), (75, 135), (52, 135), (44, 142, 4), (30, 148), (22.5, 150), (22.5, 168), (14, 168), (14, 140), (42, 128), (46, 118), (46, 84), (42, 72), (14, 60), (14, 36)], lab='diff case') - [cyl(16, 140, (-70, 0, YD), 'x')] - [ext(slot(56, 46)[0], 160, (0, -80, YD), 'y', x='z')]
    part('gbx.diffcase', 'Differential case', dc, SGD, 'iron_mach', at=frame('y', 'x', ax_at(DF, 0)), mot='diff'); part('gbx.diffpin', 'Pinion shaft', cyl(15.9, 114, (-57, 0, YD), 'x', c=.6), SGD, 'steel_polished', at=frame('y', 'x', ax_at(DF, 0)), mot='diff')
    def bevel(z, r1, r2, h, bore): q = involute(z, 2 * r1 / z, 0, 22, .9, 1.1, 4); return S(MF.extrude(CS([q]), h, 0, 0, (r2 / r1, r2 / r1))) + cyl(r1 * 1.05, 5, (0, 0, -4.5)) - cyl(bore, 60, (0, 0, -20))
    for k, a in enumerate((1, -1)): part(f'gbx.diffpinion{k + 1}', 'Differential pinion', bevel(10, 17, 10.5, 12, 16), SGD, 'steel_gear', at=frame('y', 'x', ax_at(DF, 0)) @ frame((-a, 0, 0), None, (a * 36, 0, YD)), mot='diff'); part(f'gbx.sidegear{k + 1}', 'Differential side gear', bevel(14, 24, 15, 11, 25.5), SGD, 'steel_gear', at=f(DF, YD) @ frame((0, 0, -a), None, (0, 0, a * 27)), mot='diff')
    for k, (q, a) in enumerate(((3, 1), (182, 1))): part(f'gbx.diffseal{k + 1}', 'Drive shaft oil seal', tub(56, 40, 9) + tub(44, 35, 2.5, (0, 0, 4)), SGD, 'rubber_brown', at=f(DF, q), mot='eng')
    # clutch.  flywheel friction face at crank flange + 28
    y0 = MB[4] + 11.8 + 24 + 28 - 3 - YR; Fc = frame('y', 'x', (0, Y(y0), 0))
    with place(Fc):
        fa = tub(200, 126, 3.4) - [box(3, 220, 1.4, (0, 0, 0)).rot('z', a) for a in range(0, 180, 12)]; ds = [(fa + fa.at(0, 0, 4.8), 'clutch_lining'), (tub(190, 60, 1.4, (0, 0, 3.4)) + tub(76, 30, 2.2, (0, 0, .6)) + tub(76, 30, 2.2, (0, 0, 8.2)) + (cyl(34, 26, (0, 0, -8)) - spline_teeth(20, 22.4, 20, 60, (0, 0, -20))), 'steel_zinc'), (U([spring(3.4, 13, 24, 6, n=14, k=6).xf(frame((-sind(a), cosd(a), 0), 'z', (27 * cosd(a) + 12 * sind(a), 27 * sind(a) - 12 * cosd(a), 4.8))) for a in range(0, 360, 60)]), 'steel_spring')]
        part('clu.disc', 'Clutch disc 200 mm', ds, SCL, mot='gin', src='C', pg=[389], dims=['clutch_d'], note='200 mm, 20 splines x 22 mm (catalogue for BA 1.8 16V: LuK 620 3159 00). Rivet depth limit 0.3 mm.')
        pp = tub(206, 124, 14, (0, 0, 8.3)) + U([box(26, 14, 14, (106 * cosd(a), 106 * sind(a), 15.3)).rot('z', 0) for a in ()] or [cyl(16, 14, (101 * cosd(a), 101 * sind(a), 8.3)) for a in (90, 210, 330)]) + tor(176, 5, (0, 0, 23)); part('clu.plate', 'Pressure plate', pp, SCL, 'iron_mach', mot='crank', src='C', pg=[389])
        cvr = rev([(130, 3.1), (130, 5.9), (113, 5.9), (109, 31, 5), (76, 39, 4), (72, 39), (72, 36.4), (76, 36.4), (106, 29), (110, 3.1)], lab='cover') - [cyl(9, 40, (121 * cosd(a), 121 * sind(a), -10), lab='M8 clutch cover') for a in range(30, 390, 60)] - [ext(slot(30, 40)[0], 60, (118 * cosd(a), 118 * sind(a), 0), 'z', x=(-sind(a), cosd(a), 0)) for a in (0, 60, 120, 180, 240, 300)][:0]; part('clu.cover', 'Clutch cover', cvr, SCL, 'paint_black', mot='crank', src='C', pg=[389], note='Bolt circle 242 mm from the flywheel (estimated), mounted diameter 258.5 mm (catalogue).')
        bolt('FB8x18', [(121 * cosd(a), 121 * sind(a), 5.9) for a in range(30, 390, 60)], '-z', (18, 26), SCL, 'crank', n='Clutch cover bolt', pg=389)
        dph = rev([(92, 25.5), (74, 30), (22, 41), (17.5, 43), (17.5, 45.2), (22, 43.4), (74, 32.4), (92, 28)], lab='diaphragm') - [U([box(60, 1.8, 60, (45, 0, 40)), cyl(8, 60, (72, 0, 10))]).rot('z', a) for a in range(0, 360, 20)]; part('clu.diaphragm', 'Diaphragm spring', dph, SCL, 'steel_spring', mot='crank', flex=('crkrl', [(0, 0, 0), (0, 0, 1)], (70., 24., 'radial'))); part('clu.fulcrum', 'Fulcrum rings', tor(154, 4, (0, 0, 27.4)) + tor(154, 4, (0, 0, 34.5)), SCL, 'steel', mot='crank')
        part('clu.bearing', 'Clutch release bearing', [(tub(56, 38.2, 7, (0, 0, 44.4), c=1) + tub(44, 32, 5, (0, 0, 45.4)), 'steel_polished'), (tub(46, 30.2, 7, (0, 0, 58.4)) + tub(38, 30.2, 8.4, (0, 0, 51)) + (cyl(68, 3.4, (0, 0, 51.6)) & box(72, 26, 9, (0, 0, 53))) - cyl(30.2, 60, (0, 0, 40)), 'steel_zinc')], SCL, mot='rlb', src='E', pg=[392, 393])
    part('clu.guide', 'Release bearing guide (input shaft cover)', rev([(12.4, 0), (15, 0), (15, 42.7), (34, 43), (34, 46), (12.4, 46)], lab='guide tube') + [ext(slot(26, 13, 34 * cosd(a), 34 * sind(a), a)[0], 3, (0, 0, 43)) for a in (15, 255)][0] + ext(slot(26, 13, 34 * cosd(255), 34 * sind(255), 255)[0], 3, (0, 0, 43)) - [cyl(6.8, 20, (40 * cosd(a), 40 * sind(a), 35)) for a in (15, 255)] , SCL, 'steel', at=frame('y', 'x', (0, Y(70), 0)), mot='eng'); part('gbx.inseal', 'Input shaft oil seal', tub(40, 24, 2.6), SGI, 'rubber_brown', at=frame('y', 'x', (0, Y(116.2), 0)), mot='eng'); bolt('FB6x14', [(40 * cosd(a), Y(112.8), -40 * sind(a)) for a in (15, 255)], 'y', (7.9, 10.7), SCL, 'eng', n='Guide sleeve bolt')
    q0 = y0 + 55.2  # fork plate just behind the ears of the bearing
    fk = ext(prof([(-13, -31, 6), (-13, 31, 6), (16, 31, 14), (44, 15, 12), (150, 9, 20), (206, 9, 9), (206, -9, 9), (150, -9, 20), (44, -15, 12), (16, -31, 14)])[0], 3.2) - cyl(43, 30, (0, 0, -10)) - box(60, 43, 30, (-30, 0, 0)) - box(26, 80, 9, (-20, 0, 6.8)) + ext(prof([(26, -9, 4), (26, 9, 4), (196, 5, 4), (196, -5, 4)])[0], 6.4) - sph(13.4, (FKP, 0, 7)) - sph(11, (SLR, 0, -2.6))
    part('clu.fork', 'Clutch release fork', fk, SCL, 'steel_zinc', at=frame('y', FKD, (0, Y(q0), 0)), mot='fork', pg=[389, 392, 393], src='M/E', note='Rocks on the ball stud: the release cylinder pushes the outer end towards the gearbox, the inner end pushes the bearing towards the engine.'); part('clu.pivot', 'Fork pivot ball stud', cyl(10, 116.4 - q0 - 7, (0, 0, 0)) + cyl(16, 4, (0, 0, .4)) + sph(13, (0, 0, 116.4 - q0 - 7)), SCL, 'steel', at=frame('-y', None, tuple(fkp(FKP, 116.4))), mot='eng', src='E')
    part('clu.boot', 'Fork dust boot', ext([rrect(66, 44, 14), rrect(38, 24, 7)], 5, (0, 0, 8.2), c=1) + ext([rrect(52.6, 32.8, 14), rrect(38, 24, 7)], 9, (0, 0, 0)) + ext([rrect(46, 32, 9), rrect(38, 24, 7)], 16, (0, 0, 12)) + ext([rrect(46, 32, 9), rrect(9, 21, 3, 1.2, 0)], 3, (0, 0, 27)), SCL, 'rubber', at=frame(FKD, 'y', tuple(fkp(122, 104))), mot='eng', src='M/E', pg=[389])
    S0 = lambda q, t=0., r=0.: tuple(fkp(SLR + r, q, t)); rc = Cast(tuple(fkp(SLR, 10) - A(66, 0, 66)), tuple(fkp(SLR, 78) + A(66, 0, 66)), 1.2); rc.cyl(36, 52, S0(18), 'y', r=4)
    rc.ext([(-33, -10, 10), (33, -10, 10), (33, 10, 10), (-33, 10, 10)], 9, S0(61.4), 'y', x=(-FKD[2], 0, FKD[0]), r=2, k=6).cyl(18, 24, S0(27, 0, 8), FKD, r=2, k=5).cyl(14, 22, S0(30, 8, 2), (-FKD[2], 0, FKD[0]), r=2, k=4)
    part('clu.slave', 'Clutch release cylinder', [(rc.mesh(tol=.08) - [cyl(20.6, 60, S0(24), 'y', lab='bore'), cyl(8.6, 26, S0(27, 0, 12), FKD, lab='M10x1.0 hose'), cyl(5, 20, S0(30, 16, 2), (-FKD[2], 0, FKD[0]))] - [cyl(9, 60, S0(50, t), 'y', lab='M8') for t in (-33, 33)], 'iron_raw'), (rev([(18, 0), (18.4, 4), (14, 8), (17.6, 11), (13, 15), (16, 18), (10, 22), (4.8, 24), (4.8, 21), (12.6, 14.6), (13, 10), (12, 6), (15.6, 2.4), (15.6, 0)], S0(70.4), 'y'), 'rubber')], SCL, mot='eng', src='M/E', pg=[386, 387, 389], note='Bolted to the engine side of the fork window (manual H-7); exact position estimated.')
    part('clu.slaverod', 'Release cylinder piston and push rod', cyl(20.4, 20, S0(46), 'y', c=1) + cyl(9, q0 - 2.6 - 64, S0(64), 'y') + sph(10.6, S0(q0 - 2.6)), SCL, 'steel', mot='slv', src='E'); part('clu.bleeder', 'Clutch bleeder screw', cyl(7, 12, S0(30, 30, 2), (-FKD[2], 0, FKD[0])) + hexa(8, 6, S0(30, 30, 2), (-FKD[2], 0, FKD[0])) + cyl(4.8, 14, S0(30, 17, 2), (-FKD[2], 0, FKD[0])), SCL, 'steel_zinc', mot='eng', tq=[6, 8], pg=[387])
    bolt('FB8x25', [S0(70.5, t) for t in (-33, 33)], '-y', (19, 25), SCL, 'eng', n='Clutch release cylinder bolt', pg=386)
    # external parts
    vs = [(cyl(30, 22, (0, 0, 0), c=1) + cyl(18, 26, (0, 0, -26)), 'plastic_black'), (box(26, 14, 16, (14, 0, 16)), 'plastic_black')]; part('gbx.vss', 'Vehicle speed sensor', vs, SG, at=T(-200, Y(136), 40), mot='eng'); part('gbx.revswitch', 'Reversing light switch', [(hexa(22, 9) + cyl(14, 10, (0, 0, -9)), 'steel_zinc'), (cyl(16, 16, (0, 0, 9), c=1) + pipe([(0, 0, 24), (0, 0, 44), (30, 0, 70)], 6, sp=True), 'rubber')], SG, at=frame('z', None, (36, Y(196), 62)), mot='eng', src='P', tq=[20, 29])
    part('gbx.selector', 'Change rod and boot', [(cyl(19, 74, (-246, Y(148), CRZ), '-x', c=1), 'steel_polished'), (rev([(9.8, 0), (22, 0), (22, 4)] + [(q, 4 + 2.0 * i) for i in range(12) for q in ((13,) if i % 2 else (20,))] + [(12, 28), (9.8, 28)], (-281.4, Y(148), CRZ), '-x'), 'rubber')], SG, mot='eng', src='P', pg=[397]); part('gbx.changejoint', 'Change rod joint', box(22, 26, 26, (-321, Y(148), CRZ), 4) + ext(slot(66, 20, 23, 0)[0], 11, (-321, Y(148) - 5.5, CRZ), 'y', x=(.174, 0, -.985)) - cyl(8.4, 60, (-313, Y(148) - 30, CRZ - 45.3), 'y'), SG, 'steel_zinc', mot='eng', pg=[397]); bolt('FB8x35', (-313, Y(148) + 5.6, CRZ - 45.3), '-y', (16, 22), SG, 'eng', n='Control rod joint bolt', pg=397)


if __name__ == '__main__':
    import sys, time, preview; t = time.time(); build(); print('built', len(REG.parts), 'parts', len(REG.bolts), 'bolts', round(time.time() - t, 1), 's'); tot = {}
    for p in REG.parts: tot[p['geo']] = sum(s.m.num_tri() for s, _ in p['bodies'])
    print(sorted(tot.items(), key=lambda x: -x[1])[:10], sum(tot.values())); o = sys.argv[1]
    preview.show(REG.parts, [(-90, 5), (60, 30), (200, 20)], o, REG.bolts, size=(700, 600)); preview.show([p for p in REG.parts if p['id'] not in ('gbx.bell', 'gbx.case', 'gbx.endcover')], [(60, 30), (0, 0), (240, 40)], o.replace('.', '_b.'), [], size=(700, 560)); preview.show(REG.parts, [(0, 0), (90, 90)], o.replace('.', '_c.'), [], clip=((1, 0, 0), 0), cols=2, size=(800, 600))
