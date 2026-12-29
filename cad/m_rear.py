"""Rear suspension (strut, two lateral links, trailing link), hubs, disc brakes, handbrake cables.  Vehicle frame."""
from core import *
from dims import d
import layout as L
from m_front import disc, boot
SS, SK, SL, SB, SX = 'Rear suspension/Strut', 'Rear suspension/Spindle and hub', 'Rear suspension/Links', 'Brakes/Rear brake', 'Rear suspension/Crossmember'
X0 = L.XR; SC = A(X0 - 4, 574., 72.); VB = 41.; ZS = unit(L.R_TOP - SC); LS = float(np.linalg.norm(L.R_TOP - SC)); HY = L.RHUB
XB = {1: X0 + 88., -1: X0 - 88.}; ZL, YL = L.R_LO_F[2], L.R_LO_F[1]


def sF(z=0): F = np.eye(4); x = unit(A(1, 0, 0) - ZS * ZS[0]); F[:3, 0], F[:3, 1], F[:3, 2], F[:3, 3] = x, np.cross(ZS, x), ZS, SC + ZS * z; return F


def spindle():
    c = Cast((X0 - 128, 575, -140), (X0 + 156, 716, 150), 1.7); v = unit(np.cross(ZS, (1, 0, 0))); v = v * np.sign(v[1])
    c.cyl(92, 34, (X0, 668, 0), 'y', r=5).box(54, 26, 86, tuple(SC + v * VB), 5, a=ZS, x='x', k=8).cap((X0, 684, 16), tuple(SC + v * (VB + 4) - ZS * 34), 54, 40, k=14)
    c.cap((X0, 684, -20), (X0, YL + 14, ZL + 6), 52, 44, k=14).cyl(38, 118, (X0 - 59, YL, ZL), 'x', r=3, k=9).cap((X0 + 18, 676, -6), (X0 + 72, 632, -28), 38, 32, k=12).cap((X0 + 72, 632, -28), tuple(L.R_TR + A(0, 34, 6)), 32, 32, k=6).cyl(38, 24, tuple(L.R_TR + A(0, 20, 0)), 'y', r=3, k=8)
    for z in (-34, 50): c.cap((X0 + 30, 684, z * .5), (X0 + 86, 682, z), 24, 16, k=8).cyl(24, 16, (X0 + 92, 676, z), 'y', r=2, k=3)
    b = c.mesh(tol=.1) + rev([(0, 0), (19, 0), (19, 4), (15, 8), (15, 62), (11, 64), (11, 86), (0, 87)], (X0, 700, 0), 'y', lab='spindle')
    return b - [cyl(14.3, 60, tuple(SC + ZS * s * 28 + v * VB + A(-30, 0, 0)), 'x', lab='M14 strut bolt') for s in (-1, 1)] - [cyl(54, 200, tuple(SC - ZS * 100), ZS)] - [cyl(14.4, 140, (X0 - 70, YL, ZL), 'x', lab='long bolt bore 14')] - [cyl(12.6, 60, tuple(L.R_TR + A(0, 12, 0)), 'y', lab='M14 trailing link'), cyl(5, 30, (X0, 790, 0), '-y'), box(120, 60, 60, (X0 + 116, 722, 6))] - [cyl(10.6, 50, (X0 + 92, 660, z), 'y', lab='M10 caliper bracket') for z in (-34, 50)] - [cyl(8.4, 40, (X0 + 34 * cosd(a), 705, 34 * sind(a)), '-y', lab='M10 dust cover') for a in (45, 135, 225, 315)]


def link(i, o, D=26.):
    """lateral link: tube with two bushed eyes, eye axis along x"""
    i, o = np.asarray(i, float), np.asarray(o, float); u = unit(o - i); n = 'x'
    t = pipe([tuple(i + u * 16), tuple(o - u * 18)], D, D - 5, log=False, n=24); e = tub(38, 32, 34, tuple(i - A(17, 0, 0)), n) + tub(44, 37, 38, tuple(o - A(19, 0, 0)), n); b = t + e - [cyl(32, 50, tuple(i - A(25, 0, 0)), n, log=False), cyl(37, 50, tuple(o - A(25, 0, 0)), n, log=False)]
    r = tub(32, 20, 32, tuple(i - A(16, 0, 0)), n) + tub(37, 21, 36, tuple(o - A(18, 0, 0)), n); s = tub(20, 12.4, 40, tuple(i - A(20, 0, 0)), n) + tub(21, 14.4, 42, tuple(o - A(21, 0, 0)), n); return b, r, s


def crossmember():
    lo, hi = (X0 - 150, -540, -100), (X0 + 150, 540, 40); c = Cast(lo, hi, 2.6)
    q = [(X0 + 118, -110, 40), (X0 + 118, 110, 40), (X0 + 92, 250, 60), (X0 + 84, 400, 30), (X0 + 112, 470, 16), (X0 + 112, 524, 22), (X0 + 58, 528, 14), (X0 + 10, 470, 60), (X0 - 40, 470, 50), (X0 - 74, 526, 14), (X0 - 120, 522, 22), (X0 - 120, 466, 16), (X0 - 86, 390, 30), (X0 - 96, 250, 60), (X0 - 126, 110, 40), (X0 - 126, -110, 40)]
    q = q[:-1] + [(X0 - 126, -110, 40)]; right = [(x, -y, r) for x, y, r in q[2:14][::-1]]; pts = q[:14] + [(X0 - 126, 110, 40), (X0 - 126, -110, 40)] + right + [(X0 + 118, -110, 40)]; pts = [q[1]] + q[2:14] + [(X0 - 126, 110, 40), (X0 - 126, -110, 40)] + right + [(X0 + 118, -110, 40)]
    c.ext(pts, 44, (0, 0, -44), 'z', x='x', r=9); 
    for y in (-330, -180, 180, 330): c.cap((X0 - 70, y, 2), (X0 + 60, y, 2), 14, k=5) if abs(y) > 200 else None
    for s in (-1, 1): c.box(120, 100, 40, (X0 + s * 96 - 2, 0, -58), 6, k=8)
    b = c.shell(2.4, tol=.2) - [box(400, 1200, 40, (X0, 0, -44 - 38)) - box(260, 116, 80, (X0, 0, -70))]
    cut = [cyl(12.6, 160, (x, s * y, -90), 'z', lab='M10 body bolt') for x, y in CB for s in (-1, 1)] + [cyl(30, 60, (x, s * y, -70), 'z') for x, y in CB for s in (-1, 1)][:0] + [cyl(28, 60, (X0, s * y, -20), 'z') for y in (250, 90) for s in (-1, 1)]
    for s in (-1, 1): cut += [box(46, 130, 60, (X0 + s * 98, 0, -78))]
    return b - cut


CB = [(X0 + 86, 498), (X0 - 98, 498)]


def build():
    v = unit(np.cross(ZS, (1, 0, 0))); v = v * np.sign(v[1]); PG = dict(pg=[636, 639, 642], lr=True); top = LS - 14
    with place(sF()):
        sg = 1 if sF()[1, 1] > 0 else -1
        part('rsus.strut', 'Rear shock absorber {S}', rev([(0, -58), (23, -58), (24, -56), (24, 150), (20, 154), (11.5, 155), (11.5, 158), (0, 158)], lab='tube'), SS, 'paint_black', mot='R{s}.kn', src='E', **PG); part('rsus.seat_lo', 'Rear lower spring seat {S}', rev([(24, 50), (30, 48), (56, 52), (72, 60), (75, 68), (72.6, 68), (70, 62.4), (55, 54.6), (30, 51), (24, 54)]), SS, 'paint_black', mot='R{s}.kn', **PG)
        part('rsus.rod', 'Rear piston rod {S}', rev([(0, 160), (9, 160), (9, top + 4), (6, top + 6), (6, top + 30), (0, top + 31)], lab='rod 18') + cyl(24, 10, (0, 0, 160)), SS, 'steel_polished', mot='R{s}.st', **PG); H = top - 18 - 66; part('rsus.spring', 'Rear coil spring {S}', spring(11.1, 118, H, 7.0, dead=.9, n=26, k=10).at(0, 0, 66), SS, 'paint_spring', mot='R{s}.sp', src='C', dims=['spring_r_L'], z0=66., H=H, note='Wire 11.1 mm, free length 396 mm (Monroe SP0472).', **PG)
        N = 24; a0, a1 = 172, top - 40; part('rsus.boot', 'Rear dust cover {S}', rev([(25 + (3 if i % 2 else 0), a0 + i * (a1 - a0) / N) for i in range(N + 1)] + [(23.6 + (3 if i % 2 else 0), a0 + i * (a1 - a0) / N) for i in range(N, -1, -1)], log=False), SS, 'rubber', mot='R{s}.st', **PG); part('rsus.bump', 'Rear bound stopper {S}', rev([(9.6, top - 80), (18, top - 80), (22, top - 66), (16, top - 56), (23, top - 44), (16, top - 34), (23, top - 22), (9.6, top - 22)]), SS, 'foam_yellow', mot='R{s}.st', **PG)
        part('rsus.seat_up', 'Rear upper spring seat {S}', rev([(9.5, top - 12), (28, top - 12), (32, top - 18), (68, top - 18), (72, top - 24), (74.5, top - 24), (70, top - 15), (33, top - 15), (29, top - 9), (9.5, top - 9)]), SS, 'paint_black', mot='R{s}.st', **PG); part('rsus.clevis', 'Rear strut bracket {S}', tub(58, 48, 100, (0, 0, -52)), SS, 'paint_black', mot='R{s}.kn', **PG)
    cl = U([ext(prof([(-48, -58, 14), (48, -58, 14), (48, -12, 6), (-48, -12, 6)])[0], 5, tuple(SC + A(s * 29.6 - 2.5, 0, 0)), 'x', x=ZS) for s in (-1, 1)]) - [cyl(14.4, 100, tuple(SC + v * VB + ZS * s * 28 + A(-50, 0, 0)), 'x', lab='M14') for s in (-1, 1)]
    tab = box(5, 40, 60, tuple(SC + A(-30, 12, 66))); part('rsus.ears', 'Rear strut bracket ears {S}', cl + tab, SS, 'paint_black', mot='R{s}.kn', **PG)
    for s in (-1, 1): bolt('FB14x58b', tuple(SC + ZS * s * 28 + v * VB + A(32.2, 0, 0)), '-x', (94, 126), SS, 'R{s}.kn', lr=True, n='Rear strut to spindle bolt {S}', pg=636); bolt('N14b', tuple(SC + ZS * s * 28 + v * VB + A(-32.2, 0, 0)), 'x', (94, 126), SS, 'R{s}.kn', lr=True, n='Rear strut to spindle nut {S}', pg=636)
    T3 = [(56 * cosd(a), 56 * sind(a)) for a in (90, 210, 330)]
    with place(T(*L.R_TOP)):
        mt = S(MF.extrude(CS.batch_hull([CS([circ(32, x, y)]) for x, y in T3] + [CS([circ(92)])]), 4)).at(0, 0, -5) - cyl(50, 30, (0, 0, -20)); part('rsus.mount', 'Rear strut mounting rubber {S}', [(mt - [cyl(9.6, 30, (x, y, -15)) for x, y in T3], 'steel_zinc'), (rev([(8, -22), (38, -18), (38, -5), (26, 2), (8, 4)]), 'rubber'), (tub(16, 12.2, 28, (0, 0, -23)), 'steel')], SS, mot='body', **PG); bolt('ST10x26', [(x, y, 21) for x, y in T3], '-z', None, SS, 'body', lr=True, n='Rear strut mounting stud {S}'); bolt('N10', [(x, y, 1) for x, y in T3], '-z', (47, 62), SS, 'body', lr=True, n='Rear strut mounting nut {S}', pg=636); bolt('NH12', (0, 0, 8), '-z', (55, 67), SS, 'R{s}.st', lr=True, n='Rear piston rod nut {S}', pg=639); part('rsus.cap', 'Rear strut cap {S}', rev([(0, 30), (26, 28, 6), (29, 5), (26.5, 5), (24, 26, 5), (0, 28)]), SS, 'plastic_black', mot='body', **PG)
    # spindle, hub, brake
    P = dict(lr=True, pg=[520, 521]); part('rsus.spindle', 'Rear hub spindle {S}', spindle(), SK, 'iron_cast', mot='R{s}.kn', src='P', note='Shape from manual drawing M-10; dimensions estimated except bolt sizes.', **P); yh = HY - 7
    hb = rev([(24, 0), (61, 0, 2), (61, 10, 2), (38, 13), (37, 52), (27.5, 52), (27.5, 12), (24, 8)], (X0, yh, 0), '-y', lab='rear hub') + tub(54.8, 44, 11, (X0, yh, 0), 'y') - [cyl(12.6, 40, (X0 + 50 * sind(a), yh - 20, 50 * cosd(a)), 'y', lab='hub bolt') for a in range(45, 405, 90)]
    part('rsus.hub', 'Rear wheel hub and bearing {S}', [(hb, 'steel_forged'), (tub(37, 30, 26, (X0, yh - 51, 0), 'y') + tub(37, 30, 24, (X0, yh - 24, 0), 'y'), 'steel_polished'), (U([sph(9, (X0 + 23 * cosd(a), yh - 38, 23 * sind(a))) for a in range(0, 360, 27)][:13]) + U([sph(9, (X0 + 23 * cosd(a), yh - 12, 23 * sind(a))) for a in range(0, 360, 27)][:13]), 'steel_chrome')], SK, mot='R{s}.wh', src='C/E', note='Unit bearing, flange 122 mm (catalogue). Replace the hub as a unit.', **P); part('rsus.hubbolt', 'Rear wheel studs M12x1.5 {S}', U([cyl(12, 40, (X0 + 50 * sind(a), HY - 18, 50 * cosd(a)), 'y', c=1) + cyl(17, 4, (X0 + 50 * sind(a), HY - 22, 50 * cosd(a)), 'y') for a in range(45, 405, 90)]), SK, 'steel_zinc', mot='R{s}.wh', **P)
    part('rsus.absring', 'Rear ABS sensor rotor {S}', tub(86, 74, 10, (X0, yh - 51, 0), 'y') - [box(12, 20, 3.2, (43, 0, 0)).rot('y', a).at(X0, yh - 46, 0) for a in np.arange(0, 360, 360 / 44)], SK, 'steel_zinc', mot='R{s}.wh', **P); bolt('NL20s', (X0, yh + 2, 0), '-y', (177, 235), SK, 'R{s}.wh', lr=True, n='Rear hub nut (new, stake it) {S}', pg=518); part('rsus.hubcap', 'Rear hub grease cap {S}', rev([(18.6, 0), (21.9, 0), (21.9, 6), (19.6, 8), (18, 28, 5), (0, 30), (0, 28.6), (16.8, 26.6, 4), (18.2, 8)], (X0, yh + 3, 0), 'y'), SK, 'steel_zinc', mot='R{s}.wh', **P)
    Fd = frame('y', 'z', (X0, HY, 0)); part('rbrk.disc', 'Rear brake disc 251 x 9 {S}', disc(d.disc_r, 9, d.disc_r_h, False, hat=136), SB, 'iron_disc', at=Fd, mot='R{s}.wh', lr=True, src='M/C', pg=[561, 581], dims=['disc_r', 'disc_r_h', 'pcd']); bolt('SC6x14', (X0 + 50, HY, 0), '-y', (16, 22), SB, 'R{s}.wh', lr=True, n='Rear disc screw {S}', pg=581)
    sh = tub(252, 80, 1.3, (X0, 736, 0), 'y') - box(110, 60, 130, (X0 + 100, 736, 6)); part('rbrk.dust', 'Rear dust cover {S}', sh + tub(254.6, 252, 9, (X0, 728, 0), 'y') - box(110, 80, 130, (X0 + 100, 736, 6)), SB, 'steel_zinc', mot='R{s}.kn', **P); bolt('FB10x20', [(X0 + 34 * cosd(a), 738.4, 34 * sind(a)) for a in (45, 135, 225, 315)], '-y', (46, 66), SB, 'R{s}.kn', lr=True, n='Rear dust cover bolt {S}', pg=520)
    ym = HY - 34.5 + 4.5; r = d.disc_r / 2; c = Cast((X0 + 58, ym - 78, -84), (X0 + 146, ym + 36, 92), 1.4); c.box(54, 12, 92, (X0 + 98, ym + 25, 6), 5).box(16, 84, 84, (X0 + r + 10, ym - 11, 6), 5, k=7).cyl(52, 58, (X0 + 98, ym - 17, 6), '-y', r=5, k=10).cap((X0 + 98, ym - 58, 24), (X0 + 110, ym - 58, 58), 30, 26, k=8)
    for z in (-46, 58): c.cap((X0 + 100, ym - 30, z * .6), (X0 + 106, ym - 24, z), 24, 22, k=7).cyl(22, 24, (X0 + 108, ym - 32, z), 'y', r=2, k=5)
    B = dict(lr=True, pg=[581, 583], mot='R{s}.kn'); CALR = c.mesh(tol=.08); part('rbrk.caliper', 'Rear brake caliper (with handbrake) {S}', CALR - [cyl(2 * r + 4, 20, (X0, ym - 10, 0), 'y'), cyl(30.2, 48, (X0 + 98, ym - 16, 6), '-y', lab='piston bore 30.2'), box(50, 38.5, 100, (X0 + 94, ym - .2, 6), r=3, a='y', x='x')] - [cyl(12.4, 70, (X0 + 108, ym - 60, z), 'y') for z in (-46, 58)], SB, 'iron_cast', src='P', note='Piston 30.2 mm (manual). Turn the adjuster with an Allen key to wind the piston back.', **B); part('rbrk.piston', 'Rear caliper piston {S}', rev([(0, 0), (15, 0), (15, 34, 1), (11, 34), (11, 6), (0, 6)], (X0 + 98, ym - 17.7 - 34, 6), 'y', lab='piston 30.2'), SB, 'steel_chrome', src='M', **B)
    br = Cast((X0 + 64, ym - 60, -78), (X0 + 150, ym + 34, 90), 1.4); br.box(20, 12, 150, (X0 + 92, ym - 44.5, 6), 4)
    for z in (-58, 70): br.box(38, 68, 14, (X0 + 100, ym - 9, z), 4, k=6)
    part('rbrk.support', 'Rear caliper mounting support {S}', br.mesh(tol=.08) - [CALR, cyl(2 * r + 4, 17, (X0, ym - 8.5, 0), 'y'), box(52, 37, 96, (X0 + 94, ym - .2, 6))] - [cyl(10.6, 60, (X0 + 92, ym - 60, z), 'y', lab='M10') for z in (-34, 50)], SB, 'iron_cast', src='P', **B); bolt('FB10x32', [(X0 + 92, 675.5, z) for z in (-34, 50)], 'y', (46, 60), SB, 'R{s}.kn', lr=True, n='Rear caliper support bolt {S}', pg=581); bolt('SB10x22', (X0 + 108, ym - 33, 58), 'y', (45, 60), SB, 'R{s}.kn', lr=True, n='Rear caliper lock bolt {S}', pg=581)
    from m_front import pad
    def rpad(y, s): F = frame((0, s, 0), (0, 0, 1), (X0 + 96, y, 6)); q = prof([(-38, -16, 3), (38, -16, 3), (36, 16, 4), (-36, 16, 4)])[0]; q2 = prof([(-46, -14, 3), (46, -14, 3), (46, 10, 3), (38, 19, 4), (-38, 19, 4), (-46, 10, 3)])[0]; return [(ext(q, 8, c=-.6).xf(F), 'pad_lining'), (ext(q2, 5, (0, 0, 8)).xf(F), 'paint_black')]
    part('rbrk.pad_o', 'Rear outer pad {S}', rpad(ym + 4.6, 1), SB, src='M', note='Lining 2600 mm², 8 mm new.', **B); part('rbrk.pad_i', 'Rear inner pad {S}', rpad(ym - 4.6, -1), SB, src='M', note='Lining 2600 mm², 8 mm new.', **B)
    lv = ext(prof([(-12, -12, 10), (12, -12, 10), (12, 44, 8), (0, 56, 6), (-12, 44, 8)])[0], 5, (X0 + 104, ym - 60, 76), 'z', x='x') + cyl(14, 26, (X0 + 104, ym - 60, 58), 'z'); part('rbrk.lever', 'Handbrake lever on caliper {S}', [(lv, 'steel_zinc'), (spring(3, 24, 14, 3.4, n=20, k=6).at(X0 + 104, ym - 60, 62), 'steel_spring')], SB, **B)
    # links
    LP = dict(lr=True, pg=[643, 644, 645, 646, 647])
    for n, i, o, nm in (('f', L.R_LI_F, L.R_LO_F, 'front'), ('r', L.R_LI_R, L.R_LO_R, 'rear')):
        b, r_, s = link(i, o); part(f'rlnk.lat_{n}', f'Lateral link, {nm} {{S}}', [(b, 'paint_black'), (r_, 'rubber'), (s, 'steel_zinc')], SL, mot=f'R{{s}}.l{n}', src='P', note=f'Eye to eye {np.linalg.norm(np.asarray(o) - np.asarray(i)):.0f} mm in the model (estimated).', **LP)
    bolt('SB14x232', (X0 + 88 + 26, YL, ZL), '-x', (87, 116), SL, 'R{s}.kn', lr=True, n='Long bolt, lateral links to spindle {S}', pg=643); bolt('N14', (X0 - 88 - 26, YL, ZL), 'x', (87, 116), SL, 'R{s}.kn', lr=True, n='Long bolt nut {S}', pg=643); part('rlnk.washers', 'Lateral link washers {S}', tub(42, 14.5, 3, (X0 + 110, YL, ZL), 'x') + tub(42, 14.5, 3, (X0 - 113, YL, ZL), 'x'), SL, 'steel_zinc', mot='R{s}.kn', **LP)
    i = L.R_LI_F; bolt('FB12x72', (i[0] + 27, i[1], i[2]), '-x', (87, 116), SL, 'body', lr=True, n='Front lateral link inner bolt {S}', pg=643); i = L.R_LI_R; part('rlnk.cam', 'Toe adjusting cam bolt (rear lateral link) {S}', [(hexa(17, 10, (i[0] - 31, i[1], i[2]), '-x') + cyl(40, 4, (i[0] - 27, i[1], i[2] + 5), '-x') + cyl(12, 74, (i[0] - 31, i[1], i[2]), 'x', c=1) + cyl(40, 4, (i[0] + 27, i[1], i[2] + 5), 'x'), 'zinc')], SL, mot='body', src='M/E', tq=[35, 53], note='Turn the cam to set rear toe (2 ±4 mm), then tighten 35-53 Nm.', **LP); bolt('N12', (i[0] + 31, i[1], i[2]), '-x', (35, 53), SL, 'body', lr=True, n='Toe adjusting cam nut {S}', pg=643)
    a, b = L.R_TF, L.R_TR; u = unit(a - b); n_ = float(np.linalg.norm(a - b)); F = frame(tuple(u), 'z', tuple(b)); sec = region(rrect(40, 24, 4)[0], neg=[rrect(35.4, 24, 3, 0, 2.4)[0]]); bar = S(MF.extrude(sec, n_ - 60)).at(0, 0, 30).xf(F); e1 = tub(46, 40, 34, tuple(a - A(0, 17, 0)), 'y') + tub(46, 40, 34, tuple(b - A(0, 17, 0)), 'y')
    part('rlnk.trail', 'Trailing link {S}', [(bar + e1 + [None][0] if False else (bar + e1) - [cyl(40, 60, tuple(q - A(0, 30, 0)), 'y', log=False) for q in (a, b)], 'paint_black'), (tub(40, 20, 34, tuple(a - A(0, 17, 0)), 'y') + tub(40, 20, 34, tuple(b - A(0, 17, 0)), 'y'), 'rubber'), (tub(20, 14.4, 40, tuple(a - A(0, 20, 0)), 'y') + tub(20, 14.4, 40, tuple(b - A(0, 20, 0)), 'y'), 'steel_zinc')], SL, mot='R{s}.tl', src='P', note=f'Eye to eye {n_:.0f} mm in the model (estimated).', **LP); bolt('FB14x64', tuple(a - A(0, 27, 0)), 'y', (75, 104), SL, 'body', lr=True, n='Trailing link front bolt {S}', pg=643); bolt('FB14x68', tuple(b - A(0, 22, 0)), 'y', (94, 126), SL, 'R{s}.kn', lr=True, n='Trailing link rear bolt {S}', pg=643)
    part('rlnk.trbr', 'Trailing link body bracket {S}', U([box(70, 74, 5, (a[0], a[1] + s * 25, a[2] + 16), r=10, a='y', x='x') - cyl(14.6, 60, tuple(a - A(0, 30, 0)), 'y') for s in (-1, 1)]) + box(110, 60, 5, (a[0], a[1], a[2] + 50)), SL, 'paint_black', mot='body', **LP)
    part('rxm.cross', 'Rear crossmember', crossmember(), SX, 'paint_black', mot='body', src='P', pg=[646, 647], note='Pressed steel; outline from photos (±15 mm).'); bolt('FB12x40', [(x, s * y, -48) for x, y in CB for s in (-1, 1)], 'z', (37, 62), SX, 'body', n='Rear crossmember bolt', pg=646)
    # stabilizer
    SBx, SBz = X0 + 176, -58; e = SC + A(-34, -30, 70); bar = [(e[0] + 2, e[1] - 20, -36), (X0 + 60, 556, -46), (SBx - 6, 500, SBz), (SBx, 420, SBz), (SBx, 200, SBz)]; bar = [(X0 - 34, 594, -30), (X0 + 90, 560, -46), (SBx - 4, 520, SBz), (SBx, 440, SBz), (SBx, 200, SBz)]; SN = 'Rear suspension/Stabilizer'
    fl = lambda s: box(20, 9, 28, (X0 - 34, s * 594, -30), r=7, a='y', x='x') - cyl(10.4, 30, (X0 - 34, s * 594 - 15, -30), 'y'); part('rsta.bar', 'Rear stabilizer bar 16 mm', pipe(bar + [(q[0], -q[1], q[2]) for q in bar[::-1]], d.bar_r, Rb=44) + fl(1) + fl(-1), SN, 'paint_black', mot='rbar', src='M/P', pg=[646, 647], dims=['bar_r']); 
    a1, b1 = A(X0 - 34, 612, -30), A(X0 - 38, 614, 132); part('rsta.link', 'Rear stabilizer link {S}', [(pipe([tuple(a1), tuple(b1)], 9) + sph(22, tuple(a1)) + sph(22, tuple(b1)), 'steel_zinc'), (cyl(10, 26, tuple(a1), '-y', c=1) + cyl(10, 26, tuple(b1), 'y', c=1), 'thread_z:1.25')], SN, lr=True, mot='R{s}.kn', src='E', pg=[646]); bolt('N10', (a1[0], a1[1] - 23, a1[2]), 'y', (44, 60), SN, 'rbar', lr=True, n='Rear stabilizer link nut (bar) {S}', pg=646); bolt('N10', (b1[0], b1[1] + 23, b1[2]), '-y', (44, 60), SN, 'R{s}.kn', lr=True, n='Rear stabilizer link nut (strut) {S}', pg=636)
    part('rsta.bush', 'Rear stabilizer bush and bracket {S}', [(ext(region(rrect(32, 30, 10)[0], neg=[circ(16)]), 28, (SBx, 300, SBz), 'y', x='x'), 'rubber'), (ext(region(rrect(38, 35, 12)[0], rrect(78, 4, 1, 0, 15.5)[0], neg=[rrect(32, 30, 10)[0], rrect(32, 30, 0, 0, 10)[0]]), 26, (SBx, 301, SBz), 'y', x='x'), 'steel_zinc')], SN, lr=True, mot='body', pg=[646]); bolt('FB8x20', [(SBx + s * 29, 314, SBz - 17) for s in (-1, 1)], 'z', (44, 60), SN, 'body', lr=True, n='Rear stabilizer bracket bolt {S}', pg=646)
    # brake hose + handbrake cable
    part('rbrk.hose', 'Rear brake hose {S}', pipe([(X0 + 110, ym - 62, 30), (X0 + 120, ym - 80, 44), (X0 + 100, 640, 120), (X0 + 60, 590, 160), (X0 + 60, 566, 214)], 10.5, 3.5, sp=True), SB, 'rubber', lr=True, mot='body', src='E', pg=[581]); bolt('BJ10x22', (X0 + 112, ym - 50, 24), '-x', (22, 30), SB, 'R{s}.kn', lr=True, n='Rear brake hose banjo bolt {S}', pg=581)
    part('rbrk.cable', 'Handbrake cable {S}', [(pipe([(X0 + 104, ym - 6, 86), (X0 + 118, ym - 60, 90), (X0 + 170, 620, 60), (X0 + 330, 540, 20), (X0 + 560, 470, 10), (X0 + 900, 250, 28), (X0 + 1240, 40, 42)], 9, sp=True), 'rubber'), (cyl(3, 60, (X0 + 104, ym - 64, 86), 'y'), 'steel')], 'Brakes/Handbrake', lr=True, mot='body', src='E', pg=[588]); bolt('FB8x20', [(X0 + 330, 540, 28)], '-z', (19, 25), 'Brakes/Handbrake', 'body', lr=True, n='Handbrake cable bracket bolt {S}', pg=588)


if __name__ == '__main__':
    import time; t = time.time(); build(); print(len(REG.parts), len(REG.bolts), round(time.time() - t, 1))
