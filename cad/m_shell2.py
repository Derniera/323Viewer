"""What sits behind the outer panels: bumper beams, hinges, locks, wheel arch liners, door frames and the bolts of the panels.
Arrangement, bolt places and torques: section S1 of the service manual.  Shapes simplified and fitted between the measured skin and the body."""
from m_shell import *
from m_body import cavity, strip, boxrail, smooth, WHF, FLG, bay
SB_ = 'Outer body/Door frames'; BP = 'body_paint'
E_ = dict(src='E', note='Place, fasteners and torque from the service manual (section S1); shape simplified and fitted between skin and body.')
PIV = dict(hood=(-430., 0., 590.), boot=(-2790., 0., 656.), door1=(-510., 812., 300.), door2=(-1590., 814., 300.))  # hinge pins (left side); free swing tested against all neighbours
OPEN = dict(hood=48., boot=66., door1=50., door2=50.)


def ring_wall(P, N, M, d0, d1, t, closed=True):
    """thin wall standing on the skin: P points, N outward normals, M direction of the thickness; from depth d0 to d1 under the skin"""
    a, b = P - N * d0, P - N * d1; s = S(rings([np.array([a[i], b[i], b[i] + M[i] * t, a[i] + M[i] * t]) for i in range(len(P))], closed)); return s if s.m.volume() > 0 else S(rings([np.array([a[i], a[i] + M[i] * t, b[i] + M[i] * t, b[i]]) for i in range(len(P))], closed))


def lofted(L_): s = S(rings(L_)); return s if s.m.volume() > 0 else S(rings([q[::-1] for q in L_]))


def loop_frame(P):
    """skin points, normals and direction towards the inside of a closed loop"""
    K = skin(); P = K.on(P); N = K.nor(P); t = np.roll(P, -1, 0) - np.roll(P, 1, 0); t /= np.linalg.norm(t, axis=1)[:, None]; M = np.cross(N, t); M /= np.linalg.norm(M, axis=1)[:, None]; M *= np.sign(((P.mean(0) - P) * M).sum()); return P, N, M


def beam(front, z0, z1, ye, foam, dep, t, win, step=26., back=None):
    """bumper reinforcement (C section) and the foam in front of it, both following the bumper"""
    K = skin(); n = int(2 * ye / step) | 1; ys = np.linspace(-ye, ye, n); zs = np.linspace(z0, z1, 6); f = K.front if front else K.rear; g = 1. if front else -1.
    X = np.array([f(np.full(6, abs(y)), zs)[:, 0] for y in ys]) * g; xb = X.min(1) - 3.6 - foam; xb = xb if back is None else np.maximum(xb, back + 3.); bk = xb - dep if back is None else np.maximum(xb - dep, back)
    bm = lofted([np.c_[g * np.array([xb[i], xb[i], bk[i], bk[i], xb[i] - t, xb[i] - t, bk[i], bk[i]]), np.full(8, y), np.array([z0, z1, z1, z1 - t, z1 - t, z0 + t, z0 + t, z0])] for i, y in enumerate(ys)])
    fm = lofted([np.c_[g * np.r_[np.maximum(X[i] - 3.6, xb[i] + 1.6), xb[i] + .3, xb[i] + .3], np.full(8, y), np.r_[zs, z1 - 4, z0 + 4]] for i, y in enumerate(ys)]); return bm - win, fm - win, lambda y: g * float(np.interp(y, ys, xb))


def fuel_hinge(L):
    """the fuel lid turns about its front edge"""
    p = L['fuel_door']; f = p[p[:, 0] > p[:, 0].max() - 40]; a, b = f[f[:, 2].argmin()], f[f[:, 2].argmax()]; d = unit(b - a); m = (a + b) / 2; n = skin().nor(m[None])[0]; r = m + A(-7, 0, 0) - n * 9; return [r.tolist(), (-d).tolist(), 70., 'fuel']


def build():
    K = skin(); L = K.L; q, J = lines(); us4 = under_skin(4.6)
    # ---------------------------------------------------------------- front bumper
    win = [ext(rrect(344, 62, 14, s * 552, 210)[0], 400, (560, 0, 0), 'x', x='y') for s in (-1, 1)]
    bm, fm, xf = beam(True, 164.5, 252., 622., 34., 22., 1.8, win); fm = main_part(fm - [ext(rrect(348, 110, 14, s * 553, 210)[0], 400, (560, 0, 0), 'x', x='y') for s in (-1, 1)], .3); bm = bm - [cyl(9, 30, (min(xf(s * (yc - 28)), xf(s * (yc + 28))) - 9.4, s * (yc + a), 240), 'z', lab='M8') for s, yc in ((1, LY.RAIL['yl']), (-1, -LY.RAIL['yr'])) for a in (1, 20)] - box(50, 90, 14, (666, 391, 143))
    part('shl.beam_f', 'Front bumper reinforcement', bm, STR, 'paint_black', mot='body', pg=[683], **E_); part('shl.foam_f', 'Energy-absorbing foam, front bumper', fm, STR, 'foam', mot='body', pg=[683], **E_)
    for s, n, S_ in ((1, 'L', 'left'), (-1, 'R', 'right')):
        yc = LY.RAIL['yl'] if s > 0 else -LY.RAIL['yr']; x1 = min(xf(s * (yc - 28)), xf(s * (yc + 28))) - 1.; base = ext(rrect(100, 104, 12)[0], 2.8, (608.3, s * yc, 214), 'x', x='y') - [cyl(9, 20, (600, s * yc + a, 214 + b), 'x', lab='M8') for a in (-40, 40) for b in (-40, 40)]
        arm = ext(rrect(58, 25, 5, s * yc, 266)[0], x1 - 610.4, (610.4, 0, 0), 'x', x='y') - ext(rrect(53, 20, 3, s * yc, 266)[0], 200, (600, 0, 0), 'x', x='y'); xb_ = x1 - 8.4
        part(f'shl.stay_f.{n}', f'Front bumper stay, {S_}', base + arm + (ext(rrect(58, 30, 5, s * yc, 262)[0], 26, (610.4, 0, 0), 'x', x='y') - ext(rrect(53, 25, 3, s * yc, 262)[0], 90, (600, 0, 0), 'x', x='y')) - [cyl(9, 40, (xb_, s * (yc + a), 240), 'z', lab='M8') for a in (1, 20)], STR, 'paint_black', mot='body', pg=[683], **E_)
        bolt('FB8x16', [(xb_, s * (yc + a), 250.1) for a in (1, 20)], 'z', (16, 22), STR, n='Front bumper reinforcement bolt', pg=682)
        bolt('N8', [(611.1, s * yc + a, 214 + b) for a in (-40, 40) for b in (-40, 40)], '-x', (16, 22), STR, n='Front bumper stay nut', pg=682)
    # ---------------------------------------------------------------- wheel arch liner, front (left, mirrored)
    af = L['arch_f']; af = af if af[0][0] > af[-1][0] else af[::-1]; pf = big(Polygon(np.vstack([af[:, [0, 2]], [(af[-1][0], -140), (af[0][0], -140)]])).buffer(-2.8))
    def fs(c):
        for p, a in WHF: a = unit(A(*a)); c.cyl(602.6, 560, tuple(A(*p) - a * 118), tuple(a), r=26, k=26)
        c.ext(np.asarray(pf.exterior.coords)[:-1], 250, (0, 930, 0), '-y', x='x', r=8, k=30)
    cut = U([cyl(570, 230, (0, 480, 8), 'y'), box(1300, 900, 400, (0, 700, -236)), box(1300, 400, 1400, (0, 350, 200)), box(236, 230, 700, (-8, 560, 110))])
    ln_ = cavity((-400, 530, -60), (430, 905, 430), 6.4, fs, 1.7, cut, us4, tol=.4); room = bay(us4, 4.4)  # ends 2.7 in front of the panels of the engine bay
    for n_, sn_, lq_ in (('L', 'left', ln_), ('R', 'right', ln_.mir())): part(f'shl.liner_f.{n_}', f'Front mud guard (wheel arch liner), {sn_}', main_part(lq_ - [room.at(0, (-d_ if n_ == 'L' else d_), 0) for d_ in (0, 9, 18, 28, 40, 54, 70)], .3), STR, 'plastic_black', mot='body', pg=[682], **E_)
    # ---------------------------------------------------------------- bonnet: hinges, lock, stay, stops
    hx, _, hz = PIV['hood']; yh = 676.
    zu = lambda x, y=yh: float(K.top(np.array([x]), np.array([y]))[0, 2]) - 12.4
    xs = np.linspace(-352, -226, 7); fl = lofted([np.array([(x, yh - 15, zu(x, yh - 15)), (x, yh + 9, zu(x, yh + 9)), (x, yh + 9, zu(x, yh + 9) - 3), (x, yh - 15, zu(x, yh - 15) - 3)]) for x in xs])
    web = ext(prof([(hx - 13, hz - 13, 12), (hx + 16, hz - 13, 12), (-352, zu(-352) - 26, 10), (-226, zu(-226) - 15, 4), (-226, zu(-226) - 2), (-352, zu(-352) - 2), (hx - 13, hz + 14, 12)])[0], 3, (0, yh + 9, 0), '-y', x='x')
    H = [(-326., yh - 6), (-252., yh - 6)]; part('shl.hinge_h', 'Bonnet hinge arm, {S}', (fl + web) - [cyl(8.2, 60, (hx, yh - 20, hz), 'y', lab='pin'), *[cyl(9, 60, (x, y, zu(x, y) - 40), 'z', lab='M8') for x, y in H]], FRO, 'steel_zinc', mot='hood', lr=True, pg=[650, 651], **E_)
    bolt('FB8x12', [(x, y, zu(x, y) - 3) for x, y in H], 'z', (19, 23), FRO, 'hood', lr=True, n='Bonnet hinge bolt', pg=650)  # a longer one would come through the bonnet
    zb = float(np.interp(370, [340, 366], [568.6, 568.6])); base = box(34, 40, 3, (hx + 4, yh + 13.6, hz - 1), r=8, a='y', x='x') + box(98, 24, 3, (-383, yh + 3.2, hz - 18.5), r=6) + box(40, 24, 3, (-352, yh + 3.2, hz - 18.5), r=6)
    part('shl.hinge_hb', 'Bonnet hinge base, {S}', base + rev([(0, -5), (7.5, -5), (7.5, -2.5), (4, -2.5), (4, 13.5), (0, 13.5)], (hx, yh + 0.0, hz), 'y', log=False) - [cyl(9, 30, (-366, yh + 4, hz - 35), 'z', lab='M8')], FRO, 'steel_zinc', mot='body', lr=True, pg=[650], **E_)
    bolt('FB8x20', (-366, yh + 4, hz - 17), '-z', (19, 23), FRO, lr=True, n='Bonnet hinge base bolt', pg=650)
    # bonnet lock: in the middle, right in front of the upper panel (place, width and spring measured on photos of the owner's car)
    lx, ly = 543., 1.; zl_ = 409.6; pl = box(44, 88, 2.6, (lx, ly, zl_), r=6) + box(22, 126, 2.6, (lx - 11, ly, zl_), r=6); body = box(36, 24, 3, (lx + 2, ly - 12, zl_ + 11), r=5, a='y', x='x') + box(36, 24, 3, (lx + 2, ly + 12, zl_ + 11), r=5, a='y', x='x') - box(11, 24, 40, (lx, ly, zl_ + 22), r=4, a='y', x='x'); hook = ext(prof([(-15, -14, 4), (12, -14, 5), (12, 8, 4), (-6, 8, 2), (-6, 2, 1), (4, 2, 2), (4, -6, 3), (-15, -6, 3)])[0], 5, (lx, ly + 2.5, 428), '-y', x='x')
    lz = lambda t, dz: sheet([(556, 411.6 + dz), (596, 410.2 + dz, 30), (640, 402. + dz, 20), (654, 399.2 + dz, 5), (659, 396.2 + dz, 4), (677, 394.4 + dz)], 60, t, 3, a='-y', x='x', p=(0, 100, 0)); lo = [(556, 92, 8), (556, 114, 8), (595, 117, 8), (628, 113, 8), (653, 104, 5), (677, 100, 3), (676, 85, 3), (653, 88, 5), (627, 91, 8), (597, 92, 8)]
    lever = (ext(prof(lo)[0], 60, (0, 0, 380), 'z', x='x') & lz(2.2, 0)) + ((ext(prof(lo)[0], 60, (0, 0, 380), 'z', x='x') - ext(prof([(566, 95, 6), (566, 111, 6), (595, 114, 8), (628, 110, 8), (652, 101.5, 4), (652, 90.5, 4), (627, 94, 8), (597, 95, 8)])[0], 80, (0, 0, 370), 'z', x='x')).cut('x', 652) & lz(5, 2.4)) + cyl(11, 7, (563, 103, 407.6), 'z', c=1.2);  # release lever of the safety catch: outline and finger tab measured in photo 1
    lbolt = [(lx - 14, ly - 54), (lx - 14, ly + 54), (lx + 12, ly - 34)]
    part('shl.hoodlock', 'Bonnet lock', [(pl + body - box(40, 12, 12, (lx + 4, ly, zl_)) - [cyl(7, 20, (x_, y_, 400), 'z', lab='M6') for x_, y_ in lbolt], 'steel_zinc'), (hook + lever + cyl(6, 30, (lx + 13, ly - 15, zl_ + 8), 'y'), 'steel'), (spring(1.4, 9, 48.9, 27, n=14, k=6).xf(frame(tuple(unit(A(25, 42, -2.4))), None, (564.5, 48, 415.2))), 'steel_spring')], FRO, mot='body', src='P', pg=[652, 653], note='Place, release lever of the safety catch and spring measured on photos of your car, parts inside simplified.')
    bolt('FB6x16', [(x_, y_, zl_ + 1.35) for x_, y_ in lbolt], '-z', (7.9, 10.7), FRO, n='Bonnet lock bolt', pg=652)
    zs_ = zu(lx, ly) - 1.8; sl = math.degrees(math.atan((zu(lx - 30, ly) - zu(lx + 30, ly)) / 60)); part('shl.hoodstriker', 'Bonnet striker', pipe([(lx - 2, ly - 25, zs_), (lx - 2, ly - 20, 426), (lx - 2, ly + 20, 426), (lx - 2, ly + 25, zs_)], 7.6, Rb=9) + box(76, 66, 3., (lx, ly, zs_), r=8).rot('y', sl, (lx, ly, zs_)), FRO,  # the plate follows the slope of the bonnet
         'steel_zinc', mot='hood', pg=[650], **E_)
    # stay: rests across the radiator panel, stands up when the bonnet is open
    th = math.radians(OPEN['hood']); P0 = A(447., 462., 435.2); ry = 700.; hk = A(382., 552., 0); hk[2] = zu(382., 552.) - 9; d = hk - A(hx, 0, hz); up = A(hx + d[0] * math.cos(th) - d[2] * math.sin(th), hk[1], hz + d[0] * math.sin(th) + d[2] * math.cos(th)); ln = float(np.linalg.norm(up - P0)); e0 = unit(A(518., 472. - ln, 441.) - P0); e1 = unit(up - P0); ax_ = unit(np.cross(e0, e1)); ang = math.degrees(math.acos(np.clip(e0 @ e1, -1, 1)))
    side_ = unit(np.cross(e0, A(0, 0, 1))); part('shl.hoodstay', 'Bonnet stay', pipe([tuple(P0 - ax_ * 12), tuple(P0 + ax_ * 13), tuple(P0 + ax_ * 11 + e0 * 20), tuple(P0 + e0 * 60), tuple(P0 + e0 * (ln - 16)), tuple(P0 + e0 * (ln - 7) + A(0, 0, 8))], 7, Rb=6), FRO, 'paint_black', mot='stay', hinge=dict(stay=[P0.tolist(), ax_.tolist(), ang, 'hood'], hood=[list(PIV['hood']), [0, -1, 0], OPEN['hood'], 'hood'], boot=[list(PIV['boot']), [0, 1, 0], OPEN['boot'], 'boot'], **{f'door{k}{n}': [[PIV[f'door{k}'][0], sg * PIV[f'door{k}'][1], 300.], [0, 0, -sg], OPEN[f'door{k}'], 'doorF' if k == 1 else 'doorR'] for k in (1, 2) for n, sg in (('L', 1), ('R', -1))}, fuellid=fuel_hinge(L)), pg=[650], **E_)
    zp = 426.2; SB2 = [(448.7, 445.1), (442.7, 479.1)]; pk = ext(region(*[circ(23, *q) for q in SB2], [(441, 446), (454, 447), (451, 478), (438, 477)]), 2.6, (0, 0, zp)); part('shl.staybkt', 'Bonnet stay bracket', (pk + tub(14.6, 7.6, 15, tuple(P0 - ax_ * 9), tuple(ax_)) + box(9, 12, 4, (P0[0], P0[1], zp + 2.2), 1)) - cyl(7.3, 40, tuple(P0 - ax_ * 20), tuple(ax_)) - [cyl(6.8, 20, (*q, zp - 8), 'z', lab='M6') for q in SB2], FRO, 'steel_zinc', mot='body', src='P', pg=[650], note='Place measured on photos of your car.'); bolt('FB6x14', [(*q, zp + 2.7) for q in SB2], '-z', (7.9, 10.7), FRO, n='Bonnet stay bracket bolt', pg=650)
    zt = 428.2; hs_ = min(21., zu(371.5, 626.) - 3. - zt); part('shl.hoodstop', 'Bonnet stop rubber, {S}', [(hexa(26, hs_, (371.5, 626, zt), 'z', c=1.5) + cyl(15.6, 5, (371.5, 626, zt - 4.6)) + cyl(20, 5, (371.5, 626, zt - 9.4), d2=14, c=.5) - cyl(8, 7, (371.5, 626, zt + hs_ - 6)), 'rubber')], FRO, mot='body', lr=True, src='P', pg=[651], note='Place and height measured on photos of your car.')
    # grille brackets on the seal board, clips of the strip below the headlamp
    zg_ = LY.seal(632) + 1.3; part('shl.grillebr', 'Radiator grille bracket, {S}', sheet([(621, zg_ + 2.1), (644, zg_ - 2.3, 3), (651, 400.6, 3), (671, 400.6)], 22, 2.4, 3, a='-y', x='x', p=(0, 350, 0)) - cyl(7, 24, (632, 350, 398)), FRO, 'steel_black', mot='body', lr=True, pg=[689], **E_); bolt('FB6x16', (632, 350, zg_ + 1.3), '-z', None, FRO, lr=True, n='Radiator grille screw', pg=689)
    mc = K.on(np.array([[655., 555., 300.], [560., 728., 303.]])); part('shl.mouldclip', 'Clips of the headlamp strip, {S}', U([box(26, 26, 40, tuple(p - n * 13), r=2, a=tuple(n)) if False else ext(rrect(30, 26, 3, 0, -11)[0], 14, tuple(p - n * 4.4), tuple(-n), x='y') for p, n in zip(mc, K.nor(mc))]), FRO, 'plastic_black', mot='body', lr=True, src='E')
    # ---------------------------------------------------------------- front fender bolts
    y_ = lambda x: float(np.interp(x, [f[0] for f in FLG][::-1], [f[1] for f in FLG][::-1])); z_ = lambda x: float(np.interp(x, [f[0] for f in FLG][::-1], [f[2] for f in FLG][::-1]))
    bolt('FB6x16', [(x, y_(x) - 5, z_(x) + 2.9) for x in LY.FENX], '-z', (6.9, 9.8), FRO, lr=True, n='Front fender bolt', pg=654)
    # ---------------------------------------------------------------- door frames of the body, hinges, strikers
    side = lambda x, z: float(K.side(np.array([x]), np.array([float(z)]))[0, 1]); nz = lambda x, z: K.nor(K.side(np.array([x]), np.array([float(z)])))[0]
    def pillar(xf_, dep, th_, zz, t=1.6):
        o, i = [], []
        for k, z in enumerate(zz):
            x0, x1 = xf_(z); y0, y1 = side(x0, z) - dep, side(x1, z) - dep; g_ = 1. if x1 > x0 else -1.; ps = lambda e, dz: np.array([(x0 + g_ * e, y0 - e, z + dz), (x1 - g_ * e, y1 - e, z + dz), (x1 - g_ * e, y1 - th_ + e, z + dz), (x0 + g_ * e, y0 - th_ + e, z + dz)]); o.append(ps(0, 0)); i.append(ps(t, -1. if k == 0 else 1. if k == len(zz) - 1 else 0))
        return lofted(o) - lofted(i)
    gb = L['b_gap']; gb = gb[np.argsort(gb[:, 2])]; xg = lambda z: float(np.interp(z, gb[:, 2], gb[:, 0])); gr = L['rq_gap']; gr = gr[np.argsort(gr[:, 2])]; xr = lambda z: float(np.interp(z, gr[:, 2], gr[:, 0]))
    pa = pillar(lambda z: (-428. if z < 530 else -448., -500.), 72., 50., (46, 110, 175, 240, 320, 400, 470, 540, 600, 640)); part('shl.pillar_a', 'Hinge pillar, {S}', pa & us4, SB_, 'paint_body', mot='body', lr=True, **E_)
    pb_ = pillar(lambda z: (xg(z) + 20.5, xg(z) - 52.), 58., 52., (46, 110, 175, 253, 358, 430, 464, 520, 564, 620, 654)); part('shl.pillar_b', 'Centre pillar, lower part, {S}', pb_ & us4, SB_, 'paint_body', mot='body', lr=True, **E_)
    pc = pillar(lambda z: (xr(z) - 8., xr(z) - 62.), 44., 64., (316, 338, 356, 385, 420, 450, 481, 520, 560, 598, 650, 700)); part('shl.pillar_c', 'Rear door frame, {S}', (pc + box(34, 44, 72, (-2508, 717, 413), r=4)) & us4, SB_, 'paint_body', mot='body', lr=True, **E_)
    for k, xt in ((1, -531.), (2, -1611.)):
        px, py, _ = PIV[f'door{k}']; xm = px + 46 if k == 1 else px + 42; dp = 72. if k == 1 else 58.
        for w, z, nm in (('u', 436., 'upper'), ('l', 175., 'lower')):
            yp = max(side(xm + a, z + b) for a in (-27, 0, 27) for b in (-37, 0, 37)) - dp + .5; g = Polygon([(px - 7, py - 6), (px - 7, py + 4), (px + 5, py + 5), (px + 24, yp + 4), (xm + 26, yp + 4), (xm + 26, yp), (px + 14, yp)]).buffer(-1.5).buffer(1.5); ga = np.asarray(g.exterior.coords)[:-1]
            leaf = U([ext(ga, 8, (0, 0, z + a), 'z', x='x') for a in (-26, 18)]) + box(56, 74, 4.4, (xm, yp + 2.3, z), r=8, a='y', x='x') - [cyl(8, 90, (px, py, z - 45), 'z', lab='pin'), *[cyl(9, 30, (xm + 4, yp - 10, z + a), 'y', lab='M8') for a in (-20, 20)]]
            part(f'shl.hinge{k}b_{w}', f'{"Front" if k == 1 else "Rear"} door hinge, {nm}, pillar half, {{S}}', leaf, DOO, 'paint_body', mot='body', lr=True, pg=[655, 656], **E_); bolt('FB8x20', [(xm + 4, yp + 4.5, z + a) for a in (-20, 20)], '-y', (18, 29), DOO, lr=True, n='Door hinge to pillar bolt', pg=655)
            lug = box(px - xt + 7, 14, 35, ((px + xt + 7) / 2 + .2, py, z), r=0) + cyl(15, 35, (px, py, z - 17.5)) + box(50, 74, 4.6, (xt + 4.4, py - 20, z), r=7, a='x', x='y') - [cyl(8, 90, (px, py, z - 45), 'z', lab='pin'), *[cyl(9, 30, (xt - 10, py - 33, z + a), 'x', lab='M8') for a in (-24, 24)]]
            part(f'shl.hinge{k}d_{w}', f'{"Front" if k == 1 else "Rear"} door hinge, {nm}, door half, {{S}}', [(lug, 'paint_body'), (cyl(7.9, 62, (px, py, z - 31)) + cyl(12, 3, (px, py, z + 27)), 'steel_zinc')], DOO, mot=f'door{k}{{s}}', lr=True, pg=[655, 656], **E_); bolt('FB8x20', [(xt + 6.9, py - 33, z + a) for a in (-24, 24)], '-x', (18, 29), DOO, f'door{k}{{s}}', lr=True, n='Door hinge to door bolt', pg=655)
        # inner door panel with its big openings
        F = Flat(q[f'd{k}']); g = F.poly(q[f'd{k}']); gi = g.buffer(-27.); cv = F.d(np.array([[xt - .6, 820., 100.], [xt - .6, 820., 560.]])); dr = unit(cv[1] - cv[0]); nx = np.array([dr[1], -dr[0]]); fr = F.d(np.array([[xt + 60, 820., 300.]]))[0]; nx = nx if (fr - cv[0]) @ nx > 0 else -nx; gi = rnd(big(gi - Polygon([cv[0] - dr * 900, cv[0] + dr * 900, cv[0] + dr * 900 + nx * 500, cv[0] - dr * 900 + nx * 500])), 24.)
        P, N, M = loop_frame(F.lift(gi, 14.)); D_ = 70.; x0, y0, x1, y1 = gi.bounds; ww, hh = x1 - x0, y1 - y0; hol = [rnd(big(sbox(x0 + a * ww, y0 + c * hh, x0 + b * ww, y0 + d_ * hh) & gi.buffer(-34)), 22.) for a, b, c, d_ in ((.04, .34, .34, .92), (.40, .62, .48, .92), (.68, .96, .30, .92), (.10, .46, .06, .28), (.54, .90, .06, .22))]
        inn = ring_wall(P, N, M, 1.6, D_, .9) + panel(F.lift(gi), gap=0., hem=1.7, t=.9, off=-D_ + .9, r=0., holes=[(F.lift(h_), 7., 0.) for h_ in hol])
        zl = 430.; lk = box(60, 40, 16, ((xg(zl) + 22 if k == 1 else xr(zl) + 30), side(-1500 if k == 1 else -2400, zl) - 46, zl), r=3)
        part(f'shl.inner{k}', f'{"Front" if k == 1 else "Rear"} door inner panel, {{S}}', plain(inn - lk), DOO, BP, mot=f'door{k}{{s}}', lr=True, **E_)
        sp = F.lift(gi.buffer(-12), 14.); part(f'shl.dseal{k}', f'{"Front" if k == 1 else "Rear"} door weatherstrip, {{S}}', seal(sp, 12., 9., off=-D_ - 5., closed=True, r=3., step=22.), DOO, 'rubber', mot=f'door{k}{{s}}', lr=True, **E_)
    build_rear(K, L, q, us4)


def build_rear(K, L, q, us4):
    # ---------------------------------------------------------------- rear bumper
    ex = [box(120, 260, 200, (-3480, -300, 62))]; bm, fm, xr = beam(False, 176., 306., 560., 16., 20., 1.8, ex, back=3466.4); fm = fm - [cyl(24, 16, (-3462, s * 430 + a, 238 + b), '-x') for s in (-1, 1) for a in (-51, 51) for b in (-32, 32)]
    part('shl.beam_r', 'Rear bumper reinforcement', bm, STR, 'paint_black', mot='body', pg=[686], **E_); part('shl.foam_r', 'Energy-absorbing foam, rear bumper', fm, STR, 'foam', mot='body', pg=[686], **E_)
    for s, n, S_ in ((1, 'L', 'left'), (-1, 'R', 'right')):
        x1 = xr(s * 430) + 1.9; x0 = -3462.6; w = ext(rrect(120, 96, 10)[0], 2.6, (x0, s * 430, 238), '-x', x='y') + (ext(rrect(84, 66, 8)[0], x0 - x1, (x0, s * 430, 238), '-x', x='y') - ext(rrect(79, 61, 6)[0], 90, (x0 + 20, s * 430, 238), '-x', x='y'))
        part(f'shl.stay_r.{n}', f'Rear bumper stay, {S_}', w - [cyl(9, 30, (x0 + 10, s * 430 + a, 238 + b), '-x', lab='M8') for a in (-51, 51) for b in (-32, 32)], STR, 'paint_black', mot='body', pg=[686], **E_)
        bolt('N8', [(x0 - 2.7, s * 430 + a, 238 + b) for a in (-51, 51) for b in (-32, 32)], 'x', (16, 22), STR, n='Rear bumper stay nut', pg=685)
    # shield behind the rear wheel
    ar = L['arch_r']; ar = ar if ar[0][0] > ar[-1][0] else ar[::-1]; pr = big(Polygon(np.vstack([ar[:, [0, 2]], [(ar[-1][0], -140), (ar[0][0], -140)]])).buffer(-2.8))
    def fs(c): c.cyl(738, 420, (-2605, 545, 8), 'y', r=20); c.ext(np.asarray(pr.exterior.coords)[:-1], 250, (0, 900, 0), '-y', x='x', r=8, k=26)
    part('shl.splash_r', 'Rear splash shield, {S}', main_part(cavity((-3060, 540, -30), (-2860, 880, 220), 6., fs, 1.7, U([box(400, 900, 200, (-2960, 700, -96)), box(400, 300, 600, (-2960, 408, 100)), box(400, 900, 400, (-2960, 700, 372))]), us4, tol=.4), .2), STR, 'plastic_black', mot='body', lr=True, pg=[685], **E_)
    # ---------------------------------------------------------------- boot lid: goose-neck hinges, balance springs, lock, seal
    px, _, pz = PIV['boot']; ya = 512.; zu = lambda x, y=ya: float(K.top(np.array([x]), np.array([y]))[0, 2]) - 14.8
    path = [(px, ya, pz), (px - 22, ya, pz - 66), (px - 78, ya, 478), (-2998, ya, 470), (-3034, ya, 560), (-3034, ya, zu(-3034) - 9), (-3172, ya, zu(-3172) - 9)]
    arm = sweep(rrect(14, 24, 3)[0], fillet_path(np.array(path), 46), up=(0, 1, 0)); xb_ = (-3086., -3148.)
    part('shl.bootarm', 'Boot lid hinge arm, {S}', arm + cyl(15.6, 16, (px, ya - 8, pz), 'y') + lofted([np.array([(x, ya - 20, zu(x, ya - 20)), (x, ya + 20, zu(x, ya + 20)), (x, ya + 20, zu(x, ya + 20) - 2.6), (x, ya - 20, zu(x, ya - 20) - 2.6)]) for x in np.linspace(-3172, -3062, 6)]) - [cyl(10, 60, (px, ya - 30, pz), 'y', lab='pin'), *[cyl(7, 60, (x, ya, zu(x) - 40), 'z', lab='M6') for x in xb_]], REA, 'paint_body', mot='boot', lr=True, pg=[676], **E_)
    bolt('FB6x25', [(x, ya, zu(x) - 21.4) for x in xb_], 'z', (7.9, 10.7), REA, 'boot', lr=True, n='Boot lid hinge bolt', pg=676)
    part('shl.boothinge', 'Boot lid hinge bracket, {S}', U([ext(prof([(px - 16, pz - 15, 14), (px + 16, pz - 15, 14), (px + 42, 678), (px - 42, 678)])[0], 2.6, (0, ya + a, 0), '-y', x='x') for a in (-9.4, 12)]) + box(90, 27, 2., (px, ya, 677.6)) + rev([(0, -14), (8, -14), (8, -12.4), (4.9, -12.4), (4.9, 12.4), (8, 12.4), (8, 14), (0, 14)], (px, ya, pz), 'y', log=False), REA, 'paint_body', mot='body', lr=True, pg=[676], **E_)
    for s, n in ((1, 'a'), (-1, 'b')):
        part(f'shl.bootspring.{n}', f'Boot lid balance spring {"1" if s > 0 else "2"}', pipe([(px + 26 * s + 4, s * 501.4, 640), (px + 26 * s + 4, s * 480, 662 - 9 * (s < 0)), (px - 26 * s + 4, -s * 480, 662 - 9 * (s < 0)), (px - 26 * s + 4, -s * 501.4, 646)], 6., Rb=9), REA, 'steel_spring', mot='body', pg=[676, 677], **E_)
    b0 = [K.top(np.array([x]), np.array([y]))[0] for x, y in ((-3046, 0), (-3040, 200), (-3016, 400), (-2986, 520), (-2972, 584), (-3080, 604), (-3240, 594), (-3370, 566), (-3410, 520), (-3426, 300), (-3430, 0))]
    b0 = np.array(b0); b0[[0, -1], 1] = 0; rib = lambda *p: K.up(np.array(p, float))[0]; hole = lambda *p: K.top(np.array([a for a, _ in p], float), np.array([b for _, b in p], float))
    hs = [hole((-3085, 0), (-3085, 200), (-3180, 210), (-3390, 60), (-3390, 0)), hole((-3080, 250), (-3064, 440), (-3196, 456), (-3352, 456), (-3380, 300), (-3380, 120), (-3216, 246))]
    part('shl.bootinner', 'Boot lid inner frame', panel(b0, gap=0., hem=7., off=-12.6, r=24., half=True, h=20., holes=[(hs[0], 4., 20.), (hs[1], 4., 22.)]), REA, BP, mot='boot', **E_)
    lx = -3444.; lat = box(32, 64, 32, (lx, 0, 414), r=4) - ext(prof([(-7, -30), (7, -30), (7, 4, 6), (-7, 4, 6)])[0], 100, (lx, 50, 414), '-y', x='x'); rec_ = float(K.rear(np.array([0.]), np.array([420.]))[0, 0]) + 1.2
    part('shl.bootlatch', 'Boot lid lock', [(lat, 'steel_zinc'), (box(abs(lx - 16 - rec_) - 1.4, 60, 3, ((lx - 16 + rec_ + 1.4) / 2, 0, 420)), 'steel_zinc'), (cyl(8, 30, (lx - 15, 0, 399.6), 'x'), 'steel')], REA, mot='boot', pg=[678], **E_)
    part('shl.bootstriker', 'Boot lid striker', pipe([(lx, -20, 350), (lx, -20, 408), (lx, 20, 408), (lx, 20, 350)], 7.6, Rb=9) + box(84, 40, 2.6, (-3457.4, 0, 346), r=6, a='x', x='y') + box(16, 50, 3, (lx - 6, 0, 352)) - [cyl(7, 30, (-3470, a, 340), 'x', lab='M6') for a in (-32, 32)], REA, 'steel_zinc', mot='body', pg=[678, 679], **E_)
    bolt('FB6x16', [(-3456, a, 340) for a in (-32, 32)], '-x', (7.9, 10.7), REA, n='Boot lid striker bolt', pg=679)
    # rubber around the boot opening, on the edge of the body
    part('shl.bootlight', 'High-mount brake light', [(box(64, 230, 46, (-2902, 0, 703.9), r=14), 'plastic_black'), (box(210, 30, 4, (-2936, 0, 706), r=8, a='x', x='y'), 'lens_red')], LAM, mot='body', pg=[799], src='E', note='Only fitted to some cars; place from the manual.')
    # number plate in its holder, standing in the recess of the boot lid (size and height from the owner's photo)
    W, H = 524., 134.; Fp = np.eye(4); Fp[:3, :3] = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]]); Fp[:3, 3] = (float(K.rear(np.array([0.]), np.array([510.]))[0, 0]) + 41.4, 0, 508.6)
    rr = lambda w, h, r, y=0.: [(-w / 2, y - h / 2, r), (w / 2, y - h / 2, r), (w / 2, y + h / 2, r), (-w / 2, y + h / 2, r)]
    hold = ext(rr(W, H, 7), 3, (0, 0, -7.4)).xf(Fp) + (ext(rr(W, H, 7), 4.6, (0, 0, -4.6)) - ext(rr(520.8, 110.8, 6, 8.6), 3., (0, 0, -4.7)) - ext(rr(516.4, 106.4, 5, 8.6), 9, (0, 0, -5.))).xf(Fp)
    part('shl.plate_r', 'Rear number plate 520 x 110 with holder', [(hold, 'plastic_black'), (ext(rr(520, 110, 6, 8.6), 1.2, (0, 0, -3.)).xf(Fp), 'plate_white'), (slab(word('mazda 323', 64, 9.5, slant=0), .5, Fp @ T(0, 8.6, -1.8)), 'plastic_black')], TRI, mot='boot', **OWN)
    # ---------------------------------------------------------------- fuel lid: cup behind the opening, hinge
    fuel = rnd(Flat(L['fuel_door']).poly(L['fuel_door']), 14); FU = Flat(L['fuel_door']); P, N, M = loop_frame(FU.lift(fuel, 9.)); FD = A(*LY.FILL)
    depth = 46.; ring = ring_wall(P, N, -M, 22., depth, 1.2); inner = FU.lift(fuel.buffer(1.0), 9.); flo = panel(inner, gap=0., hem=1.8, t=1.2, off=-depth + 1.2, r=0.) - cyl(64, 120, tuple(FD - unit(A(*LY.FILLX)) * 60), tuple(unit(A(*LY.FILLX))))
    hp, hd, *_ = fuel_hinge(L); hp, hd = A(*hp), A(*hd); no = K.nor(K.on(hp[None]))[0]; Fh = frame(tuple(hd), tuple(-A(1, 0, 0)), tuple(hp)); up_ = float(no @ Fh[:3, 1]); sy = 1 if up_ > 0 else -1
    Fi_ = np.linalg.inv(Fh); hg = lambda x: min(float((Fi_ @ np.r_[K.on((Fh @ np.r_[x, 8. * sy, z, 1.])[:3][None])[0], 1.])[1]) * sy for z in (-14., 0., 14.)) - 1.25  # the arm lies against the inside of the lid
    part('shl.fuelhinge', 'Fuel lid hinge', (ext(np.array([(-4, -4), (4, -4), (10, hg(10) - 2.4), (22, hg(22) - 2.2), (36, hg(36) - 2.2), (36, hg(36)), (22, hg(22)), (10, hg(10)), (4, hg(10) - .4), (-4, 2)][::sy]) * [1, sy], 30, (0, 0, -15)) - cyl(4.2, 60, (0, 0, -30))).xf(Fh), SID, 'steel_zinc', mot='fuellid', pg=[680], **E_); part('shl.fuelpin', 'Fuel lid hinge pin and bracket', (cyl(4, 44, (0, 0, -22)) + box(40, 3, 9, (-8, -8 * sy, -20)) + box(40, 3, 9, (-8, -8 * sy, 20)) + box(9, 12, 5, (0, -3 * sy, -19.4)) + box(9, 12, 5, (0, -3 * sy, 19.4))).xf(Fh), SID, 'steel_zinc', mot='body', pg=[680], **E_)
    part('shl.fillercup', 'Filler neck cup', plain(ring + flo), SID, BP, mot='body', pg=[680], **E_)
