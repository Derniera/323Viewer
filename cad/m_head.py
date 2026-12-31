"""BP-ZE cylinder head, valvetrain, head cover, ignition.  Engine frame as in m_bottom."""
from core import *; import layout as L_
from dims import d
from m_bottom import CY, MB, HB, G_OUT, OILR, WAT, DK
SH, SV, SI = 'Engine/Cylinder head', 'Engine/Valve train', 'Engine/Ignition'
GT = 1.2; HZ = DK + GT; TZ = HZ + d.head_h; VA = d.valve_ang; VY = 18.2; VX = 18.0; VZ = HZ + (38 - VX) * tand(VA); STK = 139.5; RB = 18.0
CX = VX + STK * sind(VA); CZ = VZ + STK * cosd(VA); YF, YR = -199., 199.; CAPP = (62., -155.)  # oil filler cap (measured on the owner's photos)
EX = {-1: dict(n='intake', dv=d.valve_in, ds=d.stem_in, L=d.lobe_in - 2 * RB, w=math.radians(68.8), pk=114.), 1: dict(n='exhaust', dv=d.valve_ex, ds=d.stem_ex, L=d.lobe_ex - 2 * RB, w=math.radians(71.), pk=-112.)}
FIRE = [0, 540, 180, 360]  # firing TDC of cyl 1..4 in crank degrees
INP = [(s * p, 0) for p in (46.25, 138.75) for s in (-1, 1)]
IST = [(y, 20.7) for y in (-180.4, -92, 0, 92, 180.4)] + [(y, -40.5) for y in (-139.5, -46.2, 46.2, 139.5)]
EST = [(s * a, b) for a, b in ((164.3, 27.4), (164, -28), (103, 27.5), (67, -31.4)) for s in (-1, 1)] + [(0, 8.2)]
IPZ, EPZ, XI, XE = HZ + 45, HZ + 42, -99., 99.
CVB = [(-116., y) for y in (170.5, 62.2, -59, -199.8)] + [(115.5, y) for y in (169.4, 60.4, -59.5, -200.6)]; CVC = [(8, 1.2), (0, 169.5), (0, -168.5)]  # 1.8: four bolts on either side, three in the valley (gasket and photos); the 1.5 has three in front


def vaxis(s): return A(s * sind(VA), 0, cosd(VA))
def vpt(s, y, t): return A(s * VX, y, VZ) + vaxis(s) * t


def head():
    lo, hi = (-118, -204, HZ - 2), (118, 204, TZ + 24); c = Cast(lo, hi, 1.7)
    sec = [(-72, HZ), (72, HZ), (76, HZ + 14), (86, HZ + 24), (88, HZ + 60), (104, HZ + 92), (107, TZ - 12), (107, TZ), (-107, TZ), (-107, TZ - 12), (-104, HZ + 96), (-88, HZ + 66), (-86, HZ + 26), (-76, HZ + 14)]
    c.ext([(x, z) for x, z in sec], 396, (0, 198, 0), '-y', x='x', r=4)
    c.ext(G_OUT, 15, (0, 0, HZ), r=2, k=6, x='x').box(222, 400, 9, (0, 0, TZ - 4.5), 3, k=5)
    for x, y in CVB: c.cyl(19, 26, (x * .985, y, TZ - 26), r=2, k=6)
    # cam box cavity
    v = Cast(lo, hi, 1.7); v.ext([(-80, HZ + 74, 8), (80, HZ + 74, 8), (81, HZ + 88, 10), (99, HZ + 106, 10), (99, TZ + 60), (-99, TZ + 60), (-99, HZ + 106, 10), (-81, HZ + 88, 10)], 372, (0, 186, 0), '-y', x='x', r=3)
    for i, y in enumerate(CY):
        t = Cast(lo, hi, 1.7) if i == 0 else t
        t.cyl(41, 200, (0, y, HZ + 40), r=1, k=6)
        for s in (-1, 1):
            t.box(74, 23, CZ - HZ - 40, (s * 62, y, (CZ + HZ + 40) / 2), 3, k=5); t.box(60, 9, 60, (s * 22, y, HZ + 96), 3, k=5)
            for u in (-1, 1): p = vpt(s, y + u * VY, 60); t.cyl(38.5, 50, p, vaxis(s), r=1.5, k=6)
            for u in (-1, 1): t.box(7, 30, 40, (s * 14, y + u * 34, HZ + 88), 2.5, k=5)
    for s in (-1, 1): t.box(74, 25, 200, (s * 72, -189.5, HZ + 100), 3, k=5); t.box(64, 16, 200, (s * 72, 192, HZ + 100), 3, k=5)
    for x, y in HB: t.cyl(25, 40, (x, y, HZ + 24), r=1.5, k=5)
    for y in (169.5, 1.2, -168.5): t.cyl(17, 200, (0, y, HZ + 50), r=1, k=5)
    v.cutby(t); c.cutby(v)
    for y, z in INP: c.ext(slot(68, 50)[0], 34, (XI, y, IPZ + z), 'x', x='y', r=2, k=8); c.ext(slot(66, 47)[0], 34, (XE, y, EPZ + z), '-x', x='y', r=2, k=8)
    for y, z in IST: c.cyl(21, 40, (XI, y, IPZ + z), 'x', r=2, k=7)
    for y, z in EST: c.cyl(23, 40, (XE, y, EPZ + z), '-x', r=2, k=7)
    c.box(150, 22, 74, (18, 190, HZ + 52), 6, k=8); c.cyl(62, 18, (52, 185, HZ + 62), 'y', r=3, k=8)  # thermostat end
    # water jacket
    w = Cast(lo, hi, 1.7); w.box(150, 372, 40, (0, 0, HZ + 36), 12); w.cyl(24, 40, (71, 165, HZ + 60), 'y', k=8); n = Cast(lo, hi, 1.7)
    for x, y in HB: n.cyl(23, 120, (x, y, HZ), r=1, k=3)
    for y in CY:
        n.ell(96, 96, 62, (0, y, HZ - 2), k=4); n.cyl(26, 120, (0, y, HZ), r=1, k=4)
        for s in (-1, 1):
            for u in (-1, 1): n.cap(vpt(s, y + u * VY, 0), vpt(s, y + u * VY, 70), 22, k=4)
    pin, pex = [], []
    for y in CY:
        for u in (-1, 1):
            a = [vpt(-1, y + u * VY, 2), vpt(-1, y + u * VY, 16), (-46, y + u * 16, HZ + 42), (-72, y + u * 11, IPZ), (XI - 6, y + u * 9, IPZ)]; b = [vpt(1, y + u * VY, 2), vpt(1, y + u * VY, 14), (44, y + u * 16, HZ + 37), (70, y + u * 11, EPZ), (XE + 6, y + u * 9.4, EPZ)]
            pin.append((a, [29.5, 28, 29, 32, 34])); pex.append((b, [25, 24.5, 26, 29, 30.5]))
    for q, dd in pin + pex: n.pipe(q, 1, dd=[z + 9 for z in dd], Rb=14, k=3)
    w.cutby(n); c.cutby(w)
    for q, dd in pin + pex: c.pipe(q, 1, dd=dd, Rb=14, sub=True, k=1.5)
    b = c.mesh(tol=.24).cut('-z', -HZ).cut('y', YR).cut('-y', -YF)
    ht = CS.batch_hull([CS([circ(66)])] + [CS([circ(22, a, -b_)]) for a, b_ in TB]); b = b + S(MF.extrude(ht, TSY + 3)).xf(frame('y', 'x', (52, YR - 3, HZ + 62)))
    b = b.cut('x', 111 if False else 125)
    X = [box(300, 600, 100, (0, 0, TZ + 50)) - U([box(74, 26, 200, (s * CX, y, TZ)) for s in (-1, 1) for y in CY] + [box(66, 30, 200, (s * CX, -192, TZ)) for s in (-1, 1)] + [cyl(41, 400, (0, y, HZ)) for y in CY])]
    X += [box(300, 600, 60, (0, 0, CZ + 30))] if True else []
    X += [cyl(26, 420, (s * CX, -205, CZ), 'y', lab='camshaft journal bore 26') for s in (-1, 1)] + [cyl(32, b - a, (s * CX, a, CZ), 'y', log=False) for s in (-1, 1) for a, b in zip([-181] + [y + 10.6 for y in CY], [y - 10.6 for y in CY] + [182])] + [cyl(48, 15, (s * CX, YF - 1, CZ), 'y', lab='camshaft oil seal 48') for s in (-1, 1)] + [cyl(48, 26, (CX, YR + 1, CZ), '-y', lab='distributor bore 48')]
    for y in CY:
        X += [ext([(-39, HZ - 1), (39, HZ - 1), (38, HZ), (5, HZ + 33 * tand(VA), 6), (-5, HZ + 33 * tand(VA), 6), (-38, HZ)], 90, (0, y + 45, 0), '-y', x='x') & cyl(82.4, 30, (0, y, HZ - 1), lab='combustion chamber'), cyl(27, 260, (0, y, HZ + 52), lab='spark plug well'), cyl(22, 40, (0, y, HZ + 40), lab='plug seat'), cyl(14, 60, (0, y, HZ + 5), lab='M14x1.25 spark plug')]
        for s in (-1, 1):
            for u in (-1, 1): a = vaxis(s); g = lambda t: vpt(s, y + u * VY, t); X += [cyl(EX[s]['dv'] + .6, 5, g(-3.2), a, log=False), cyl(EX[s]['dv'] + 3.2, 6, g(.4), a, lab='valve seat pocket'), cyl(30.02, 90, g(66), a, lab='lifter bore 30'), cyl(32, 30, g(56.75), a, lab='spring seat'), cyl(11, 40, g(28), a, lab='valve guide bore')]
    X += [cyl(12.4, 120, (x, y, HZ - 1), lab='head bolt hole') for x, y in HB] + [cyl(24, 80, (x, y, HZ + 63), lab='head bolt seat') for x, y in HB] + [cyl(r_, 24, (x, y, HZ - 1), lab='coolant passage') for x, y, r_ in WAT] + [ext(slot(L, w_, 0, 0, a), 80, (x, y, HZ - 1), 'z', x='x') for x, y, L, w_, a in OILR if abs(x) > 55]
    X += [cyl(57, 17, (s * CX, y + u * VY - 8.5, CZ), 'y', log=False) for s in (-1, 1) for y in CY for u in (-1, 1)]
    X += [cyl(6.8, 26, (XI - 1, y, IPZ + z), 'x', lab='M8x1.25 intake stud') for y, z in IST] + [cyl(8.8, 30, (XE + 1, y, EPZ + z), '-x', lab='M10x1.25 exhaust stud') for y, z in EST]
    X += [cyl(5, 20, (x, y, TZ + 1), '-z', lab='M6x1.0 head cover') for x, y in CVB] + [cyl(5, 20, (x, y, CZ + 12), '-z', lab='M6x1.0 head cover') for x, y in CVC] + [cyl(5, 30, (s * CX + u * 19.5, y, CZ + 1), '-z', lab='M7 cam cap') for s in (-1, 1) for u in (-1, 1) for y in CAPB]
    X += [cyl(54, 9, (52, YR + TSY + 1, HZ + 62), '-y', lab='thermostat seat 54'), cyl(44, TSY + 1.5, (52, YR + TSY + 1, HZ + 62), '-y'), cyl(22, 30, (71, YR + 1, HZ + 60), '-y', lab='coolant outlet'), *[cyl(6.8, 26, (52 + a, YR + TSY + 1, HZ + 62 + b), '-y', lab='M8x1.25') for a, b in TB], cyl(6.8, 24, (-40, YR + 1, HZ + 92), '-y', lab='M8x1.25'), cyl(18, 34, (-20, YR + 1, HZ + 40), '-y', lab='heater outlet')]
    X += [box(40, 60, 200, (XI - 20, 0, IPZ))] and [box(30, 420, 72, (XI - 15, 0, IPZ - 9)), box(30, 420, 74, (XE + 15, 0, EPZ - 5))]
    X += [cyl(5, 18, (x, YF - 1, z), 'y', lab='M6x1.0 seal plate') for x, z in SPB] + [cyl(6.8, 24, (-110, 201, HZ + 84), '-y', lab='M8x1.25 lifting eye')]
    return (b - X) + (cyl(24, 27, (100, -181, 314), 'x', r=1) - cyl(6.8, 22, (128, -181, 314), '-x', lab='M8x1.25 front lifting eye')) + (cyl(26, 32, (-110, 167, 291.7), 'y', r=1) + box(24, 31, 24, (-100, 183, 291.7), 3) - cyl(6.8, 24, (-110, 201, 291.7), '-y', lab='M8x1.25 rear lifting eye') - cyl(24, 40, (71, 165, HZ + 60), 'y'))  # bosses estimated, eyes measured


CAPY = [-190] + CY; CAPB = [-184.6] + CY  # cam caps: centre and bolt position
TB = ((-26, 25), (26, -25))  # thermostat cover bolts from the thermostat centre (x, z)
TSY = 31.  # the thermostat housing stands out from the rear face of the head (manual page E-7)
SPB = [(-82, HZ + 62), (82, HZ + 62), (-100, HZ + 104), (100, HZ + 104), (-26, HZ + 112), (26, HZ + 112)]


def lift(a, L, w): u = np.abs(a) / w; return np.where(u < 1, L * (1 - u * u) ** 2, 0.)


def lobe(L, w, b):
    t = np.linspace(-pi, pi, 144, endpoint=False); h = lift(t, L, w); u = t / w; dh = np.where(np.abs(u) < 1, -4 * L * u * (1 - u * u) / w, 0.)
    x = (RB + h) * np.sin(t) + dh * np.cos(t); z = (RB + h) * np.cos(t) - dh * np.sin(t); q = np.c_[x, z]; return ext(q if area2(q) > 0 else q[::-1], b, mid=True, a='-y', x='x', c=.4)


def cam(s):
    e = EX[s]; J = d.cam_j; L = [cyl(J, 383 if s > 0 else 388, (0, -200, 0), 'y', log=False)] + [cyl(29, b - a, (0, a, 0), 'y', log=False) for a, b in zip([-173] + [y + 12 for y in CY], [y - 12 for y in CY] + [176 if s > 0 else 180])]
    L += [cyl(J, 24, (0, y - 12, 0), 'y', lab='cam journal') for y in CY] + [cyl(J, 20, (0, -198 + 2, 0), 'y', lab='front cam journal'), cyl(31.5, 3.5, (0, -176, 0), 'y'), cyl(31.5, 3.5, (0, CY[0] - 16, 0), 'y') if False else cyl(30, 3, (0, -172.5, 0), 'y'), hexa(24, 13, (0, -92.5 - 6.5, 0), 'y', c=0)]
    L += [cyl(34.1, 24, (0, -219, 0), 'y', lab='seal journal 34'), cyl(24, 6, (0, -225, 0), 'y', lab='pulley spigot 24')]
    for i, y in enumerate(CY):
        beta = 180 + s * VA; pk = FIRE[i] + 360 + e['pk']; n0 = beta - pk / 2
        for u in (-1, 1): L.append(lobe(e['L'], e['w'], 14).rot('y', n0).at(0, y + u * VY, 0))
    c = U(L) - [cyl(10.8, 40, (0, -226, 0), 'y', lab='M12x1.25'), cyl(6, 460, (0, -180, 0), 'y', log=False), cyl(4, 12, (0, -226, 9), 'y', lab='pulley dowel')]
    if s > 0: c = c - [box(30, 14, 5, (0, 183.4, 0))]
    return c


def valve(s):
    e = EX[s]; D, q = e['dv'], e['ds']; v = rev([(0, 0), (D / 2, 0), (D / 2, 1.1), (D / 2 - 2.0, 3.1), (q / 2 + 3.2, 6.6), (q / 2 + .9, 12), (q / 2, 19), (q / 2, 95.2), (q / 2 - .7, 95.6), (q / 2 - .7, 97.2), (q / 2, 97.6), (q / 2, 101.4), (q / 2 - .5, 102), (0, 102)], lab='valve')
    return v


VF = TZ + 15.  # floor of the spark plug valley (cover bolts measured)
PCVP, PCVA = A(-94., -172.4, TZ + 35.7), unit(A(-.93, .04, .365))  # crankcase ventilation valve on the rear slope of the intake ridge (axis from three photos)


def cover():
    """head cover of the BP 1.8 (photos of 323 BA engines, reference/vics): two high cam ridges, narrow valley, hood over the belt pulleys"""
    lo, hi = (-156, -270, TZ - 34), (156, 212, TZ + 86); c = Cast(lo, hi, 1.8); c.box(206, 396, 26, (0, 0, TZ + 8), 5, k=6)
    c.ext([(-109, TZ), (-111, TZ + 12, 10), (-109.5, TZ + 31, 24), (-96, TZ + 51, 32), (-52, TZ + 65, 28), (-28, TZ + 63, 9), (-24, TZ + 30, 5), (-23, TZ)], 398, (0, 196, 0), '-y', x='x', r=7, k=5)
    c.ext([(23, TZ), (24, TZ + 30, 5), (28, TZ + 63, 9), (52, TZ + 65, 28), (96, TZ + 52, 32), (109.5, TZ + 31, 24), (111, TZ + 12, 10), (108, TZ)], 382, (0, 180, 0), '-y', x='x', r=7, k=5); c.cyl(60, 28, (CX, 171, CZ), 'y', r=3, k=6)
    h = Cast(lo, hi, 1.8); h.ext([(-132, TZ - 26, 8), (-146, CZ + 16, 50), (-124, CZ + 74, 44), (60, CZ + 74, 60), (128, CZ + 73, 46), (146, CZ + 10, 44), (132, TZ - 26, 8)], 64, (0, -198, 0), '-y', x='x', r=12); c.join(h, 13)
    c.box(56, 392, 24, (0, -2, VF - 12), 3, k=4); v = Cast(lo, hi, 1.8); v.box(45, 372, 100, (-.5, 24, VF + 50), 7); c.cutby(v, 6)  # valley of the spark plugs
    w = Cast(lo, hi, 1.8); w.ext([(-32, -212), (-32, -120), (40, -212)], 60, (0, 0, TZ + 12), 'z', x='x', r=2).plane((.0375, .459, .8877), (.0375 * -24 + .459 * -152 + .8877 * (VF + 6))); c.join(w, 11)  # facet between hood and intake ridge
    c.cap((105, -199, TZ + 2), (101, -196, TZ + 52), 50, 44, k=12)  # solid round the sunken bolt
    c.cyl(54, 8, (CAPP[0], CAPP[1], CZ + 58), r=2, k=5).cyl(24, 16, PCVP - PCVA * 8, PCVA, r=2, k=5)
    for x, y in CVB: c.cyl(20, 17, (x, y, TZ), r=2, k=5)
    v = Cast(lo, hi, 1.8)
    for x, y in CVB: v.cap((x + (3 if x > 0 else -3), y, TZ + 28), (x + (3 if x > 0 else -3), y, TZ + 100), 23 if x > 0 else 21)
    v.box(50, 42, 90, (138.5, -189.5, TZ + 62), 9)  # the pocket of the front bolt at the belt end is open to the front
    v.cyl(20, 60, (0, -168.5, VF), r=1); c.cutby(v, 5); K = Cast(lo, hi, 1.8)  # room for the lobes, caps and cap bolts
    for s in (-1, 1):
        K.cyl(2 * (RB + EX[s]['L'] + 2.4), 350, (s * CX, -172, CZ), 'y', r=3).cyl(64, 24, (s * CX, -202, CZ), 'y', r=2)
        K.box(57, 28, 36, (s * CX, -188, CZ + 2), 3)
        for y in CAPB: K.box(57, 24, 36, (s * CX, y, CZ + 2), 3).cyl(16, 30, (s * CX - 19.5, y, CZ - 6), r=2).cyl(16, 30, (s * CX + 19.5, y, CZ - 6), r=2)
    K2 = K.copy(); K2.D = K2.D - 3.4; c.join(K2, 4); i = c.copy(); i.D = i.D + 4.2; i.join(K, 2); k = Cast(lo, hi, 1.8)
    for y in CY: k.cyl(41, 100, (0, y, TZ - 10), r=1)
    for x, y in CVB: k.cyl(34 if (x > 0 and y < -190) else 16, 60, (x, y, TZ - 10), r=1)
    for x, y in CVC: k.cyl(16, 90, (x, y, TZ - 10), r=1)
    i.cutby(k); b = c.mesh(tol=.12) - i.mesh(tol=.15)
    b = b - [box(330, 398, 60, (0, 1, TZ + .8 - 30)), box(330, 76, 80, (0, -226, TZ + .8 - 40)), box(262, 41, 60, (0, -227.5, TZ - 10))]
    X = [cyl(30, 90, (0, y, TZ - 5), lab='spark plug hole') for y in CY] + [cyl(6.8, 90, (x, y, TZ - 5), lab='cover bolt hole') for x, y in CVB + CVC] + [cyl(15, 60, (x, y, TZ + 15)) for x, y in CVB] + [cyl(36, 60, (CAPP[0], CAPP[1], CZ + 30), lab='oil filler 36'), cyl(49, 60, (CX, 170, CZ), 'y'), cyl(14, 34, PCVP - PCVA * 24, PCVA, lab='PCV valve'), cyl(6.4, 40, (-83.2, 172, CZ + 34), 'y', lab='breather')]
    b = (b - X) + tub(9, 6.4, 24, (-83.2, 188, CZ + 34), 'y')
    o = c.copy(); o.D = o.D - 1.; return b, (letters('DOHC 16-VALVE', 13, (-57, -7, TZ + 57), 30) + letters('mazda', 16, (62, 4, TZ + 57), 30)) & o.mesh(tol=.1)  # raised 1 mm, following the ridge, black


def letters(txt, h, p, t):
    """raised lettering, stroke font on a barrel top; reads left to right along +y when seen from the front"""
    F = {'D': [[(0, 0), (0, 1), (.62, 1), (.8, .8), (.8, .2), (.62, 0), (0, 0)]], 'O': [[(.15, 0), (0, .2), (0, .8), (.15, 1), (.65, 1), (.8, .8), (.8, .2), (.65, 0), (.15, 0)]], 'H': [[(0, 0), (0, 1)], [(.8, 0), (.8, 1)], [(0, .5), (.8, .5)]], 'C': [[(.8, .2), (.65, 0), (.15, 0), (0, .2), (0, .8), (.15, 1), (.65, 1), (.8, .8)]],
         '1': [[(.2, 0), (.2, 1)]], '6': [[(.75, 1), (.15, 1), (0, .8), (0, .2), (.15, 0), (.65, 0), (.8, .15), (.8, .4), (.65, .55), (0, .55)]], '-': [[(.05, .5), (.45, .5)]], 'V': [[(0, 1), (.4, 0), (.8, 1)]], 'A': [[(0, 0), (.4, 1), (.8, 0)], [(.16, .35), (.64, .35)]], 'L': [[(0, 1), (0, 0), (.7, 0)]], 'E': [[(.75, 0), (0, 0), (0, 1), (.75, 1)], [(0, .5), (.65, .5)]],
         'm': [[(0, 0), (0, .72), (.95, .72), (.95, 0)], [(.48, 0), (.48, .72)]], 'a': [[(.05, .72), (.75, .72), (.75, 0), (.05, 0), (.05, .4), (.75, .4)]], 'z': [[(0, .72), (.75, .72), (0, 0), (.75, 0)]], 'd': [[(.75, 1), (.75, 0), (0, 0), (0, .72), (.75, .72)]], ' ': []}
    w = {'1': .4, '-': .5, 'm': 1.0}; adv = sum((w.get(ch, .8) + .28) for ch in txt); L = []; u = -adv / 2
    for ch in txt:
        for st in F[ch]:
            for a, b in zip(st[:-1], st[1:]):
                a, b = A(u + a[0], a[1] - .5) * h, A(u + b[0], b[1] - .5) * h; n = b - a; q = np.hypot(*n); L.append(box(q + h * .17, h * .17, t, (0, 0, 0)).rot('z', math.degrees(math.atan2(n[1], n[0]))).at(*(a + b) / 2, 0))
        u += w.get(ch, .8) + .28
    s = U(L); s.t = None; return s.rot('z', 90).at(*p)


def build():
    from m_bottom import SY
    g = region(prof(G_OUT)[0], neg=[(circ(84.4, 0, y), None) for y in CY] + [(circ(12.6, x, y), None) for x, y in HB] + [(circ(r_ + .4, x, y), None) for x, y, r_ in WAT] + [(np.array([(x, y)]) + slot(L, w, 0, 0, a)[0], None) for x, y, L, w, a in OILR])
    part('eng.headgasket', 'Cylinder head gasket', ext(g, GT, (0, 0, DK)), SH, 'gasket_steel', mot='eng', src='P', dims=['bore_pitch'], note='Outline and all holes measured from a gasket photo.')
    part('eng.head', 'Cylinder head', head(), SH, 'alu_cast', mach=[((0, 0, -1), -HZ), ((0, 0, 1), TZ), ((0, 0, 1), CZ), ((0, 1, 0), YR), ((0, -1, 0), -YF), ((1, 0, 0), XE), ((-1, 0, 0), -XI)], mot='eng', src='P/D', pg=[68, 69], dims=['head_h', 'cam_cc', 'valve_ang', 'bore_pitch'], note='Port and stud pattern measured from gasket photos; inner water jacket simplified.')
    order = ['8', '6', '9', '4']; bolt('HB11x103b', [(x, y, HZ + 65) for x, y in HB], '-z', (76, 81), SH, 'eng', n='Cylinder head bolt', pg=69); part('eng.headwashers', 'Head bolt washers', U([tub(22, 11.6, 2, (x, y, HZ + 63)) for x, y in HB]), SH, 'steel_dark', mot='eng')
    for s in (-1, 1):
        e = EX[s]; n = e['n']; g1 = valve(s); up = vaxis(s)
        sp = spring(4.0, 21.6, 38.0, 6.6, n=24, k=8); ret = rev([(4.6, 0), (9.2, 0), (9.2, 2), (14, 2), (14, 4.4), (12, 5.2), (3.9, 5.2)]); cot = tub(8.6, e['ds'] - .8, 5) - box(30, 1.2, 30); gd = tub(11, e['ds'] + .05, 43.5, c=.6); sl = rev([(5.5, 0), (6.8, 0), (6.8, 8), (5.2, 9.4), (3.05, 9.4), (3.05, 5.7), (5.5, 5.7)])
        hla = rev([(0, 24.6), (14.2, 24.6), (14.99, 23.8), (14.99, 0), (13.4, 0), (13.4, 21.8), (9, 21.8), (9, 5.6), (0, 5.6)], lab='lifter'); st = rev([(e['dv'] / 2 + .72, 0), (e['dv'] / 2 + 1.6, 0), (e['dv'] / 2 + 1.6, 6), (e['dv'] / 2 - 2.4, 6), (e['dv'] / 2 - 2.4, 3.12)])
        for i, y in enumerate(CY):
            for u in (-1, 1):
                k = f'{n[:2]}{i + 1}{"a" if u < 0 else "b"}'; F = frame(up, 'y', vpt(s, y + u * VY, 0)); m = f'v{n[:2]}{i + 1}'
                part(f'eng.valve_{n}', f'{n.capitalize()} valve, cyl {i + 1}', g1, SV, 'steel_valve' if s < 0 else 'steel_exv', at=F, mot=m, src='C', dims=['valve_in' if s < 0 else 'valve_ex', 'valve_len', 'stem_in' if s < 0 else 'stem_ex'])
                part('eng.valvespring', 'Valve spring', sp, SV, 'steel_spring', at=F @ T(0, 0, 58.4), mot=f'{m}s', src='S', note='Free length 46.26 mm; installed about 38 mm.'); part('eng.springseat', 'Lower spring seat', rev([(7.4, 0), (15.2, 0), (15.2, 1.6), (7.4, 1.6)]), SV, 'steel_dark', at=F @ T(0, 0, 56.8), mot='eng')
                part('eng.retainer', 'Spring retainer', ret, SV, 'steel', at=F @ T(0, 0, 94), mot=m); part(f'eng.keepers_{n}', 'Valve keepers', cot, SV, 'steel_dark', at=F @ T(0, 0, 94.2), mot=m)
                part(f'eng.guide_{n}', 'Valve guide', gd, SV, 'iron_mach', at=F @ T(0, 0, 32), mot='eng', src='S', note='Protrusion above the spring seat 18.3-18.9 mm.'); part('eng.stemseal', 'Valve stem seal', sl, SV, 'rubber_green', at=F @ T(0, 0, 70), mot='eng')
                part('eng.hla', 'Hydraulic lifter (HLA) 30 mm', hla, SV, 'steel_polished', at=F @ T(0, 0, STK - RB - 24.6), mot=m, src='E', pg=[71]); part(f'eng.seat_{n}', 'Valve seat insert', st, SV, 'steel_dark', at=F @ T(0, 0, .4), mot='eng')
        part(f'eng.cam_{n}', f'{n.capitalize()} camshaft', cam(s).at(s * CX, 0, CZ), SV, 'iron_mach', mot='cam_in' if s < 0 else 'cam_ex', src='S', pg=[70, 71, 72], dims=['cam_j', 'lobe_in' if s < 0 else 'lobe_ex', 'cam_cc'], note='Journal and lobe heights are factory data; the profile between is calculated for a flat lifter.')
        part(f'eng.camseal_{n}', 'Camshaft oil seal 34x48x8', tub(48, 34.8, 7.6, (s * CX, YF - .2, CZ), 'y') + tub(40, 33.8, 2, (s * CX, YF + 2.6, CZ), 'y'), SV, 'rubber_brown', mot='eng', src='M', pg=[72])
        for j, y in enumerate(CAPY):
            wd, yc = (21, y) if j else (22, -188.); q = box(53, wd, 24, (s * CX, yc, CZ + 12)) - box(80, 40, 20, (s * CX, yc, CZ + 26)) + (cyl(36, wd, (s * CX, yc - wd / 2, CZ), 'y').cut('-z', -CZ)); q = q - [cyl(26, 40, (s * CX, yc - 20, CZ), 'y', lab='cam cap bore 26')] - [cyl(7.4, 40, (s * CX + u * 19.5, CAPB[j], CZ - 5), lab='cap bolt hole') for u in (-1, 1)]
            if j == 0: q = q - cyl(48, 8.2, (s * CX, -199.6, CZ), 'y') + (tub(60, 48, 8.4, (s * CX, -199, CZ), 'y').cut('-z', -CZ))
            part(f'eng.camcap.{n[0]}{j + 1}', f'Camshaft cap {n[0].upper()}{j + 1}', q, SV, 'alu_cast', mot='eng', pg=[71]); bolt('FB7x38' if False else 'FB6x38', [(s * CX + u * 19.5, CAPB[j], CZ + 16) for u in (-1, 1)], '-z', (11.3, 14.2), SV, 'eng', n='Camshaft cap bolt', pg=71)
    ho = [(x * .955, y) for x, y in []]
    from shapely.geometry import Polygon
    o = prof([(-104, -188, 6), (104, -188, 6), (104, 196, 6), (-104, 196, 6)])[0]; r = region(rrect(214, 398, 8)[0], *[circ(17, x, y) for x, y in CVB]) - region(rrect(204, 388, 6)[0]) + region(rrect(8, 390)[0], *[circ(41, 0, y) for y in CY], *[circ(17, 0, y) for x, y in CVC]); r = r - region(*[circ(31, 0, y) for y in CY], *[circ(7, x, y) for x, y in CVB + CVC])
    part('eng.covergasket', 'Head cover gasket', ext(r, .8, (0, 0, TZ)), SH, 'rubber', mot='eng', src='P', pg=[62])
    cv_, lt_ = cover(); part('eng.cover', 'Cylinder head cover', [(cv_, 'paint_silver'), (lt_, 'paint_black')], SH, mot='eng', src='P', pg=[62], note='Painted silver with black lettering as on your car. 1.8 cover: four bolts in front, four behind, three in the valley. The 1.5 cover has three in front, their gaskets differ.'); bolt('FB6x25', [(x, y, TZ + 15) for x, y in CVB], '-z', (5.0, 8.8), SH, 'eng', n='Head cover bolt', pg=62); bolt('FB6x35', [(x, y, VF + .05) for i, (x, y) in enumerate(CVC)], '-z', (5.0, 8.8), SH, 'eng', n='Head cover bolt, spark plug valley', pg=62)
    cap = rev([(0, 5), (17.5, 5), (17.5, 14), (28.5, 14), (30.5, 17), (30.5, 28), (28, 31.5), (19, 32), (18, 30.6), (0, 30.6)], lab='oil filler cap') - [cyl(24, 40, (39.2 * cosd(a), 39.2 * sind(a), 12)) for a in np.arange(7) * 360 / 7 + 12]
    part('eng.oilcap', 'Oil filler cap', cap.at(CAPP[0], CAPP[1], CZ + 52), SH, 'plastic_black', mot='eng'); P_ = PCVP; a = PCVA; part('eng.pcv', 'PCV valve (crankcase ventilation)', [(cyl(22, 2.6, tuple(P_ + a * 8.1), tuple(a), c=.8) + cyl(13.8, 14, tuple(P_ - a * 5), tuple(a)), 'rubber'), (cyl(16.6, 4.4, tuple(P_ + a * 10.6), tuple(a), c=.7), 'plastic_amber'), (cyl(15.6, 8, tuple(P_ + a * 14.9), tuple(a), c=.8), 'plastic_black'), (cyl(12, 24, tuple(P_ - a * 10), tuple(a), c=1) + cyl(12.4, 22, tuple(P_ + a * 22), tuple(a), c=1), 'steel_zinc')], SH, mot='eng', src='P', pg=[62], note='Press-fitted in a rubber grommet. It must rattle when shaken.')
    part('eng.camplug', 'Camshaft blind cap (intake, gearbox end)', rev([(0, 0), (12.9, 0, 2), (13.05, 9), (11.8, 9), (11.8, 1.6), (0, 1.6)], (-CX, YR - 1, CZ), '-y'), SH, 'steel_zinc', mot='eng')
    # ignition
    pl = [(cyl(14, 19, (0, 0, 0), c=1, log=False), 'thread_s:1.25'), (cyl(12, 3, (0, 0, -2.5)) + hexa(16, 11, (0, 0, 21), 'z', c=.8) + cyl(19, 3, (0, 0, 18.6), c=.5) + cyl(14.5, 6, (0, 0, 31), d2=11) + pipe([(5, 0, -2), (5, 0, -5.6), (0, 0, -5.6)], 2, Rb=2, log=False), 'steel'), (rev([(0, -3), (2.2, -3), (3.2, 2), (5, 36), (5, 60, 1), (0, 60)], log=False), 'ceramic'), (cyl(2.5, 2.6, (0, 0, -4.2)) + cyl(6, 10, (0, 0, 60), c=1), 'steel_polished')]
    # plug boots: rubber plate on the valley floor, oval grip, tapered outlet that rises towards the gearbox end (grip, outlet and leads 1 and 2 measured on photos 1 and 9)
    TU = [-10.1, 3.9, 13.2, 5.1]; na = unit(A(0, 20, 7)); gr = CS([[(9.8 * cosd(a), -4.2 + 11 * sind(a)) for a in np.arange(0, 360, 9)]])
    boot = [(rev([(0, 14), (11, 14), (11, 62), (8, 70), (8, 93.6), (16.2, 93.6), (16.2, 95.55), (18.4, 95.55), (18.4, 97.4, 1), (13.6, 103.5, 2), (10.6, 107, 1.5), (10.6, 110), (0, 110)]) + ext(gr, 9.6, (0, 0, 107), c=1.6) + cyl(15, 17, tuple(A(0, 6, 108.9)), tuple(na), d2=10) + cyl(9.8, 8, tuple(A(0, 6, 108.9) + na * 16), tuple(na), c=.6) - cyl(10, 60, (0, 0, 10)) - cyl(8.05, 40, tuple(A(0, 6, 108.9) + na * 4), tuple(na)), 'rubber')]
    for i, y in enumerate(CY):
        z0 = HZ + 21.5; part('ign.plug', f'Spark plug, cyl {i + 1}', pl, SI, at=T(0, y, z0 - .1), mot='eng', src='M', pg=[375], tq=[15, 22], note='M14x1.25, 16 mm spanner, gap 1.0-1.1 mm, 15-22 Nm.'); part('ign.boot', f'Plug boot, cyl {i + 1}', boot, SI, at=T(0, y, z0 + 32) @ np.block([[np.array([[cosd(TU[i]), sind(TU[i])], [-sind(TU[i]), cosd(TU[i])]]), np.zeros((2, 2))], [np.zeros((2, 2)), np.eye(2)]]), mot='eng', src='P', pg=[62], note='Shape and height measured on photos of your car.')
    # distributor on the intake cam, gearbox end
    dz, dx, y0 = CZ, CX, YR  # lengths from the flange to the plug and the cap measured on the owner's photos
    DB = [((tub(47.8, 31, 14, (dx, y0 - 13.5, dz), 'y', lab='spigot 48') + cyl(52, 20, (dx, y0, dz), 'y') + cyl(68, 52, (dx, y0 + 12, dz), 'y', r=5) + ext(prof([(-45, -11, 10), (45, -11, 10), (45, 11, 10), (-45, 11, 10)])[0], 9, (dx, y0 + 4, dz + 9), 'y', x=(1, 0, .1)) + cyl(58, 7, (dx, y0 + 2, dz), 'y')) - [cyl(8.6, 40, (dx + k * 32, y0 - 5, dz + 9 + 3.2 * k), 'y') for k in (-1, 1)] - cyl(12.4, 90, (dx, y0 - 14, dz), 'y') - tub(58, 14, 30, (dx, y0 + 44, dz), 'y') - box(60, 60, 30, (dx - 12, y0 + 52, dz + 34.6)), 'alu_cast'), ((cyl(80, 26, (dx, y0 + 60, dz), 'y', r=4) + box(46, 14, 26, (dx - 12, y0 + 79, dz + 27), 2)) - cyl(66, 40, (dx, y0 + 50, dz), 'y') - box(41.4, 20, 18.4, (dx - 12, y0 + 71.9, dz + 31)) + U([cyl(13, 18, (dx + 45 * cosd(a), y0 + 68.2, dz + 45 * sind(a)), 'y', c=1) for a in (45, 225)]), 'plastic_black')]
    part('ign.distshaft', 'Distributor shaft and rotor arm', [(cyl(12, 102, (dx, y0 - 15, dz), 'y', c=.5) + box(24, 7, 4.8, (dx, y0 - 19.2, dz)) + cyl(24, 5, (dx, y0 - 15.8, dz), 'y'), 'steel'), (cyl(20, 12.4, (dx, y0 + 87.2, dz), 'y', c=1) + box(12, 8, 30, (dx, y0 + 94, dz + 8), 2), 'plastic_brown')], SI, mot='cam_ex', src='E', pg=[376, 377], note='The tongue fits the slot in the end of the exhaust camshaft.')
    TW = [(-22, 4), (-22, -38), (11, 0), (11, -42)]  # towers of the cap for cylinders 1 to 4, seen from the gearbox end (measured on the owner's photos)
    cp = rev([(37, 0), (41, 0), (41, 8), (39.4, 24, 5), (0, 26), (0, 22.6), (36, 21, 4), (37, 7)], (dx, y0 + 86.2, dz), 'y') + (ext(prof([(-34, -56, 14), (26, -56, 14), (26, 17, 14), (-34, 17, 14)])[0], 14, (dx, y0 + 100, dz), 'y', x=(1, 0, 0)) - cyl(72, 60, (dx, y0 + 74, dz), 'y').cut('-y', -(y0 + 107))) + U([cyl(17, 24, (dx + a, y0 + 112, dz + b), 'y', c=1) for a, b in TW]) + U([cyl(13, 9, (dx + 45 * cosd(a), y0 + 86.2, dz + 45 * sind(a)), 'y') for a in (45, 225)])  # lugs of the screws: the upper one seen in photo 1
   
    part('ign.distributor', 'Distributor with ignition coil', DB, SI, mot='eng', src='M/P', pg=[376, 377], note='Driven by the exhaust camshaft, two bolts. Contains coil, ignition module and position sensor. Place of plug and cap measured on photos of your car.'); part('ign.cap', 'Distributor cap', cp, SI, 'plastic_black', mot='eng', src='P', pg=[377])
    bolt('FB8x25', [(dx + k * 32, y0 + 13, dz + 9 + 3.2 * k) for k in (-1, 1)], '-y', (19, 25), SI, 'eng', n='Distributor bolt', pg=376); bolt('SC5x20', [(dx + 45 * cosd(a), y0 + 95.2, dz + 45 * sind(a)) for a in (45, 225)], '-y', (1.0, 1.9), SI, 'eng', n='Distributor cap screw', pg=377)
    # leads from the boots over the cover, through the holder at the gearbox end and in an arch down to the cap: measured on the owner's photos
    zt = HZ + 21.5 + 32 + 108.9; YK = 190.; dirs = [(-.55, .05, .83), (-.62, .25, .74), (-.2, .05, .97), (-.05, .45, .89)]
    VIA = [[(-5.6, -107.2, 378.8), (-7.6, -92.7, 381.6), (-8, -73.7, 386), (-9.2, -55, 387.7), (-9.9, -33, 389.2), (-9.4, -5.7, 390.6), (-9, 20, 390.3), (-7.2, 48, 389.7), (-6, 75, 389.4), (-5.9, 94, 389.4), (-3.6, 120, 389.8), (-3, 145, 388.8), (-4.8, 170, 386.8)],
           [(2.2, -14, 378), (2.4, 0, 380.8), (0, 20, 381.4), (-3.2, 44, 381), (-4.9, 70, 380.8), (-7.6, 94, 381), (-10.4, 120, 382), (-12.6, 146, 383.6), (-15.8, 170, 383.8)], [(7.4, 77.7, 379), (9.8, 94, 380.5), (12, 115, 381.6), (14, 134, 382), (14.9, 150, 382.2), (14.4, 171, 383.2)], [(2.8, 170.5, 378.9), (2.6, 182, 380.6)]]; LP = []
    L_.OWNP.extend([tuple(L_.e2v(*q)) for v in VIA for q in v])
    for i, (y, (a, b), dr, via) in enumerate(zip(CY, TW, dirs, VIA)):
        r = unit(A(*dr)); p = A(dx + a, y0 + 151, dz + b); m = [A(*L_.v2e(*q)) - A(0, 0, 1.6 * (i == 3)) for q in L_.own(f'ign.{i + 1}', 4, 20, 24)]; m = [q for q in m if np.linalg.norm(q - (p + r * 23)) > 24]; q = [tuple(A(0, y, zt) + A(sind(TU[i]) * (6 + na[1] * s), cosd(TU[i]) * (6 + na[1] * s), na[2] * s)) for s in (6, 15, 23)] + [*via, *[tuple(v) for v in m], tuple(p + r * 34), tuple(p + r * 23), tuple(p + r * 10)]
        bt = (cyl(20.5, 40, tuple(p - A(0, 35, 0)), 'y', c=2) - cyl(17.3, 21, tuple(p - A(0, 36, 0)), 'y')) + sph(20.5, tuple(p + A(0, 1, 0))) + (cyl(17, 24, tuple(p), tuple(r), d2=13, c=1) - cyl(8.05, 40, tuple(p + r * 9), tuple(r)))
        part(f'ign.lead.{i + 1}', f'Ignition lead, cyl {i + 1}', [(pipe(lp := route(f'ign.lead.{i + 1}', q, 8, 2, 2), 8, sp=True), 'cable_blue'), (bt, 'rubber')], SI, mot='eng', src='P', pg=[62, 83], note='Firing order 1-3-4-2. Course and place on the distributor cap measured on photos of your car.'); LP.append(np.array(spline(lp, 10)))
    w = [q[np.argmin(np.abs(q[:, 1] - YK))] for q in LP]; xs = [v[0] for v in w]; z0, z1 = VF + .4, max(v[2] for v in w) + 5; x0, x1 = min(xs) - 8, max(xs) + 8
    c = ext(rrect(x1 - x0, 10, 2, (x0 + x1) / 2, z1 - 5), 3.2, (0, YK + 1.6, 0), '-y', x='x') - [cyl(8.2, 20, (v[0], YK + 8, v[2]), '-y') + box(6.6, 20, 40, (v[0], YK, v[2] + 20)) for v in w] + box(16, 3.2, z1 - z0 - 6, (0, YK, (z0 + z1 - 6) / 2), 1) + box(18, 34, 2, (0, YK - 15.6, z0 + 1), r=5) - cyl(6.8, 20, (0, 169.5, z0 - 8))
    part('ign.comb', 'Holder of the ignition leads', main_part(c, .02), SI, 'plastic_amber', mot='eng', src='P', note='Screwed down with the cover bolt at the gearbox end.')

if __name__ == '__main__':
    import sys, time, preview; t = time.time(); build(); print('built', len(REG.parts), 'parts', len(REG.bolts), 'bolts', round(time.time() - t, 1), 's', 'CX', round(CX, 2), 'CZ', round(CZ, 2)); tot = {}
    for p in REG.parts: tot[p['geo']] = sum(s.m.num_tri() for s, _ in p['bodies'])
    print(sorted(tot.items(), key=lambda x: -x[1])[:12], sum(tot.values())); o = sys.argv[1]
    preview.show(REG.parts, [(40, 35), (215, 30), (300, 20)], o, REG.bolts); nc = [p for p in REG.parts if p['geo'] not in ('eng.cover', 'ign.cap', 'eng.covergasket') and not p['geo'].startswith('ign.lead')]
    preview.show(nc, [(60, 45), (0, 0)], o.replace('.', '_b.'), REG.bolts, cols=2, size=(900, 620)); preview.show(REG.parts, [(90, 0, 1.0), (70, 20)], o.replace('.', '_c.'), REG.bolts, clip=((0, 1, 0), CY[2] + VY), cols=2, size=(900, 700))
