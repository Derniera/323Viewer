"""Vehicle layout and hard points of the 323 BA SEDAN.  X forward, Y left, Z up; origin between the front wheel centres; ground z = -285
Sources: factory manual of the sedan (suspension geometry, shaft lengths), outer skin measured from sedan photographs (reference/body),
engine bay positions measured on 14 photos of the owner's car (reference/bay/own: camera positions from a joint adjustment, scale from the plug spacing
92.5 mm and the strut towers, about +-8 mm); what those photos do not show is still from a single photo of another sedan (reference/bay, +-25 mm).
The only body dimension sheet found belongs to the 5-door 323 F, whose front is about 70 mm longer: used for the rails, floor and rear end only,
with the front end shortened to the sedan."""
import numpy as np, json, os
from math import tan, radians, sin, cos, hypot
OWN = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'reference', 'bay', 'own', 'lines.json')))
GROUND = -285.; WB = 2605.; HT = 730.  # half track
# ---- engine: crank axis between cylinders 2 and 3; the unit leans forward.  Measured on 14 photos of the owner's engine bay (reference/bay/own): about +-8 mm, +-1.5 deg
ENG = (209., -142., 71.); LEAN = 9.2; _c, _s = cos(radians(LEAN)), sin(radians(LEAN))
ENGINE = np.array([[_c, 0, _s, ENG[0]], [0, 1, 0, ENG[1]], [-_s, 0, _c, ENG[2]], [0, 0, 0, 1.]])
def e2v(x, y, z): p = ENGINE[:3, :3] @ np.array([x, y, z], float) + ENGINE[:3, 3]; return tuple(float(q) for q in p)
def v2e(x, y, z): return tuple(float(q) for q in ENGINE[:3, :3].T @ (np.array([x, y, z], float) - ENGINE[:3, 3]))
def e2d(x, y, z): return tuple(float(q) for q in ENGINE[:3, :3] @ np.array([x, y, z], float))  # direction
_o = np.eye(4); _o[:3, 3] = (-153., 128., -77.); MOVE = ENGINE @ _o  # brackets drawn at the first-release engine position (upright, 153/-128/77) -> car
_b = radians(10.); _q = np.array([[cos(_b), 0, sin(_b), 168.], [0, 1, 0, -137.], [-sin(_b), 0, cos(_b), 72.], [0, 0, 0, 1.]]); MV = ENGINE @ np.linalg.inv(_q)
def mv(x, y, z): return tuple(float(q) for q in (MV @ np.array([x, y, z, 1.]))[:3])  # point drawn for the engine position up to version 2.3 -> car
DIFF = e2v(-165., 299., -95.)
# ---- front suspension (left side)
HUBF = HT + 45. + 0.  # wheel mounting face (offset 45) -> y 775
BJ = np.array([6., 700., -96.]); H_ST = 595.
SAI, CAS = radians(13.70), radians(1.973)
TOPM = BJ + np.array([-tan(CAS) * H_ST, -tan(SAI) * H_ST, H_ST])  # strut top mount centre: (-14.5, 555, 499).  Measured in the owner's bay: 25 mm lower against the outer panels than the nominal 524; manual: 13.37 / 1.92 deg at nominal height
ST3 = [(69.5, 7.), (-46., -51.5), (-55., 45.)]; TWO = 108.  # studs of the strut mount (x forward, y outwards from its centre): measured on both sides of the owner's car, about +-3 mm; opening in the tower: photos of two cars
FB = np.array([-15., 372., -84.]); RB_ = np.array([-331., 376., -84.])  # lower arm bushes
CVO = np.array([0., 672., 0.])  # outer CV joint centre on the steering axis at hub height
RACK_Y, RACK_X, RACK_Z = 292., -168., 66.  # inner tie rod ball (left), rack axis
TIE = np.array([-119.48, 656.18, 60.])  # outer tie rod ball: solved so that +-69 mm rack travel gives 40 / 33 deg (manual p615)
# ---- front structure of the sedan
RADC, RADZ = 574., 2.  # radiator core plane x, bottom edge of the core z (filler neck in the photo: 565, 154, 385)
RCORE = (670., 344., 22.)  # tube height x width: core of the BA 1.8 manual (catalogue)
RAIL = dict(z0=149., z1=279., yl=480., yr=-500., w=72., x1=606.)  # front side members: underside, top, centre lines, front end
LEDGE = {1: [(-700., 283.), (128., 283.), (160., 259.5), (284., 259.5), (318., 236.), (760., 236.)], -1: [(-700., 283.), (112., 283.), (146., 259.5), (298., 259.5), (332., 236.), (760., 236.)]}  # height of the aprons above the front side members, left and right: bolts and plates measured in photos 2, 3, 4, 9, 12 of the owner's car (right at x 244: 260, left at x 333 to 355: 236), steps estimated
def ledge(x, s=1): return float(np.interp(x, [q[0] for q in LEDGE[s]], [q[1] for q in LEDGE[s]]))
def seal(x): return 429.8 - .19 * (x - 473)  # top face of the seal board above the radiator
RIVET = ((477.8, 387.8), (476.6, -389.8))  # its two plastic rivets, measured in photos 1, 2, 3, 4, 9, 12 (0.2 to 0.7 mm)
PANEL = [(0., 495., 425.), (330., 495., 425.), (390., 481., 425.), (460., 449., 425.), (510., 425., 425.), (557., 404., 426.), (602., 381., 427.), (626., 370., 428.), (652., 357., 428.)]  # upper radiator panel: y, centre line x, top z (measured)
XM_F = np.array([-58., 451., -8.])  # crossmember front bolt seat
# ---- bay equipment, measured on the owner's photos (centre x, y, base z)
BATT = np.array([54., 370.5, 281.])  # battery 242 x 175 x 190, long side along the car, both poles towards the engine
AIRF = np.eye(4); AIRF[:3, 0], AIRF[:3, 1], AIRF[:3, 3] = (0.9196, -0.0356, 0.3913), (0.0215, 0.9990, 0.0403), (320.2, 323.0, 376.2)  # split of the air cleaner: centre, x along the car, y to the left.  It slopes 23 deg down to the rear; rim 248 x 166, fitted to its edge in photos 1, 2, 3, 11, 12, 13 (1 to 3 px)
AIRF[:3, 2] = np.cross(AIRF[:3, 0], AIRF[:3, 1]); AIRF[:3, 1] = np.cross(AIRF[:3, 2], AIRF[:3, 0])
MAFC, MAFD = np.array([261., 275., 434.]), np.array([.804, .593, -.03])  # air meter: centre of its box on the axis, direction into the air cleaner
CTANK = [(314., 425.), (268., 427.), (225., 437.), (225., 482.), (254., 488.), (276., 499.), (280., 538.), (295., 535.)]; CTZ = (328., 432.)  # coolant tank: outline, seam and top
CTCAP = np.array([276., 467., 443.])
FUSEB = np.array([215., 569., 374.]); DIAG = np.array([139., 577., 398.])  # fuse box 100 x 122 (lid z 450), diagnosis plug box behind it
PSHI = ((436.6, -350.6, 295.8), (.037, -.675, .737)); PSLO = (459.3, -366., 294.)  # steering pump: pressure port and its direction, end of the suction hose (measured with the hoses)
PSTANK = np.array([169., -580., 374.]); PSOUT = ((194., -551., 381.), (.841, .480, .250), (194., -588.5, 379.), (.571, .411, -.711)); WASH = np.array([274., -592., 413.])  # washer: filler cap
def own(name, a=0., b=0., step=26., rev=False):
    """course of a line as measured on the owner's photos, without the first a and the last b mm, one point every step mm"""
    P = np.array(OWN[name]['P'], float); P = P[::-1] if rev else P; s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]; n = max(2, int(round((s[-1] - a - b) / step)) + 1)
    q = [tuple(float(np.interp(t, s, P[:, k])) for k in range(3)) for t in np.linspace(a, s[-1] - b, n)]; OWNP.extend(q); return q


OWNP = []  # all measured points in use: the router keeps lines close to them


def chain(*segs, gap=9.):
    """joins pieces of a line; where two of them overlap, the start of the later one is left out so that the line never runs back"""
    o = [tuple(map(float, p)) for p in segs[0]]
    for g in segs[1:]:
        g = [tuple(map(float, p)) for p in g]
        while len(g) > 1 and len(o) > 1:
            d = np.subtract(o[-1], o[-2]); d = d / np.linalg.norm(d); e = np.subtract(g[1], g[0]); e = e / np.linalg.norm(e)
            if float(np.subtract(g[0], o[-1]) @ (d + e)) / np.linalg.norm(d + e) >= gap: break
            g.pop(0)
        o += g
    return o
MMY = 128.  # engine mount member centre line
FU = np.array([.352, 0., 1.]) / hypot(.352, 1.)  # direction up along the firewall
ABSU = np.array([-52., 352., 156.])  # ABS hydraulic unit centre (below the battery, manual p592); motor to the rear, four outlets in a row in front
COVER = np.array([(57, -134, 440, 497), (74, -130, 443, 500), (90, -126, 449, 503), (104, -124, 458, 505), (114, -122, 468, 507), (126, -119, 477, 515), (143, -117, 480, 523), (160, -117, 485, 523), (173, -118, 489, 522), (200, -120, 498, 521), (230, -125, 503.5, 521), (245, -128, 503.5, 521), (270, -134, 496, 517), (281, -138, 492, 512), (305, -150, 472, 491), (334, -165, 436, 462), (356, -172, 424, 446)], float)  # black cover over the brake booster: y, front x, lower and upper edge (read off photos of the owner's car)
ABSH, ABSN = np.array([-125., 519., 291.]), np.array([0., .672, -.74])  # ABS wire through the apron (left): hole and direction towards the wheel
BHOLE = np.array([88., 511., 304.])  # brake hose bracket in the apron
FENX = (330., 130., -100., -290.)  # bolts of the front fender along its rail
FILL, FILLX = (-2808., 730., 486.), (0., .75, .66)  # end of the fuel filler neck and its direction
COLUMN = (330., 270.)  # steering shaft through the firewall (y, z)
WIPG, WIPA, WIPN = np.array([-159.2, 432.9, 501.4]), np.array([-.0200, -.8844, .4663]), np.array([-.9921, -.0407, -.1197])  # wiper motor: centre of the gear housing, direction to the motor's end, direction of the shaft (cylinder and cover fitted to five photos of the owner's car)
BRK_Y, BRK_Z, CLU_Y = 235., 380., 384.  # brake booster (rim measured on photos of the owner's car) / clutch master cylinder
def fw(z): return -195. - (560. - z) * .352  # firewall x at height z (sheet side view; brake reservoir position in the photo)
FW = fw(300.)  # nominal, at mid height
# ---- rear
XR = -WB; RHUB = HT + 45.
R_LI_F, R_LI_R = np.array([XR + 96., 46., -62.]), np.array([XR - 100., 52., -62.])
R_LO_F, R_LO_R = np.array([XR + 88., 640., -78.]), np.array([XR - 88., 640., -78.])
R_TF, R_TR = np.array([XR + 590., 566., -34.]), np.array([XR + 128., 588., -62.])
R_TOP = np.array([XR - 39., 567., 568.])  # rear strut top (sheet: L 838 -> 568, q/2 = 567, N 2586 behind the crossmember bolt)
RRAIL = lambda x: float(np.interp(-x, [1522, 1900, 2250, 2547, 3059, 3450], [-103, -80, 30, 85, 105, 108]))  # rear side member underside
RRY = lambda x: float(np.interp(-x, [663, 1000, 1522, 1800, 2015, 2150, 2547, 3059, 3450], [356, 356, 581, 574, 500, 486, 476, 482, 482]))  # its centre line
LOOM_Y, LOOM_Z = 0., 318.  # where the engine wiring passes the firewall: behind the intake manifold (photos of the owner's car)
CAN = (-131., -451., 431.)  # charcoal canister at the right rear: axis and top (photos of the owner's car)


def cowl(y, z=562.):
    """x of the front face of the cowl wall (measured on photos of the owner's car)"""
    return np.interp(np.abs(y), [0, 100, 162, 230, 261, 315, 400, 480, 560], [-119, -121, -125, -130, -137, -152, -175, -194, -210]) + np.interp(z, [489, 541, 562], [-17, -4, 0])


WIPW, WIPY, WIPF = -186.5, (321., 500.), 484.  # pocket of the wiper tray that carries the wiper motor: front face, left and right end, floor


def wipleg(u, v):
    """distance along the shaft from the middle of the wiper gear housing to the tray, for a leg at u, v in the frame of the motor"""
    p = WIPG + WIPA * u + np.cross(WIPN, WIPA) * v; return float((WIPW - p[0]) / WIPN[0])


def off_cowl(p, r):
    """moves a measured point of a line of radius r forwards along the photo ray until it clears the cowl wall"""
    p = [float(v) for v in p]
    while abs(p[1]) < 372 and 484 < p[2] < 570 and p[0] < float(cowl(p[1], p[2])) + r: p[0] += .5; p[2] += .4
    return tuple(p)
