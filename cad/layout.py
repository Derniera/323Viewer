"""Vehicle layout and hard points of the 323 BA SEDAN.  X forward, Y left, Z up; origin between the front wheel centres; ground z = -285
Sources: factory manual of the sedan (suspension geometry, shaft lengths), outer skin measured from sedan photographs (reference/body),
engine bay positions read from a photo of a 323 BA sedan 1.8 whose camera was solved from the body lines (reference/bay, about +-25 mm).
The only body dimension sheet found belongs to the 5-door 323 F, whose front is about 70 mm longer: used for the rails, floor and rear end only,
with the front end shortened to the sedan."""
import numpy as np
from math import tan, radians, sin, cos, hypot
GROUND = -285.; WB = 2605.; HT = 730.  # half track
# ---- engine: crank axis between cylinders 2 and 3; the unit leans forward.  Compromise of three photo solutions and the drive shaft line: +-30 mm, +-3 deg
ENG = (168., -137., 72.); LEAN = 10.; _c, _s = cos(radians(LEAN)), sin(radians(LEAN))
ENGINE = np.array([[_c, 0, _s, ENG[0]], [0, 1, 0, ENG[1]], [-_s, 0, _c, ENG[2]], [0, 0, 0, 1.]])
def e2v(x, y, z): p = ENGINE[:3, :3] @ np.array([x, y, z], float) + ENGINE[:3, 3]; return tuple(float(q) for q in p)
def v2e(x, y, z): return tuple(float(q) for q in ENGINE[:3, :3].T @ (np.array([x, y, z], float) - ENGINE[:3, 3]))
def e2d(x, y, z): return tuple(float(q) for q in ENGINE[:3, :3] @ np.array([x, y, z], float))  # direction
_o = np.eye(4); _o[:3, 3] = (-153., 128., -77.); MOVE = ENGINE @ _o  # brackets drawn at the first-release engine position (upright, 153/-128/77) -> car
DIFF = e2v(-165., 299., -95.)
# ---- front suspension (left side)
HUBF = HT + 45. + 0.  # wheel mounting face (offset 45) -> y 775
BJ = np.array([6., 700., -96.]); H_ST = 620.
SAI, CAS = radians(13.367), radians(1.917)
TOPM = BJ + np.array([-tan(CAS) * H_ST, -tan(SAI) * H_ST, H_ST])  # strut top mount centre: (-14.8, 552.7, 524); sheet: 548 / 526
ST3 = [(68.1, 23.4), (-33.8, -63.6), (-63.9, 33.2)]; TWO = 108.  # studs of the strut mount (x forward, y outwards from its centre) and opening in the tower: photos of two cars, about +-5 mm
FB = np.array([-15., 372., -84.]); RB_ = np.array([-331., 376., -84.])  # lower arm bushes
CVO = np.array([0., 672., 0.])  # outer CV joint centre on the steering axis at hub height
RACK_Y, RACK_X, RACK_Z = 292., -168., 66.  # inner tie rod ball (left), rack axis
TIE = np.array([-119.48, 656.18, 60.])  # outer tie rod ball: solved so that +-69 mm rack travel gives 40 / 33 deg (manual p615)
# ---- front structure of the sedan
RADC, RADZ = 574., 2.  # radiator core plane x, bottom edge of the core z (filler neck in the photo: 565, 154, 385)
RCORE = (670., 344., 22.)  # tube height x width: core of the BA 1.8 manual (catalogue)
RAIL = dict(z0=149., z1=279., yl=480., yr=-500., w=72., x1=606.)  # front side members: underside, top, centre lines, front end
PANEL = [(0., 458., 396.), (300., 452., 396.), (430., 434., 398.), (520., 400., 400.), (610., 364., 402.), (650., 344., 404.)]  # upper radiator panel: y, centre line x, top z
XM_F = np.array([-58., 451., -8.])  # crossmember front bolt seat
# ---- bay equipment (centre x, y, base z)
BATT = np.array([31., 356.5, 244.])  # battery 242 x 175 x 190, long side along the car
AIRC = np.array([262., 330., 368.])  # air cleaner parting line centre
CTANK = np.array([218., 482., 283.]); FUSEB = np.array([186., 618., 362.]); PSTANK = np.array([162., -558., 374.]); WASH = np.array([262., -572., 450.])  # washer: filler cap
MMY = 128.  # engine mount member centre line
FU = np.array([.352, 0., 1.]) / hypot(.352, 1.)  # direction up along the firewall
ABSU = np.array([-52., 372., 156.])  # ABS hydraulic unit centre (below the battery, manual p592)
ABSH, ABSN = np.array([-125., 519., 291.]), np.array([0., .672, -.74])  # ABS wire through the apron (left): hole and direction towards the wheel
BHOLE = np.array([88., 511., 304.])  # brake hose bracket in the apron
FENX = (330., 130., -100., -290.)  # bolts of the front fender along its rail
FILL, FILLX = (-2808., 730., 486.), (0., .75, .66)  # end of the fuel filler neck and its direction
COLUMN = (330., 270.)  # steering shaft through the firewall (y, z)
BRK_Y, CLU_Y = 236., 384.  # brake booster / clutch master cylinder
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
