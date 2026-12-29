"""Vehicle layout and hard points.  X forward, Y left, Z up; origin between the front wheel centres; ground z = -285"""
import numpy as np
from math import tan, radians, sin, cos, hypot
GROUND = -285.; WB = 2605.; HT = 730.  # half track
ENG = (153., -128., 77.); ENGINE = np.eye(4); ENGINE[:3, 3] = ENG
def e2v(x, y, z): return (x + ENG[0], y + ENG[1], z + ENG[2])
DIFF = e2v(-165., 299., -95.)  # -12, 171, -18
# ---- front suspension (left side)
HUBF = HT + 45. + 0.  # wheel mounting face (offset 45) -> y 775
BJ = np.array([6., 700., -96.]); H_ST = 620.
SAI, CAS = radians(13.367), radians(1.917)
TOPM = BJ + np.array([-tan(CAS) * H_ST, -tan(SAI) * H_ST, H_ST])  # strut top mount centre: (-14.8, 552.7, 524)
FB = np.array([-15., 372., -84.]); RB_ = np.array([-331., 376., -84.])  # lower arm bushes
CVO = np.array([0., 672., 0.])  # outer CV joint centre on the steering axis at hub height
RACK_Y, RACK_X, RACK_Z = 292., -168., 66.  # inner tie rod ball (left), rack axis
TIE = np.array([-119.48, 656.18, 60.])  # outer tie rod ball: solved so that +-69 mm rack travel gives 40 / 33 deg (manual p615)
RADC = 505.  # radiator core centre plane x
FW = -318.  # firewall x at engine level
# ---- rear
XR = -WB; RHUB = HT + 45.
R_LI_F, R_LI_R = np.array([XR + 96., 46., -62.]), np.array([XR - 100., 52., -62.])
R_LO_F, R_LO_R = np.array([XR + 88., 640., -78.]), np.array([XR - 88., 640., -78.])
R_TF, R_TR = np.array([XR + 590., 566., -34.]), np.array([XR + 128., 588., -62.])
R_TOP = np.array([XR - 34., 540., 470.])
