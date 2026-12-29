"""Bell housing / engine joint, traced once from a photo and shared by block, oil pan, starter and gearbox.  Engine frame (x,z)."""
from core import *
PX = [(1535, 850), (1585, 850), (1788, 886), (1803, 945), (1836, 1005), (1862, 1095), (1874, 1180), (1868, 1235), (1836, 1300), (1765, 1360), (1692, 1395), (1610, 1412), (1530, 1402), (1440, 1345), (1386, 1262), (1362, 1160), (1362, 940), (1475, 932), (1502, 945)]
_s, _c = sind(9), cosd(9)
def bp(p): u, w = (p[0] - 1612) * .72, (1155 - p[1]) * .72; return (u * _c - w * _s, u * _s + w * _c)
BELL = [bp(p) for p in PX]
BOLT_H = [bp(q) for q in ((1548, 872), (1780, 905), (1845, 1098))]  # M12 into the block
BOLT_L = [bp(q) for q in ((1846, 1205), (1742, 1356), (1640, 1398), (1522, 1378), (1430, 1310))]  # M10 into the oil pan
STC = (-99.2, 112.5); _u = unit(A(*STC)); STU = A(-_u[1], _u[0]) * -1  # starter centre, ear direction (tangential)
STB = [tuple(A(*STC) + STU * s * 56) for s in (-1, 1)]
_poly = CS([np.array(BELL) if area2(np.array(BELL)) > 0 else np.array(BELL)[::-1]])
_rect = lambda x0, z0, x1, z1: CS([np.array([(x0, z0), (x1, z0), (x1, z1), (x0, z1)], float)])
def _big(cs): return max(cs.to_polygons(), key=lambda p: abs(area2(p)))
STW = CS.batch_hull([CS([circ(92, *STC)]), CS([circ(34, *STB[0])]), CS([circ(34, *STB[1])])])  # window for the starter flange
BLOCK_F = _big((_poly ^ _rect(-112, -15, 260, 204)) - STW - _rect(-300, 34, -60, 176))
PAN_F = _big(_poly ^ _rect(-150, -260, 260, -13))
