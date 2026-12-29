import sys, numpy as np, sedancam as S
f = float(sys.argv[1]); S.FP[:] = [f, .002]; c = S.solve(); R = S.Ro.from_rotvec(c[:3]).as_matrix(); ax = R[2]; C = S.centre(c)
w = lambda a, b: float(np.linalg.norm(np.array(a, float) - b)); P = lambda *q: S.proj(c, np.array(q, float))
s = f'f {f:.0f} cam {np.round(C).tolist()} axis {np.round(ax, 3).tolist()}'
# number plate 520 mm, upper edge: measured pixels (395,862)-(1012,872)
for z in (215, 235): q = P((806, -260, z), (806, 260, z)); s += f'\n   plate 520 mm at z {z}: model {w(*q):.0f} px at v {q[:,1].mean():.0f}, photo 617 px at v 866'
q = P((-15, -552.7, 551), (-15, 552.7, 551)); s += f'\n   strut rods 1105 mm: model {w(*q):.0f} px, photo {w((268.3, 31.7), (1252.7, 55)):.0f} px'
for z in (430, 460): a, b, d, e = [S.at(c, *p, z=z) for p in ((1003, 72), (1141, 76), (1030, 207), (1180, 205))]; s += f'\n   battery at z {z}: rear edge {np.linalg.norm(a - b):.0f} mm, front edge {np.linalg.norm(d - e):.0f} mm, length {np.linalg.norm((a + b) / 2 - (d + e) / 2):.0f} mm; centre {np.round((a + b + d + e) / 4).tolist()}'
a, b = [S.at(c, *p, z=400) for p in ((613.3, 339), (781, 353))]; s += f'\n   cover bolts m2-m3 if at z 400: {np.linalg.norm(a - b):.0f} mm (engine: about 179), x {a[0]:.0f}'
a, b = [S.at(c, *p, z=360) for p in ((613.3, 339), (781, 353))]; s += f'; if at z 360: {np.linalg.norm(a - b):.0f} mm, x {a[0]:.0f}'
print(s)
