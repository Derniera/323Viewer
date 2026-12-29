from rays import *; import pickle; from skin import closest
d = pickle.load(open('skin_f.pkl', 'rb'))
def tri(j, p, k, q):
    a, u = ray(j, *p); b, v = ray(k, *q); w = a - b; A = np.array([[u @ u, -u @ v], [u @ v, -v @ v]]); s, t = np.linalg.solve(A, -np.array([w @ u, w @ v])); return (a + s * u + b + t * v) / 2, np.linalg.norm(a + s * u - b - t * v)
for n, p, q in [('front win top rear', (408, 266), (1519, 195)), ('front win low rear', (331, 481), (1566, 412)), ('rear win top front', (430, 267), (1541, 189)), ('rear win low front', (349, 489), (1590, 397)), ('rear win low rear', (598, 512), (1722, 341)), ('B gap belt', (316, 489), (1588, 411)), ('B gap top', (427, 256), (1518, 178)), ('sail top', (199, 385), (1359, 394)), ('handle f key', (262, 565), (1594, 503))]:
    X, e = tri(3, p, 0, q); c, dd, _ = closest(X[None], d['X'], d['F']); print(f'{n:20s} {np.round(X).astype(int).tolist()} rays miss {e:.1f} mm, inboard {np.sign(c[0,1]-X[1])*dd[0]:.1f}')
