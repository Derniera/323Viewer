from fitc import *
def ray(j, u, v):
    c = NP.cam[j]; R = Ro.from_rotvec(c['c'][:3]).as_matrix(); C = -R.T @ c['c'][3:] * 1000; x, y = (u - c['cx']) / c['f'], (v - c['cy']) / c['f']
    for _ in range(5): d = 1 + c['k1'] * (x * x + y * y); x, y = (u - c['cx']) / c['f'] / d, (v - c['cy']) / c['f'] / d
    q = R.T @ np.array([x, y, 1.]); return C, q / np.linalg.norm(q)
def at_y(j, u, v, y): C, d = ray(j, u, v); return C + d * (y - C[1]) / d[1]
def at_x(j, u, v, x): C, d = ray(j, u, v); return C + d * (x - C[0]) / d[0]
if __name__ == '__main__':
    print('roof top silhouette, front view'); [print(x, np.round(at_x(4, 886, 90, x)).astype(int).tolist()) for x in (-1000, -1400, -1800, -2200)]
    v5 = 150 + 20 / 1.25; print('roof top, rear view v', v5); [print(x, np.round(at_x(5, 900, v5, x)).astype(int).tolist()) for x in (-1000, -1400, -1800, -2200)]
    print('rear bumper bottom centre'); [print(x, np.round(at_x(5, 898, 1282, x)).astype(int).tolist()) for x in (-3400, -3450, -3500, -3550)]
    print('front bumper bottom centre'); [print(x, np.round(at_x(4, 881, 1290, x)).astype(int).tolist()) for x in (700, 750, 800)]
    for n in ('hood_gap', 'roof_side', 'door_top', 'belt'): X = NP.xyz(n); print(n, np.round(X[::20]).astype(int).tolist())
