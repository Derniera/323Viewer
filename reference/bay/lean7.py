import lean6 as L, numpy as np; from scipy.optimize import least_squares
i = L.N.index('tb'); L.X0[i] = (-193, 240, 360)
for sg in ((8, 6, 10), (14, 8, 18)):
    L.SG[i] = sg; best = None
    for a0 in (0.05, .25):
        v0 = L.start(); v0[3] = a0; s = least_squares(L.res, v0, loss='soft_l1', max_nfev=100); best = s if best is None or s.cost < best.cost else best
    v = best.x; D = L.lean(np.array([[-165., 299, -95]]), v[3])[0] + L.E0 + v[:3]; print('throttle body prior', sg, 'lean', round(float(np.degrees(v[3])), 1), 'crank', np.round(L.E0 + v[:3]).tolist(), 'diff', np.round(D).tolist(), 'cost', round(best.cost, 1), 'tb at', np.round(v[4 + 3 * i:7 + 3 * i]).tolist())
    print('  0011', L.res(v, det=True)['0011'], '\n  0023', L.res(v, det=True)['0023'])
    if sg[0] == 8:
        W = []; rng = np.random.default_rng(1)
        for _ in range(6): J = {n: rng.normal(0, L.S[n], (20, 2)) for n in L.O}; w = least_squares(L.res, v, kwargs=dict(jit=J), loss='soft_l1', max_nfev=40).x; W.append([*(L.E0 + w[:3]), np.degrees(w[3])])
        print('  noise spread', np.round(np.std(W, 0), 1).tolist())
        for a in (4, 8, 12, 16, 20): s = least_squares(L.res, v, kwargs=dict(a_fix=np.radians(a)), loss='soft_l1', max_nfev=50); print('   lean', a, 'cost', round(s.cost, 1), 'crank', np.round(L.E0 + s.x[:3]).tolist())
