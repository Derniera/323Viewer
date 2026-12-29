"""One adjustment over four photos of BP 1.8 engines / loose VICS chambers: cameras and manifold points in the engine frame.
Known: head cover bolts, block and sump corners. Pitches of the chamber bolts along the engine: exploded view in the manual (F2-7), scaled by the port pitch."""
import os; os.environ.setdefault('OPENBLAS_NUM_THREADS', '4')
import sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from cam import *
WH = {'164': (667, 500), '165': (640, 480), '166': (1000, 563), '45': (1280, 960), '5': (500, 375)}; F0 = {'164': (700, .5), '165': (650, .5), '166': (780, .1), '45': (1050, .25), '5': (410, .25)}
N = 'R1 R2 R3 R4 R5 F4 F6 VNb VNt BNb BNc BNe TS1r TS1t TS2r TS2t N1b N1t N2b N2t DOT V12 V23 V34 S6b PAD F1 F2 F3 F5 E1 E2 E3 E4 E5'.split(); K = {n: i for i, n in enumerate(N)}
OB = {'164': dict(R1=(434, 246), R2=(382, 215), R3=(326, 252), R4=(266, 258), R5=(208, 251), TS1t=(152, 141), TS2t=(147, 118), VNb=(203, 140), VNt=(203, 104), N1b=(377, 121)),
      '165': dict(R1=(401, 157), R2=(346, 119), R3=(293, 163), R4=(231, 170), R5=(177, 167)),
      '166': dict(R2=(406, 15), VNb=(592, 49), N1b=(394, 79), DOT=(465.5, 53), V12=(445, 56), V23=(505, 51), V34=(553, 41), S6b=(613, 62), PAD=(475, 132)),
      '45': dict(R1=(302, 306), R2=(433, 317), R3=(590, 295), R4=(747, 268), R5=(893, 322), BNb=(958, 512), BNc=(972, 455), BNe=(1050, 507), TS1r=(1017, 598), TS1t=(1090, 600), TS2t=(1040, 693), VNb=(890, 690), VNt=(902, 722)),
      '5': dict(R2=(174, 117), F4=(180, 296), F6=(352, 298), VNb=(392, 204), VNt=(391, 171), BNb=(384, 152), BNc=(378, 130), BNe=(417, 121), TS1r=(429, 160), TS1t=(464, 161), TS2r=(441, 222), TS2t=(481, 224), N1b=(134, 221), N1t=(118, 202), N2b=(141, 285), N2t=(120, 284.5), DOT=(224, 196), V12=(200, 193), V23=(265, 190), V34=(332, 177), S6b=(415, 219), PAD=(230, 281))}
SG = {'V12': 5, 'V23': 5, 'V34': 5, 'PAD': 3, 'BNc': 2.5, 'BNb': 2, 'N1b': 2, 'N2b': 2}; SC = {'164': 1.5, '165': 1.5, '166': 1.7, '45': 2.5, '5': 1.}
# exploded view F2-7 (page 241 at 330 dpi, enlarged 1.75): a parallel projection. Lower manifold: head flange holes known, top holes = chamber bolts
G2 = lambda x, y: ((980 + x / 1.85 - 960) * 1.75, (800 + y / 1.85 - 1150) * 1.75)
FL = {(-180.4, 20.7): (545, 1692), (-92, 20.7): (730, 1592), (0, 20.7): (905, 1490), (92, 20.7): (1072, 1400), (180.4, 20.7): (1225, 1308), (-139.5, -40.5): (640, 1790), (-46.2, -40.5): (820, 1690), (46.2, -40.5): (993, 1595), (139.5, -40.5): (1175, 1495)}
LM = dict(R1=(175, 1308), R2=(245, 1187), R3=(400, 1133), R4=(502, 1042), R5=(693, 1025), F1=(568, 1228), F2=(695, 1155), F3=(532, 1370), F4=(711, 1383), F5=(915, 1098), F6=(1040, 1198), E1=(376, 1478), E2=(406, 1517), E3=(445, 1558), E4=(508, 1622), E5=(800, 1317))
CH = {k: G2(*v) for k, v in dict(VNb=(1015, 325), TS1r=(1035, 228), TS2r=(1185, 312), BNb=(915, 285), F4=(712, 868), F6=(1060, 658), R1=(148, 765), DOT=(685, 490)).items()}; SD = {'BNb': 12, 'VNb': 6, 'DOT': 10, 'R1': 8}
ZB = 361.1; ENG = {'166': [(112, -201, ZB, 229, 411), (112, -67.5, ZB, 390, 403.5), (112, 52.4, ZB, 528, 393.5), (-114.6, -53.4, ZB, 392, 173), (-114.6, 68, ZB, 513, 169), (-114.6, 169.5, ZB, 618, 162)],
       '165': [(-112, -46, 107, 354, 267), (-105, 199, -16, 194, 351), (-105, -199, -16, 463, 346), (-60, -100, -185, 400, 440), (0, 270, 0, 170, 325.5), (0, 230, 0, 189, 326.5), (-141, -262, 344, 500, 97)],
       '164': [(0, -265, 0, 537, 341.5), (0, 222, 0, 182, 351.5), (-105, 199, -16, 198, 396), (-105, -199, -16, 498, 391), (-60, -30, -185, 372, 490), (-141, -262, 344, 545, 136), (71, -157, 430, 443, 63)]}; ES = {'166': 1.3, '165': 1.8, '164': 1.8}
DY = dict(R1=-138, R2=-68, R3=0, R4=70, R5=138, F4=-36, F6=143)  # exploded view (mean of both halves for the symmetric ones)
C = ['164', '165', '166', '45', '5']; S0 = {'45': [((-950, 20, 480), (-230, 20, 320), (0, 0, -1)), ((-800, 60, 380), (-230, 20, 320), (0, 0, -1))], '5': [((100, 60, 1000), (-230, 30, 320), (0, 0, 1)), ((300, 60, 800), (-230, 30, 320), (0, 0, 1))]}
def cams(p): return {n: Cam(WH[n], p[8 * i:8 * i + 8]) for i, n in enumerate(C)}
def res(p):
    X = p[40:40 + 3 * len(N)].reshape(-1, 3); q_ = p[40 + 3 * len(N):]; M = q_[:6].reshape(2, 3); o1, o2, th = q_[6:8], q_[8:10], q_[10:12]; bz = q_[12:18]; r = []
    for n, c in cams(p).items():
        k = [K[a] for a in OB[n]]; uv = np.array(list(OB[n].values()), float); s = np.array([SG.get(a, 1.) for a in OB[n]]) * SC[n]; r.append(((c.proj(X[k]) - uv) / s[:, None]).ravel())
        if n in ENG: e = np.array(ENG[n], float); e[:, 1] += np.r_[bz] if n == '166' else 0; r.append(((c.proj(e[:, :3]) - e[:, 3:5]) / ES[n]).ravel())
        r.append([(c.p[6] - np.log(F0[n][0])) / F0[n][1], c.p[7] / .03])
    H = np.array([(-100., y, 252.7 + z) for y, z in FL]); r.append(((H @ M.T + o1 - np.array(list(FL.values()), float)) / 6.).ravel())
    k = [K[a] for a in LM]; T_ = X[k].copy(); T_[:5, 2] -= th[0]; T_[5:11, 2] -= th[1]; r.append(((T_ @ M.T + o1 - np.array(list(LM.values()), float)) / 9.).ravel())
    k = [K[a] for a in CH]; r.append(((X[k] @ M.T + o2 - np.array(list(CH.values()), float)) / (6. * np.array([SD.get(a, 1.) for a in CH])[:, None] ** .5)).ravel())
    r.append([M[0, 2] / .03, (th[0] - 12) / 3, (th[1] - 14) / 4, (M[1, 0] / M[0, 0] - .55) / .05]); r.append((X[[K[a] for a in ('F1', 'F2', 'F3', 'F5')], 2] - X[K['F4'], 2]) / 3); r.append((X[[K[a] for a in ('E1', 'E2', 'E3', 'E4', 'E5')], 2] - 262) / 25); r.append(bz / 3.)
    z = X[[K[a] for a in ('R1', 'R3', 'R4', 'R5')], 2]; r.append((z - z.mean()) / 2.); r.append([(X[K['TS1r'], 1] - X[K['TS2r'], 1]) / 2., (X[K['TS1t'], 1] - X[K['TS2t'], 1]) / 3., (X[K['TS1t'], 0] - X[K['TS1r'], 0]) / 2, (X[K['TS2t'], 0] - X[K['TS2r'], 0]) / 2, (X[K['TS1t'], 2] - X[K['TS1r'], 2]) / 2, (X[K['TS2t'], 2] - X[K['TS2r'], 2]) / 2, (X[K['TS1t'], 1] - X[K['TS1r'], 1] - 32) / 4])
    r.append([(X[K['F4'], 2] - X[K['F6'], 2]) / 3, (X[K['F4'], 2] - z.mean()) / 6, (X[K['R1'], 0] - X[K['R5'], 0]) / 3, (X[K['R2'], 0] - X[K['R4'], 0]) / 2, (X[:, 0].mean() + 220) / 80, (X[K['PAD'], 2] - X[K['F4'], 2]) / 8])
    return np.concatenate([np.ravel(q) for q in r])
if __name__ == '__main__':
    W = sys.argv[1]; X0 = dict(R1=(-240, -110, 250), R2=(-260, -46, 300), R3=(-240, 23, 250), R4=(-260, 95, 250), R5=(-240, 160, 250), F4=(-150, -12, 250), F6=(-140, 165, 250), VNb=(-190, 150, 390), VNt=(-190, 150, 410), BNb=(-240, 165, 370), BNc=(-245, 168, 395), BNe=(-260, 200, 400), TS1r=(-250, 200, 350), TS1t=(-250, 232, 350), TS2r=(-170, 200, 350), TS2t=(-170, 232, 350), N1b=(-190, -100, 360), N1t=(-190, -115, 375), N2b=(-150, -80, 280), N2t=(-150, -100, 280), DOT=(-200, 20, 390), V12=(-200, -20, 380), V23=(-200, 60, 380), V34=(-200, 110, 380), S6b=(-180, 180, 370), PAD=(-145, 30, 255))
    a5, a6 = np.load(W + '/cam165.npy'), np.load(W + '/cam166.npy'); best = None
    for s in S0['45']:
        for t in S0['5']:
            q0 = []
            for n, w in (('45', s), ('5', t)): r, c = look(np.array(w[0], float), w[1], w[2]); q0.append(np.r_[r, c, np.log(F0[n][0]), 0.])
            r, c = look(np.array((-1300, 0, 550.)), (0, 0, 150)); q4 = np.r_[r, c, np.log(700), 0.]; r, c = look(np.array((-1300, 0, 350.)), (0, 0, 100)); a5 = np.r_[r, c, np.log(850), 0.]; p0 = np.r_[q4, a5[:8], a6[:8], q0[0], q0[1], np.array([X0.get(n, (-200, 0, 262)) for n in N], float).ravel(), 2.3, 1.857, 0, 1.3, -1.037, -2.5, 1100, 2200, 1100, 1500, 12, 14, np.zeros(6)]; q = least_squares(res, p0, loss='soft_l1', x_scale=np.r_[np.tile([.05, .05, .05, 30, 30, 30, .1, .02], 5), np.full(3 * len(N), 10.), np.full(6, .1), np.full(4, 20.), 3, 3, np.full(6, 3.)], max_nfev=300); print(round(q.cost, 1), end=' ', flush=True)
            if best is None or q.cost < best.cost: best = q
    p = best.x; X = p[40:40 + 3 * len(N)].reshape(-1, 3); print('drawing', p[40 + 3 * len(N):].round(3).tolist()); r1 = res(p)
    J = best.jac; sd = np.sqrt(np.diag(np.linalg.pinv(J.T @ J)))[40:40 + 3 * len(N)].reshape(-1, 3)
    for n, c in cams(p).items():
        e = np.hypot(*(c.proj(X[[K[a] for a in OB[n]]]) - np.array(list(OB[n].values()))).T); print(n, 'pos', c.p[3:6].round(), 'f %.0f k1 %.3f' % (np.exp(c.p[6]), c.p[7]), {a: round(float(v), 1) for a, v in zip(OB[n], e)}, 'engine', np.hypot(*(c.proj(np.array(ENG[n])[:, :3]) - np.array(ENG[n])[:, 3:5]).T).round(1) if n in ENG else '')
    for n, x, s in zip(N, X, sd): print(f'{n:5s}', x.round(1), '+-', s.round(1))
    np.savez(W + '/bundle.npz', p=p, names=N, X=X); [np.save(W + f'/cam{n}b.npy', c.p) for n, c in cams(p).items()]
