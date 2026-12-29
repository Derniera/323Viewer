# side by side: photo and skin from the same camera
import sys, pickle; from view import *; from lib import IMG
def lines3d(net, X, F, names=None):
    from skin import closest; o = []
    for n, v in net.items():
        if names and n not in names: continue
        P = np.array(v['p']); q, d, _ = closest(P, X, F); o.append((n, q))
    return o
def panel_lines(im, j, S, L, step, box, col=(.05, .05, .06)):
    from PIL import ImageDraw; A = Image.fromarray((np.clip(im, 0, 1) * 255).astype(np.uint8)); d = ImageDraw.Draw(A); c = NP.cam[j]; R = Ro.from_rotvec(c['c'][:3]).as_matrix(); C = -R.T @ c['c'][3:] * 1000
    for n, q in L:
        for sd in (1, -1):
            Q = q * [1, sd, 1]; D = Q - C; r = np.linalg.norm(D, axis=1); t = S.trace(np.tile(C, (len(Q), 1)), D / r[:, None])['tfar']; vis = t > r - 12; uv = (NP.P(Q, j, 1) - box[:2]) / step
            for a, b, u, w in zip(uv[:-1], uv[1:], vis[:-1], vis[1:]):
                if u and w: d.line([tuple(a), tuple(b)], fill=tuple(int(255 * k) for k in col), width=1)
    return np.asarray(A) / 255.
if __name__ == '__main__':
    d = pickle.load(open('skin_f.pkl', 'rb')); X, F = full(d['X'], d['F']); S = Scene(X, F); net = json.load(open('network_f.json')); L = lines3d({k: v for k, v in net.items() if v['gap']}, d['X'], d['F']); ims = []
    for a in sys.argv[2:]:
        j, x, y, w, h, st = [float(k) for k in a.split(',')]; j = int(j); box = (int(x), int(y), int(w), int(h)); O, D, sh = cam_rays(j, st, box); im, hit, _ = shade(S, O, D, sh); im = im ** (1 / 1.5); im = panel_lines(im, j, S, L, st, box); p = Image.open(f'{IMG}/{j:02d}.jpg').convert('RGB').crop((box[0], box[1], box[0] + box[2], box[1] + box[3])).resize((sh[1], sh[0]), Image.LANCZOS); ims.append(np.hstack([np.asarray(p) / 255., im]))
    w = max(i.shape[1] for i in ims); A = np.vstack([np.pad(i, ((0, 6), (0, w - i.shape[1]), (0, 0)), constant_values=1.) for i in ims]); Image.fromarray((A * 255).astype(np.uint8)).save(sys.argv[1], quality=90)
