"""Small correction of the measured body shape for v2.2 (applied once to skin.npz, lines.json and details.json of v2.1; at most 7 mm).

Six photos of the first car and eight photos of the modelled car were solved together.  Rulers: wheelbase 2605 mm, 14 inch rims (three views), front and rear number
plate 520 mm.  Rim only gives a front plate holder of 523 mm, plate only gives a rim of 387 mm (nominal 389.4), so the rulers agree.  The smooth change below makes the
skin look the same in the six old photos through the new cameras (1-2 px).
   python rescale.py <folder with the v2.1 files> <output folder>"""
import sys, os, json, numpy as np
C = np.array([[3.2498, -1.2632, -0.38489, -0.017349, -10.119, -0.23124, 1.5351, 8.2329, 3.8237, 1.5151, 5.3745],
              [10.368, -3.2944, -0.77059, 0.4167, -2.3773, -0.47489, 0.18605, -1.2595, -6.3234, 0.396, 3.6502],
              [-4.831, 1.5866, 0.86843, -0.0098587, 11.804, -1.7049, -0.99786, -3.7564, 5.5527, 0.56275, -10.44]])


def terms(X): x, y, z = X[:, 0] / 1000 + 1.3, np.abs(X[:, 1]) / 1000, X[:, 2] / 1000; o = np.ones_like(x); return np.stack([o, x, x * x, x ** 3, z, x * z, x * x * z, z * z, y * y, x * y * y, z * y * y], 1)
def warp(X):
    """photo frame (z without the height offset DZ), mm"""
    X = np.atleast_2d(np.asarray(X, float)); T = terms(X); return np.stack([X[:, 0] + T @ C[0], X[:, 1] * (1 + T @ C[1] / 1000), X[:, 2] + T @ C[2]], 1)


if __name__ == '__main__':
    a, b = sys.argv[1:3]; z = dict(np.load(os.path.join(a, 'skin.npz'))); z['X'] = warp(z['X']).astype(z['X'].dtype); np.savez_compressed(os.path.join(b, 'skin.npz'), **z)
    j = json.load(open(os.path.join(a, 'lines.json'))); [v.__setitem__('p', np.round(warp(v['p']), 2).tolist()) for v in j.values()]; json.dump(j, open(os.path.join(b, 'lines.json'), 'w'))
    d = json.load(open(os.path.join(a, 'details.json'))); json.dump({k: np.round(warp(v), 1).tolist() for k, v in d.items()}, open(os.path.join(b, 'details.json'), 'w'))
