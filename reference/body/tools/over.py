# outline + lines of the skin over the six photos
import sys, pickle; from view import *; from lib import IMG
from scipy.ndimage import binary_dilation, binary_erosion
def outline(S, j, step=2):
    O, D, sh = cam_rays(j, step); q = S.trace(O, D); h = (q['primID'] >= 0).reshape(sh); t = np.where(h.ravel(), q['tfar'], 1e6).reshape(sh); e = h & ~binary_erosion(h)  # outer silhouette
    dz = np.zeros(sh, bool); dz[1:] |= np.abs(t[1:] - t[:-1]) > 60; dz[:, 1:] |= np.abs(t[:, 1:] - t[:, :-1]) > 60; return e, dz & h
if __name__ == '__main__':
    d = pickle.load(open('skin.pkl', 'rb')); X, F = full(d['X'], d['F']); S = Scene(X, F); ims = []
    for j in [int(a) for a in sys.argv[2].split(',')]:
        im = np.asarray(Image.open(f'{IMG}/{j:02d}.jpg').convert('RGB'))[::2, ::2].copy(); e, dz = outline(S, j); im[dz] = [255, 160, 0]; im[e] = [255, 0, 255]; ims.append(im / 255.)
    A = np.vstack([np.hstack(ims[i:i + 2]) for i in range(0, len(ims), 2)]); Image.fromarray((A * 255).astype(np.uint8)).save(sys.argv[1], quality=90)
