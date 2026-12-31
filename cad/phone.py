"""phone version of the viewer -> viewer/phone/ (a folder to put on a web server) and viewer/phone/mazda323.html (all of it in one file, works without internet).
Runs after pack.py and esbuild, rebuild.sh does it.  The model is exactly the one of the PC, only packed tighter.
    phone.py          full model
    phone.py light    for a weak phone: about half the triangles, at most 0.5 mm away from the full shapes (needs the package meshoptimizer)
    phone.py share    -> viewer/share/, a copy to send to friends: light, and its texts speak of "the car", not of "your car"."""
import os, re, sys, json, gzip, base64, ctypes, shutil, hashlib, time, numpy as np
from concurrent.futures import ThreadPoolExecutor
from numba import njit
H = os.path.dirname(os.path.abspath(__file__)); V = os.path.join(H, '..', 'viewer'); D = os.path.join(V, 'data'); O = os.path.join(V, 'phone')


def load(n): return gzip.decompress(base64.b64decode(re.search(r',"([^"]+)"\)', open(os.path.join(D, n + '.js')).read()).group(1)))


def thin(p, att, w, ix, err):
    """fewer triangles, at most err mm away from the full mesh; att with weights w (mm per unit) holds normals, shading and bend weight together"""
    from meshoptimizer._loader import lib
    ptr = lambda a: a.ctypes.data_as(ctypes.c_void_p); sz = ctypes.c_size_t; p = np.ascontiguousarray(p, np.float32); att = np.ascontiguousarray(att, np.float32); ix = np.ascontiguousarray(ix, np.uint32); d = np.zeros(len(ix), np.uint32); w = np.asarray(w, np.float32); f = lib['meshopt_simplifyWithAttributes']; f.restype = sz; f.argtypes = None
    n = f(ptr(d), ptr(ix), sz(len(ix)), ptr(p), sz(len(p)), sz(12), ptr(att), sz(att.shape[1] * 4), ptr(w), sz(len(w)), None, sz(0), ctypes.c_float(err), ctypes.c_uint(4), None); return d[:n].copy()


def bend(p, n, f, share=.35):
    """radius (mm) that a third of the surface is bent with, or tighter: cables and hoses need finer triangles than a gearbox case"""
    a = np.linalg.norm(np.cross(p[f[:, 1]] - p[f[:, 0]], p[f[:, 2]] - p[f[:, 0]]), axis=1); k = np.full(len(f), 1e-5)
    for i, j in ((0, 1), (1, 2), (2, 0)): k = np.maximum(k, np.linalg.norm(n[f[:, i]] - n[f[:, j]], axis=1) / np.maximum(np.linalg.norm(p[f[:, i]] - p[f[:, j]], axis=1), 1e-6))
    o = np.argsort(-k); c = np.cumsum(a[o]); return 1 / k[o][min(len(o) - 1, np.searchsorted(c, share * c[-1]))]


@njit(cache=True)
def varint(a):
    out = np.zeros(len(a) * 5, np.uint8); k = 0
    for c in a:
        while c > 127: out[k] = (c & 127) | 128; c >>= 7; k += 1
        out[k] = c; k += 1
    return out[:k]


@njit(cache=True)
def news(ix):
    """indices as distance to the next unused corner: small numbers"""
    o = np.zeros(len(ix), np.int64); top = 0
    for i in range(len(ix)):
        o[i] = top - ix[i]
        if o[i] == 0: top += 1
    return o


def planes(a):
    """columns one after the other, each value as difference to the one before, low bytes first, then high bytes"""
    o = []; b = 8 * a.dtype.itemsize
    for c in a.T: d = np.diff(c.astype(np.int64), prepend=0); d = ((d + (1 << b - 1)) % (1 << b)) - (1 << b - 1); z = np.where(d < 0, -2 * d - 1, 2 * d); o += [(z >> s & 255).astype(np.uint8).tobytes() for s in range(0, b, 8)]
    return b''.join(o)


NEUTRAL = ((r"the owner's photo", 'a photo'), (r'photos of your (own )?car', 'photos of the car'), (r'your (own )?photos', 'photos of the car'), (r'your (own )?car', 'the car'), (r'your engine', 'the engine'), (r'Your (own )?car', 'The car'), (r'your (service )?manual', r'the \1manual'), (r'Your (service )?manual', r'The \1manual'), (r'\b(in|from|on) photo \d+ of the car', r'\1 a photo of the car'), (r'\bphotos \d+(?:(?:, | and )\d+)* of the car', 'photos of the car'))


def neutral(s):
    for a, b in NEUTRAL: s = re.sub(a, lambda m: re.sub(r'\\1', m.group(1) or '', b) if '\\1' in b else b, s)
    return s


def main(light=False, share=False):
    global O
    if share: O = os.path.join(V, 'share'); light = True
    t0 = time.time(); M = json.loads(load('meta')); G = M['geo']; B = {m: load(m) for m in {g[0] for g in G}}; bolts = {k for s in M['specs'] for k in s['g']}; flex = {k for p in M['parts'] if p.get('flex') for k in p['g']}; use = np.zeros(len(G), int); varint(np.zeros(2, np.int64)); news(np.zeros(3, np.int64))
    for k in [k for p in M['parts'] for k in p['g']] + [k for b in M['bolts'] for k in M['specs'][b[0]]['g']]: use[k] += 1
    def one(k):
        m, o, nv, ni, b32, bb, mat, vol, fs, fine = G[k]; s = 16 if fine else 12; q = np.frombuffer(B[m], np.uint16, nv * 4, o).reshape(-1, 4); n = np.frombuffer(B[m], np.int16 if fine else np.int8, nv * 4, o + nv * 8).reshape(-1, 4); ix = np.frombuffer(B[m], np.uint32 if b32 else np.uint16, ni, o + nv * s).astype(np.uint32)
        if light and ni > 90:
            e = np.array(bb[3:]); N = n[:, :3] / (32760. if fine else 127.); d = float(np.linalg.norm(e)); X = q[:, :3] / 65535 * e; err, w = (min(.35, max(.06, d * .004)), .15) if fine else (.15, .04) if k in bolts else (max(.05, min(.5, d * .004, bend(X, N, ix.reshape(-1, 3)) * .03)), .05); ix = thin(X, np.c_[N, n[:, 3] / 127., q[:, 3] / 65535.], [w, w, w, .15, 4. if k in flex else 0.], ix, err)
        u, f = np.unique(ix, return_index=True); u = u[np.argsort(f)]; r = np.zeros(nv, np.int64); r[u] = np.arange(len(u)); ix = r[ix]; q, n = q[u], n[u]; K = q[:, :3].astype(np.int64) @ [1 << 32, 1 << 16, 1]; _, f, inv = np.unique(K, return_index=True, return_inverse=True); src = f[inv.ravel()]; me = np.arange(len(u)); new = src == me  # corners in the same place (sharp edges) are stored once
        b = varint(news(ix)).tobytes() + varint(np.where(new, 0, me - src)).tobytes() + planes(q[new, :3]) + (planes(q[:, 3:]) if k in flex else b'') + planes(n[:, :3] // 8 if fine else n[:, :3]) + planes(n[:, 3:].astype(np.uint8)); return len(u), len(ix), int(new.sum()), b
    with ThreadPoolExecutor(6) as ex: R = list(ex.map(one, range(len(G))))
    bins = {}
    for k, (g, (nv, ni, nn, b)) in enumerate(zip(G, R)): x = bins.setdefault(g[0], bytearray()); g[1:5] = [len(x), nv, ni, nn]; g.append(int(k in flex)); x += b
    M['enc'] = 1; M['light'] = int(light); shutil.rmtree(O, ignore_errors=True); os.makedirs(os.path.join(O, 'data')); pk = lambda n, raw: f'MZ("{n}","{base64.b64encode(gzip.compress(raw, 9, mtime=0)).decode()}")\n'
    with ThreadPoolExecutor(6) as ex: J = dict(ex.map(lambda q: (q[0], pk(*q)), [('meta', (neutral if share else str)(json.dumps(M, separators=(',', ':'), ensure_ascii=False)).encode()), *((m, bytes(b)) for m, b in bins.items())]))
    size = sum(map(len, J.values())); ver = {n: hashlib.sha256(s.encode()).hexdigest()[:12] for n, s in J.items()}  # a phone keeps every file until its checksum changes
    J['index'] = ('MZ_SHELF="mz323-share";' if share else '') + 'MZ_VER=' + json.dumps(ver) + ';MZ_FILES=' + json.dumps([[m, len(J[m])] for m in bins]) + '\n'; J['extras'] = 'window.MZ_EXTRAS={"step":[],"pages":[]}\n'  # the pages of the service manual stay on the PC
    for n, s in J.items(): open(os.path.join(O, 'data', n + '.js'), 'w').write(s)
    page(J, share); tri = sum(int(u) * g[3] // 3 for u, g in zip(use, G)); print(f'{"share" if share else "phone"}{" light" if light else ""}: {tri / 1e6:.2f} million triangles, {sum(g[2] for g in G) / 1e6:.2f} million corners, {size / 1e6:.1f} MB, {time.time() - t0:.0f} s')


HEAD = '''<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Mazda 323 S 1.8 16V</title>
<meta name="claude:search" content="Interactive 3D model of a 1996 Mazda 323 S sedan (BA) with the 1.8 16V BP engine. Turn it with one finger, tap any part or bolt for its name, size, spanner and torque, cut it open, pull it apart, measure, and follow step-by-step repair guides. A workshop companion for the phone.">
<meta name="theme-color" content="#fbfbfa" media="(prefers-color-scheme: light)"><meta name="theme-color" content="#23272a" media="(prefers-color-scheme: dark)">
'''


def page(J, share=False):
    """index.html with its files next to it, and the same as a single file"""
    css = [open(os.path.join(V, n)).read() for n in ('style.css', 'phone.css')]; app = open(os.path.join(V, 'app.js')).read(); app = neutral(app) if share else app; head = HEAD.replace('<title>Mazda 323 S 1.8 16V</title>', '<title>Mazda 323 in 3D</title>') if share else HEAD
    no = '<noscript><style>.load{display:none}.nojs{font:17px/1.5 sans-serif;padding:32px 24px;max-width:32em}</style><p class="nojs">%s</p></noscript>\n'  # shown by apps that only preview a page
    for n in ('style.css', 'phone.css'): shutil.copy(os.path.join(V, n), O)
    open(os.path.join(O, 'app.js'), 'w').write(app)
    open(os.path.join(O, 'index.html'), 'w').write(head + '<link rel="stylesheet" href="style.css"><link rel="stylesheet" href="phone.css">\n</head>\n<body>' + no % 'This 3D model needs JavaScript. Please open it in Chrome or Safari.' + '<div id="app"></div><script src="data/index.js"></script><script src="data/extras.js"></script><script src="app.js"></script></body>\n</html>\n')
    J = dict(J); ix = J.pop('index') + J.pop('extras'); one = lambda s: '<script>' + s.replace('</script', '<\\/script') + '</script>\n'
    open(os.path.join(O, 'Mazda323.html' if share else 'mazda323.html'), 'w').write(head + '<style>' + '\n'.join(css) + '</style>\n</head>\n<body>' + no % '<b>Mazda 323 in 3D</b><br>This app only shows a preview. Android: open the file with Chrome. iPhone: a file does not work there, ask for the link.' + '<div id="app"><div class="load"><div class="load-in"><h1>Mazda 323 S 1.8 16V</h1><p>Loading the model…</p></div></div></div>\n' + one('window.MZ=function(n,s){MZ.q[n]=s};MZ.q={};' + ix) + ''.join(one(s) for s in J.values()) + one(app) + '</body>\n</html>\n')


if __name__ == '__main__': main('light' in sys.argv[1:], 'share' in sys.argv[1:])
