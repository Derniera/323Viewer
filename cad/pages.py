"""stores the service manual pages that the model refers to as small images -> viewer/manual/pNNNN.webp, and writes viewer/data/extras.js"""
import os, re, sys, json, gzip, base64, subprocess, glob
from concurrent.futures import ThreadPoolExecutor
H = os.path.dirname(os.path.abspath(__file__)); V = os.path.join(H, '..', 'viewer'); PDF = os.path.join(H, '..', '..', 'Manuals', 'Protege-1996-1.pdf'); O = os.path.join(V, 'manual')


def need():
    s = open(os.path.join(V, 'data', 'meta.js')).read(); M = json.loads(gzip.decompress(base64.b64decode(re.search(r',"([^"]+)"\)', s).group(1)))); P = set()
    for p in M['parts']: v = p.get('pg') or []; P.update(v if isinstance(v, list) else [v])
    for b in M['bolts']: P.add(b[6]) if b[6] else None
    for d in M['dims'].values(): m = re.match(r'M(\d+)', d[2]); P.add(int(m.group(1))) if m else None
    for m in re.finditer(r'pg: (\[[\d, ]+\]|\d+)', open(os.path.join(V, 'src', 'procedures.js')).read()): v = json.loads(m.group(1)); P.update(v if isinstance(v, list) else [v])
    return sorted(int(x) for x in P)


def page(n):
    f = os.path.join(O, f'p{n:04d}.webp')
    if not os.path.exists(f):
        from PIL import Image; import io; r = subprocess.run(['pdftoppm', '-r', '135', '-gray', '-f', str(n), '-l', str(n), '-singlefile', PDF], capture_output=True).stdout; Image.open(io.BytesIO(r)).save(f, quality=52, method=4)
    return os.path.getsize(f)


if __name__ == '__main__':
    os.makedirs(O, exist_ok=True); L = need() if '--extras' not in sys.argv else []
    if L and not os.path.exists(PDF): print('No manual found at', os.path.normpath(PDF), '- the viewer works without its pages.'); L = [n for n in L if os.path.exists(os.path.join(O, f'p{n:04d}.webp'))]
    with ThreadPoolExecutor(4) as ex: s = sum(ex.map(page, L))
    P = sorted(int(os.path.basename(f)[1:5]) for f in glob.glob(os.path.join(O, 'p*.webp'))); S = sorted(os.path.basename(f)[:-5] for f in glob.glob(os.path.join(H, '..', 'export', 'step', '*.step')))
    open(os.path.join(V, 'data', 'extras.js'), 'w').write('window.MZ_EXTRAS=' + json.dumps(dict(step=S, pages=P)) + '\n'); print(len(L), 'pages', round(s / 1e6, 1), 'MB;', len(S), 'STEP files listed')
