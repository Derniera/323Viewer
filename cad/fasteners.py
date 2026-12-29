"""Fastener library.  JIS small-hex heads as used by Mazda (M8 = 12 mm spanner, M10 = 14, M12 = 17 ...).
spec:  FB8x25 flange bolt | HB hex bolt + washer | SB long-shank bolt | N8 flange nut | NH hex nut | NC castle nut | NL22 staked hub nut
       ST8x40 stud | SC5x12 cross-head screw | SH6x16 socket head | BJ10x24 banjo bolt | PL18x12 plug | WA8 washer | CP3x25 cotter pin | WN12 wheel nut
suffix b = black, r = exhaust (rusty), s = plain steel ; default yellow zinc.   optional pitch: FB10x40p1.5"""
import re, functools
from core import *

PITCH = {3: .5, 4: .7, 5: .8, 6: 1.0, 8: 1.25, 9: 1.0, 10: 1.25, 11: 1.25, 12: 1.25, 14: 1.5, 16: 1.5, 18: 1.5, 20: 1.5, 22: 1.5, 24: 1.5, 30: 1.5}
AF = {4: 7, 5: 8, 6: 10, 8: 12, 9: 14, 10: 14, 11: 17, 12: 17, 14: 19, 16: 22, 18: 24, 20: 27, 22: 29, 24: 32, 30: 36}
HH = {4: 3, 5: 4, 6: 5.2, 8: 7.2, 9: 8, 10: 8.8, 11: 10, 12: 11, 14: 12.5, 16: 14, 18: 10, 20: 10, 22: 16, 24: 12, 30: 12}
FD = {4: 9.5, 5: 11.5, 6: 14, 8: 18.5, 9: 20, 10: 22.5, 11: 25, 12: 26, 14: 30, 16: 34, 18: 32, 20: 34, 22: 38, 24: 40, 30: 44}
KIND = dict(FB='Flange bolt', HB='Hex bolt with washer', SB='Shouldered bolt', N='Flange nut', NH='Hex nut', NC='Castle nut', NL='Staked hub nut', ST='Stud', SC='Cross-head screw', SH='Socket-head screw', BJ='Banjo bolt', PL='Plug', WA='Washer', CP='Cotter pin', WN='Wheel nut', FN='Pipe flare nut', WD='Weld nut, part of the body')


def parse(spec):
    k, d, L, p, s = re.match(r'([A-Z]+?)(\d+\.?\d*)(?:x(\d+\.?\d*))?(?:p(\d\.?\d*))?([brs]*)$', spec).groups()
    d = float(d); return k, d, float(L or 0), float(p) if p else PITCH.get(int(d), 1.5), s


def info(spec):
    k, d, L, p, s = parse(spec); t = f'M{d:g} × {p:g}'
    r = dict(type=KIND[k], thread=t if k not in ('WA', 'CP') else '', length=L, head=0)
    if k in ('FB', 'HB', 'SB', 'N', 'NH', 'NC', 'BJ', 'PL', 'NL', 'WN', 'FN'): r['head'] = 21 if k == 'WN' else 10 if k == 'FN' else AF.get(int(d), 0)
    if k == 'SH': r['head'] = {4: 3, 5: 4, 6: 5, 8: 6, 10: 8, 12: 10}.get(int(d), 0); r['hex'] = 'Allen'
    if k == 'SC': r['hex'] = 'Phillips no.2'
    if k == 'CP': r['thread'] = f'Ø{d:g} mm'
    return r


@functools.lru_cache(None)
def get(spec):
    """-> [(S,mat),...] seat at z=0, shank towards +z, head towards -z ; info dict"""
    k, d, L, p, s = parse(spec); i = int(d); m = 'steel_black' if 'b' in s else 'rust' if 'r' in s else 'steel' if 's' in s else 'zinc'; th = f'thread_{"k" if "b" in s else "r" if "r" in s else "s" if "s" in s else "z"}:{p:g}'
    af, hh, fd = AF.get(i, 10), HH.get(i, 6), FD.get(i, 14); I = info(spec)
    if k in ('FB', 'HB', 'SB', 'BJ', 'PL'):
        w = max(1.6, d * .16); head = hexa(af, hh, a='-z', p=(0, 0, 0)) + (rev([(0, 0), (fd / 2, 0), (fd / 2, w * .55), (af * .56, w * 1.5), (0, w * 1.5)], a='-z', log=False) if k != 'HB' else cyl(fd * 1.06, d * .18, a='-z', c=.2, log=False))
        head = head - cyl(af * .5, .5, (0, 0, -hh - .01), log=False); tl = L if k in ('BJ', 'PL') else min(L, 2 * d + 6) if L > 2.6 * d else L - p * .8; tl = min(tl, L)
        if k == 'SB': tl = min(L, 1.6 * d)
        sh = L - tl; body = head + cyl(d * .985, sh + .3, (0, 0, -.2), log=False) if sh > .05 else head
        t = cyl(d, tl, (0, 0, sh), c=min(p, tl / 3), log=False)
        if k == 'BJ': t = t - [cyl(d * .5, L * .8, (0, 0, L * .3), log=False), cyl(d * .3, d * 2, (-d, 0, L * .42), 'x', log=False)]; 
        return [(body, m), (t, th)], I
    if k in ('N', 'NH', 'NC', 'NL', 'FN'):
        h = {'N': d * .95, 'NH': d * .8, 'NC': d * .95, 'NL': 15, 'FN': 13}[k]; w = max(1.6, d * .16)
        b = hexa(af if k != 'FN' else 10, h, a='-z')
        if k in ('N', 'NL'): b = b + rev([(0, 0), (fd / 2, 0), (fd / 2, w * .5), (af * .56, w * 1.4), (0, w * 1.4)], a='-z', log=False)
        if k == 'NC': b = b + cyl(af * .82, d * .45, (0, 0, -h - d * .4), log=False) - [box(d * .28, af * 2, d * .42, (0, 0, -h - d * .24)).rot('z', q) for q in (0, 60, 120)]
        if k == 'NL': b = b + tub(d + 5, d, 5, (0, 0, -h - 4.5))
        if k == 'FN': b = b + cyl(d * .98, 9, log=False)
        t = cyl(d * 1.04, h + 14, (0, 0, -h - 7), log=False) if k != 'FN' else cyl(5, 40, (0, 0, -20), log=False)
        return [(b - t, m)], I
    if k == 'WD': a = {5: 9, 6: 10, 8: 14, 10: 17, 12: 19, 14: 22}.get(i, d * 1.6); return [(hexa(a, d * .82, a='-z') - cyl(d * 1.02, d * 3, (0, 0, -d * 2), log=False), 'steel_zinc')], I
    if k == 'WN':
        b = hexa(21, 17, (0, 0, -4), '-z') + rev([(0, 0), (6.6, 0), (10.5, 5), (10.5, 6), (0, 6)], p=(0, 0, 2), a='-z', log=False) - cyl(12.3, 60, (0, 0, -16), log=False); return [(b, 'steel_chrome')], I
    if k == 'ST': a = min(L * .4, 1.5 * d); return [(cyl(d * .93, L - 1.6 * a, (0, 0, a * .8), log=False), m), (cyl(d, a, c=p * .7, log=False) + cyl(d, a, (0, 0, L - a), c=p * .7, log=False), th)], I
    if k == 'SC':
        H = d * 2; b = rev([(0, 0), (H / 2, 0), (H / 2, d * .35, d * .3), (H * .28, d * .72), (0, d * .72)], a='-z', log=False) - [box(d * .28, d * 1.1, d * .6, (0, 0, -d * .72)).rot('z', q) for q in (0, 90)]
        return [(b, m), (cyl(d, L, (0, 0, -.05), c=.4, log=False), th)], I
    if k == 'SH': return [(cyl(d * 1.5, d, a='-z', c=.4, log=False) - hexa(I['head'], d * .6, (0, 0, -d * .45), '-z', c=0), m), (cyl(d, L, (0, 0, -.05), c=p * .7, log=False), th)], I
    if k == 'WA': return [(tub(d * 2.1, d * 1.07, max(1.2, d * .18), a='-z'), m)], I
    if k == 'CP': return [(pipe([(-L * .15, 0, 0), (0, d * .5, 0), (L, d * .55, 0)], d * .5, sp=False, Rb=1, log=False) + pipe([(-L * .15, 0, 0), (0, -d * .5, 0), (L * .8, -d * .5, 0), (L, -L * .3, 0)], d * .5, Rb=1, log=False), 'steel')], I
    raise ValueError(spec)
