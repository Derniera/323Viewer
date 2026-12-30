"""outer panels that a neighbour cuts open up to the outside:  through.py
The trim rules (trim.py) and bolt holes remove whatever overlaps, so clash.py cannot see a hinge or a bolt tip that comes through the paint.
Listed are the removed pieces that reach the outer surface.  Normal: badges, washer nozzles, aerial."""
import asm, trim, numpy as np
from shellgeo import skin
PANELS = ('shl.hood', 'shl.boot', 'shl.door1', 'shl.door2', 'shl.side', 'shl.roof', 'shl.bumper_f', 'shl.bumper_r', 'shl.fuellid', 'shl.gpanel', 'shl.lampmould')


def bodies(D, i): return [(p, b) for q in D.values() for p in q['parts'] if p['id'] == i for b in q['geo'][p['geo']]]
def solid(p, b): return trim._man(b[0], b[1]).transform(p['at'][:3, :4])


if __name__ == '__main__':
    K = skin(); D = asm.load(asm.MODS); E = asm.load(['m_shell', 'm_shell2', 'm_body'], raw=True); R = trim.pairs(); n = 0
    for i in sorted({p['id'] for q in D.values() for p in q['parts'] if trim.base(p['id']) in PANELS}):
        for now, raw in zip(bodies(D, i), bodies(E, i)):
            for x in (solid(*raw) - solid(*now)).decompose():
                if x.volume() < 1.5: continue
                b = np.array(x.bounding_box()); v = np.asarray(x.to_mesh().vert_properties)[:, :3].astype(float); w = v * [1, 1 if v[:, 1].mean() > 0 else -1, 1]
                if np.linalg.norm(K.on(w) - w, axis=1).min() > .45: continue
                who = sorted({t + s for t in R.get(trim.base(i), {}) for s in ('', '.L', '.R') for q in bodies(D, t + s) if solid(*q).min_gap(x, 1.) < .3}); n += 1
                print(f"{i:15s} {x.volume():7.1f} mm3 at {np.round((b[:3] + b[3:]) / 2).astype(int).tolist()} size {np.round(b[3:] - b[:3], 1).tolist()}  {', '.join(who) or 'bolt hole'}")
    print(n, 'openings')
