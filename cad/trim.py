"""Seats: where two parts of the same assembly touch, the softer or smaller one is cut to the shape of the other, so nothing overlaps.
The list of pairs is reference/seats.json, written by `clash.py --seat`.  Parts that move against each other are never cut here (they need real clearance)."""
import os, json, pickle, hashlib, numpy as np, manifold3d as m3
from concurrent.futures import ProcessPoolExecutor
H = os.path.dirname(os.path.abspath(__file__)); B = os.path.join(H, '..', 'build'); LIST = os.path.join(H, '..', 'reference', 'seats.json'); DRILL = os.path.join(H, '..', 'reference', 'drills.json')  # holes and spot faces for the bolts, written by bolts.py --drill
# hand-made rules: part to cut, cutting part, gap in mm  (prefix match with *)
RULES = [('fbrk.caliper', 'fbrk.pad_i', .5), ('fbrk.caliper', 'fbrk.pad_o', .5), ('fsus.knuckle', 'fbrk.pad_i', 1.5), ('eng.tcover_middle', 'cool.inlet', 2.5), ('eng.tcover_lower', 'cool.inlet', 2.5), ('eng.tcover_middle', 'mnt.no3_brace', 1.5), ('eng.tcover_upper', 'mnt.no3_brace', 1.5),
         ('eng.tcover_lower', 'eng.waterpump', 1.), ('eng.tcover_middle', 'eng.waterpump', 1.), ('exh.shield', 'exh.o2', 3.), ('exh.shield', 'cool.bypass', 0), ('fsus.knuckle', 'fbrk.abs', .4), ('rbrk.shoe_f', 'rbrk.spring_up', 0), ('rbrk.shoe_r', 'rbrk.spring_up', 0), ('rbrk.shoe_f', 'rbrk.spring_low', 0), ('rbrk.shoe_r', 'rbrk.spring_low', 0), ('bod.bay', 'brk.pipe_RLu', 0), ('bod.bay', 'brk.pipe_RRu', 0), ('bod.bay', 'fuel.line_return', 0), ('bod.floor', 'fuel.line_return', 0), ('bod.bay', 'fuel.line_supply', 0), ('bod.floor', 'fuel.line_supply', 0), ('bod.bay', 'fuel.line_vapour', 0), ('bod.floor', 'fuel.line_vapour', 0), ('shl.pillar_c', 'bod.rear', 0), ('ele.starter', 'ele.pinion', .6), ('cool.sealboard', 'cool.bracket', 1.), ('cool.sealboard', 'cool.tank_u', 2.), ('gbx.extlug', 'gbx.case', 0), ('gbx.extlug', 'gbx.bell', 0), ('eng.oilpan', 'drv.jshaft', 4.), ('fbrk.pad_o', 'fbrk.disc', 1.), ('ste.pedestal.left', 'xm.front', 0), ('ste.pedestal.right', 'xm.front', 0), ('mnt.no3', 'bod.bay', 0), ('xm.front', 'farm.fbush', 1.5), ('xm.front', 'farm.arm', 4.), ('exh.shield', 'exh.manifold', 2.), ('shl.bumper_r', 'exh.main', 6.), ('shl.run1', 'shl.door1', 0), ('shl.run2', 'shl.door2', 0), ('shl.run2', 'shl.quarter', 0), ('shl.rgmould', 'shl.boot', 0), ('shl.roofmould', 'shl.side', 0), ('bod.rear', 'shl.boot', 2.), ('shl.lampboot', 'shl.headlamp', 0), ('shl.headlamp', 'shl.bulb_h4', .3), ('shl.cornerlamp', 'shl.bulb_pos', .3), ('shl.indicator', 'shl.bulb_ind', .3),
         ('gbx.case', 'ste.housing', 7.), ('gbx.bell', 'ste.housing', 7.), ('gbx.changejoint', 'gbx.selector', 0), ('gbx.diffcase', 'drv.inner', .3), ('gbx.sidegear1', 'drv.inner', 0), ('gbx.sidegear2', 'drv.inner', 0), ('gbx.inseal', 'gbx.input', 0), ('gbx.diffseal2', 'drv.inner', 0), ('gbx.diffseal1', 'drv.inner', 0), ('fsus.mount', 'fsus.rod', 0), ('rsus.mount', 'rsus.rod', 0), ('drv.outer', 'drv.cage', .4), ('drv.boot_o', 'drv.absring', 0), ('drv.boot_o', 'drv.outer', 0), ('drv.boot_i', 'drv.inner', 0), ('drv.boot_i', 'drv.stopring', 0), ('drv.jseals', 'drv.jshaft', 0), ('drv.bands', 'drv.absring', .2),
         ('int.bachose', 'int.hose', 0), ('ele.washhose2', 'shl.nozzle', 0), ('ele.washhose3', 'shl.nozzle', 0), ('ele.loomcover', 'ele.harness', 0), ('bod.cowlwall', 'brk.booster', 3.), ('int.filter', 'int.maf', 2.5), ('int.airbox', 'int.maf', 1.5), ('int.airlid', 'int.maf', 0), ('eng.cover', 'eng.hook_f', 1.5), ('shl.lamptop', 'shl.cornerlamp', 1.5), ('ign.comb', 'ign.lead.1', 0), ('ign.comb', 'ign.lead.2', 0), ('ign.comb', 'ign.lead.3', 0), ('ign.comb', 'ign.lead.4', 0), ('int.accelclip', 'int.accel', 0), ('ele.loomcover', 'fuel.hose1', .3), ('ste.hiholder', 'ste.pipe_hi', 0), ('brk.vacclamp', 'int.tps', .3), ('shl.staybkt', 'shl.hoodstay', .2), ('ac.liqnut', 'ac.pipe_liq2', 0), ('ac.clip', 'ac.pipe_lo', 0), ('ac.pipe_lo', 'ac.pipe_comp', 0), ('ac.svc_lo', 'ac.pipe_comp', 0), ('ele.plugs', 'ele.connbracket', 0), ('ele.plugs', 'ign.distributor', 0), ('ele.plugs', 'int.iac', 0), ('vac.damper', 'vac.6', 0), ('ele.injharness', 'ele.harness', 0), ('ele.washclip', 'ele.washhose', 0), ('bod.bay', 'fbrk.absplug', .3), ('ele.harness', 'ele.plugs', 0), ('eng.covergasket', 'eng.cam_intake', 3.), ('eng.covergasket', 'eng.cam_exhaust', 5.), ('eng.covergasket', 'ign.distshaft', 1.), ('eng.waterpump', 'eng.timingbelt', 2.), ('eng.waterpump', 'eng.wpshaft', .25), ('int.tps', 'int.butterfly', .3), ('int.throttle', 'int.butterfly', .2), ('farm.bjstud', 'farm.balljoint', 0), ('fbrk.caliper', 'whl.rim.FL', 3.5), ('rbrk.shoe_f', 'rbrk.drum', .4), ('rbrk.shoe_r', 'rbrk.drum', .4), ('rxm.cross', 'rlnk.lat_f', 6.), ('rxm.cross', 'rlnk.lat_r', 6.),
         ('ste.tiestud', 'ste.tieend', 0), ('rbrk.absplug', 'rbrk.abswire', 0), ('fbrk.absplug', 'fbrk.abswire2', 0), ('brk.union_L', 'brk.pipe_RL', 0), ('brk.union_R', 'brk.pipe_RR', 0), ('eng.alternator', 'eng.altrotor', .3), ('fsus.rub_up', 'fsus.spring', 0), ('fsus.rub_lo', 'fsus.spring', 0), ('rsus.spindle', 'rlnk.trail', 1.5), ('rsus.spindle', 'rlnk.lat_f', 2.), ('rsus.spindle', 'rlnk.lat_r', 2.), ('fsus.hub', 'fsus.snapring', .3), ('fbrk.caliper', 'whl.rim.FR', 3.5), ('fsus.dustcover', 'farm.balljoint', 6.), ('eng.cover', 'eng.timingbelt', 2.), ('rbrk.abswire', 'rbrk.abs', 0), ('shl.foam_f', 'shl.bumper_f', .4), ('shl.foam_r', 'shl.bumper_r', .4), ('shl.foam_f', 'shl.beam_f', 0), ('shl.foam_r', 'shl.beam_r', 0), ('shl.liner_f', 'bod.bay', .3), ('shl.liner_f', 'shl.door1', 3.), ('rsus.ears', 'rsus.rod', 1.4), ('bod.washer', 'shl.liner_f', 1.), ('shl.liner_f', 'shl.bumper_f', .3), ('shl.liner_f', 'shl.fender', .3), ('shl.splash_r', 'shl.bumper_r', .3), ('cool.bypassbr', 'cool.bypass', 0), ('shl.splash_r', 'fuel.filler', 3.), ('mnt.no4_spacer', 'bod.member.left', 0), ('exh.shieldpost.-116.246', 'exh.manifold', 0), ('exh.shieldpost.126.246', 'exh.manifold', 0), ('fuel.strap1', 'bod.floor', 0), ('fsta.spacer', 'xm.front', 0),  ('fuel.strap2', 'bod.floor', 0), ('fuel.strapboss1', 'bod.floor', 0), ('fuel.strapboss2', 'bod.floor', 0), ('eng.waterpump', 'eng.tensioner_hub', .5), ('eng.waterpump', 'eng.idler_hub', .5), ('eng.sealplate', 'eng.idler_hub', .5), ('eng.sealplate', 'eng.tensioner_hub', .5), ('rxm.cross', 'bod.rearmember.left', 0), ('rxm.cross', 'bod.rearmember.right', 0), ('cool.fan1.ears', 'cool.tank_u', 0), ('cool.fan2.ears', 'cool.tank_u', 0), ('cool.fan1.ears', 'cool.fan1.shroud', 0), ('cool.fan2.ears', 'cool.fan2.shroud', 0), ('cool.fan1.ears', 'cool.radiator', 0), ('cool.fan2.ears', 'cool.radiator', 0), ('shl.lowgrille', 'shl.bumper_f', 0), ('shl.wiper_driver', 'shl.wipershaft_driver', 0), ('shl.wiper_passenger', 'shl.wipershaft_passenger', 0), ('shl.cowlgrille', 'shl.wipershaft_driver', 1.), ('shl.cowlgrille', 'shl.wipershaft_passenger', 1.), ('bod.cowl', 'shl.wipershaft_driver', .1), ('bod.cowl', 'shl.wipershaft_passenger', .1), ('int.resonance', 'int.hose', 0), ('ac.fwseal', 'ac.pipe_lo', 0), ('ac.fwseal', 'ac.pipe_liq2', 0), ('ac.fwseal', 'bod.bay', 0), ('exh.catshield', 'bod.floor', 0), ('shl.grillebr', 'shl.gpanel', 0), ('shl.mouldclip', 'shl.lampmould', 0), ('shl.mouldclip', 'shl.headlamp', 0), ('shl.mouldclip', 'shl.cornerlamp', 0), ('shl.mouldclip', 'shl.bumper_f', 0), ('shl.mouldclip', 'shl.gpanel', 0), ('shl.mouldclip', 'shl.fender', 0), ('shl.taillamp', 'shl.side', 0), ('shl.fuelpin', 'shl.fillercup', 0), ('shl.pillar_c', 'bod.rear', 0), ('ele.relaybox', 'bod.radsup_u', 0), ('shl.splash_r', 'fuel.breather', 3.), ('shl.pillar_a', 'shl.hinge_hb', 1.), ('shl.mudflap_r', 'shl.bumper_r', .3), ('shl.mudflap_r', 'shl.splash_r', 0), ('shl.mudflap_f', 'shl.liner_f', 0), ('shl.mudflap_f', 'shl.fender', .3), ('shl.plate_r', 'shl.boot', 0), ('shl.bootinner', 'shl.bootarm', 0), ('shl.protector1', 'shl.door1', 0), ('shl.protector2', 'shl.door2', 0), ('farm.arm', 'fsta.link', 5.), ('fbrk.caliper', 'drv.boot_o', 6.), ('fsus.knuckle', 'drv.boot_o', 5.), ('drv.outer', 'drv.race', .3), ('drv.outer', 'drv.balls', .15), ('drv.race', 'drv.balls', .1), ('drv.cage', 'drv.balls', .15), ('drv.boot_o', 'drv.bando', 0), ('drv.boot_o', 'drv.bands', 0), ('drv.boot_i', 'drv.bands', 0), ('fuel.breather', 'fuel.filler', 0), ('drv.boot_i', 'drv.bandi', 0), ('rbrk.cable', 'rbrk.cableend', 0), ('shl.mudflap_r', 'fuel.breather', 3.), ('shl.mudflap_r', 'fuel.filler', 3.), ('eng.breather', 'int.hose', 0), ('bod.bay', 'bod.washer', 3.), ('int.airbox', 'int.filter', 0), ('int.airlid', 'int.filter', 0)]
NEVER = [('fsus.seat_lo', 'whl.tyre.FL'), ('fsta.bar', 'xm.front'), ('gbx.rod', 'gbx.lever')]  # pairs that must be solved by design
HARD = [('rubber', 0), ('gasket', 0), ('belt', 0), ('foam', 0), ('cardboard', 1), ('plastic', 2), ('paint_black', 4), ('steel_zinc', 4.2), ('steel_alum', 4.1), ('alu_cover', 5), ('alu_cast', 5), ('alu', 5.1), ('iron', 6), ('steel_forged', 6.2), ('steel', 7), ('brass', 6.9), ('copper', 6.8), ('ceramic', 8), ('lead', 5)]


def hard(pid, mats):
    if pid.startswith(('bod.', 'shl.', 'xm.', 'rxm.')): return 6.1 if pid in ('bod.bay', 'bod.floor', 'bod.rear') else 5.9
    return max(next((h for k, h in HARD if m.startswith(k)), 3) for m in mats)


def base(pid):
    """id without side letters: a rule for the left part also holds for the right one"""
    return pid[:-2] if pid.endswith(('.L', '.R')) else pid


def dilate(m, g):
    if g <= 0: return m
    d = [np.array(v, float) for v in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1), (1, 1, 1), (1, 1, -1), (1, -1, 1), (1, -1, -1), (-1, 1, 1), (-1, 1, -1), (-1, -1, 1), (-1, -1, -1))]
    return m3.Manifold.batch_boolean([m] + [m.translate(tuple(v / np.linalg.norm(v) * g)) for v in d], m3.OpType.Add)


def _man(v, t):
    me = m3.Mesh(vert_properties=v, tri_verts=t); me.merge(); return m3.Manifold(me)


def _cut(job):
    sig, bodies, tools, holes, thr = job; lo, hi = np.min([b[0].min(0) for b in bodies], 0), np.max([b[0].max(0) for b in bodies], 0)
    near = lambda m, g: m if g <= 0 else m ^ m3.Manifold.cube(tuple((hi - lo + 4 * g + 4).tolist())).translate(tuple((lo - 2 * g - 2).tolist()))  # only what is close to the part has to grow
    T = [dilate(near(_man(v, t).transform(M[:3, :4]), g), g) for v, t, M, g in tools]; o = []
    for nb, (v, t, mat, f, tree, vol) in enumerate(bodies): o.append(_drill(_seat((v, t, mat, f, tree, vol), T, thr), [q[1:] for q in holes if q[0] == nb]))
    return sig, o


def _drill(b, holes):
    """bolt holes [x,y,z, dx,dy,dz, diameter, length, label] of one body, also in its STEP recipe and in the list of measurable holes"""
    if not holes: return b
    import core
    v, t, mat, f, tree, vol = b; a = _man(v, t); C = [core.cyl(q[6], q[7], tuple(q[:3]), tuple(q[3:6]), lab=q[8]) for q in holes]; c = m3.Manifold.batch_boolean([a] + [x.m for x in C], m3.OpType.Subtract)
    if a.volume() - c.volume() < 1e-3: return b
    q = c.decompose(); big = [x for x in q if x.volume() > 4.]; c = c if len(big) == len(q) or not big else m3.Manifold.batch_boolean(big, m3.OpType.Add)
    me = c.to_mesh(); return np.asarray(me.vert_properties)[:, :3].astype(np.float32), np.asarray(me.tri_verts).astype(np.uint32), mat, list(f) + [[1] + w[1:] for x in C for w in x.f], ('d', tree, [x.t for x in C]) if tree else None, vol - a.volume() + c.volume()


def _seat(b, T, thr=.08):
    o = []
    for v, t, mat, f, tree, vol in [b]:
        if not T: return b
        a = _man(v, t); v0 = a.volume(); keep = []
        for c0 in a.decompose():
            c = c0
            for x in T: c = c - x
            if c0.volume() - c.volume() < 1e-3: keep.append(c0); continue
            q = c.decompose(); vm = max((x.volume() for x in q), default=0); keep += [x for x in q if x.volume() > max(thr * vm, 1.)]  # loose slivers left on the far side of the other part go away
        if not keep: o.append((v, t, mat, f, tree, vol)); continue
        c = keep[0] if len(keep) == 1 else m3.Manifold.batch_boolean(keep, m3.OpType.Add); lost = 1 - c.volume() / v0
        if abs(lost) < 1e-7: o.append((v, t, mat, f, tree, vol)); continue
        me = c.to_mesh(); o.append((np.asarray(me.vert_properties)[:, :3].astype(np.float32), np.asarray(me.tri_verts).astype(np.uint32), mat, f, tree if lost < .02 else None, vol))
    return o[0]


def pairs():
    P = {}
    if os.path.exists(LIST):
        for a, b, g in json.load(open(LIST)): P.setdefault(a, {})[b] = g
    for a, b, g in RULES: P.setdefault(a, {})[b] = max(g, P.get(a, {}).get(b, 0))
    return P


def drills(): return json.load(open(DRILL)) if os.path.exists(DRILL) else {}


def apply(D, drill=True):
    """D as returned by asm.load; replaces the bodies of the parts on the list"""
    P = pairs(); ix = {}; bb = {}
    for m, q in D.items():
        for n, p in enumerate(q['parts']): ix.setdefault(base(p['id']), []).append((m, n))
    def box(m, n):
        if (m, n) not in bb:
            p = D[m]['parts'][n]; V = np.vstack([np.array([b[0].min(0), b[0].max(0)]) for b in D[m]['geo'][p['geo']]]); lo, hi = V.min(0), V.max(0)
            C = np.array([[(lo, hi)[i][0], (lo, hi)[j][1], (lo, hi)[k][2]] for i in (0, 1) for j in (0, 1) for k in (0, 1)]) @ p['at'][:3, :3].T + p['at'][:3, 3]; bb[m, n] = C.min(0), C.max(0)
        return bb[m, n]
    dg = lambda m, g: D[m]['dg'][g]
    J = {}; W = []; TL = {}; DR = drills() if drill else {}
    for a, t in P.items():
        for m, n in ix.get(a, []):
            p = D[m]['parts'][n]; lo, hi = box(m, n); inv = np.linalg.inv(p['at']); tl = []
            for b, g in sorted(t.items()):
                for m2, n2 in ix.get(b, []):
                    if (m2, n2) == (m, n): continue
                    l2, h2 = box(m2, n2)
                    if np.any(lo > h2 + g + .1) or np.any(l2 > hi + g + .1): continue
                    q = D[m2]['parts'][n2]; M = (inv @ q['at']).round(4)
                    for k, bd in enumerate(D[m2]['geo'][q['geo']]): tl.append((bd[0], bd[1], M, g, f"{dg(m2, q['geo'])}{k}{M.tobytes().hex()}{g}"))
            TL[m, n] = tl
    for m, q in D.items():
        for n, p in enumerate(q['parts']):
            tl, h = TL.get((m, n), []), DR.get(p['geo'], [])
            if not tl and not h: continue
            sig = hashlib.md5((dg(m, p['geo']) + '|'.join(x[4] for x in tl) + (json.dumps(h) if h else '') + ('t' if p['id'].startswith(('exh.hook', 'fuel.strapboss')) else '')).encode()).hexdigest(); J[sig] = (sig, D[m]['geo'][p['geo']], [x[:4] for x in tl], h, .45 if p['id'].startswith(('exh.hook', 'fuel.strapboss')) else .08); W.append((m, n, p['geo'], sig))
    f = os.path.join(B, 'seats.pkl'); C = {}
    if os.path.exists(f):
        try: C = pickle.load(open(f, 'rb'))
        except Exception: C = {}
    todo = [j for s, j in J.items() if s not in C]; bad = []
    if todo:
        with ProcessPoolExecutor(6) as ex:
            for s, o in ex.map(_cut, sorted(todo, key=lambda j: -sum(len(x[1]) for x in j[2]))): C[s] = o
        C = {s: C[s] for s in J}; pickle.dump(C, open(f + str(os.getpid()), 'wb')); os.replace(f + str(os.getpid()), f)
    use = {}
    for m, n, g, s in W: use.setdefault((m, g), {}).setdefault(s, []).append(n)
    for (m, g), S in use.items():
        tot = sum(p['geo'] == g for p in D[m]['parts'])
        for k, (s, ns) in enumerate(S.items()):
            nm = g if len(S) == 1 and len(ns) == tot else f'{g}~{k}'
            D[m]['geo'][nm] = C[s]
            for n in ns: D[m]['parts'][n]['geo'] = nm
    for m, q in D.items():
        u = {p['geo'] for p in q['parts']}; q['geo'] = {g: b for g, b in q['geo'].items() if g in u}
    return D
