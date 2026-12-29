"""STEP export: replays the recipe of every exactly modelled part in OpenCascade (car coordinates, mm).
Each file is checked: its volume must match the mesh (exact round shapes may be up to 5 % larger than the faceted mesh).  Castings and pressings are free-form meshes -> use 'Save STL' in the viewer."""
import sys, os, time, math, json, numpy as np, multiprocessing as mp
import asm
OUT = os.path.join(asm.H, '..', 'export', 'step')


def occ(t):
    from nanocct.gp import gp_Pnt, gp_Dir, gp_Ax1, gp_Ax2, gp_Vec, gp_Trsf, gp_Circ, gp_Pln
    from nanocct.GC import GC_MakeArcOfCircle
    from nanocct.BRepBuilderAPI import BRepBuilderAPI_MakeEdge as E, BRepBuilderAPI_MakeWire as W, BRepBuilderAPI_MakeFace as Fc, BRepBuilderAPI_Transform, BRepBuilderAPI_MakePolygon as Pg
    from nanocct.BRepPrimAPI import BRepPrimAPI_MakeRevol, BRepPrimAPI_MakePrism, BRepPrimAPI_MakeSphere, BRepPrimAPI_MakeTorus, BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
    from nanocct.BRepAlgoAPI import BRepAlgoAPI_Fuse, BRepAlgoAPI_Cut, BRepAlgoAPI_Common
    from nanocct.BRepOffsetAPI import BRepOffsetAPI_MakePipe
    from nanocct.NCollection import NCollection_List__TopoDS_Shape as LST
    from nanocct.ShapeFix import ShapeFix_Face
    k = t[0]
    def boole(cls, A, B):
        a, b = LST(), LST(); [a.Append(x) for x in A]; [b.Append(x) for x in B]; o = cls(); o.SetArguments(a); o.SetTools(b); o.SetRunParallel(False); o.SetFuzzyValue(1e-4); o.Build(); return o.Shape()
    def wire(e, f):
        if e[0][0] == 'C': c, r = e[0][1], e[0][2]; return W(E(gp_Circ(gp_Ax2(f(c), gp_Dir(0, 0, 1)), r)).Edge()).Wire()
        if e[0][0] == 'P':
            p = Pg(); [p.Add(f(q)) for q in e[0][1]]; p.Close(); return p.Wire()
        w = W()
        for q in e:
            if q[0] == 'L':
                if np.hypot(*(np.asarray(q[1]) - q[2])) > 1e-6: w.Add(E(f(q[1]), f(q[2])).Edge())
            else: w.Add(E(GC_MakeArcOfCircle(f(q[1]), f(q[2]), f(q[3])).Value()).Edge())
        return w.Wire()
    if k == 'r':
        f = lambda p: gp_Pnt(max(float(p[0]), 0.), 0., float(p[1])); face = Fc(gp_Pln(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)), wire(t[1], f)).Face(); ax = gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)); return (BRepPrimAPI_MakeRevol(face, ax) if t[2] >= 360 else BRepPrimAPI_MakeRevol(face, ax, math.radians(t[2]))).Shape()
    if k == 'e':
        f = lambda p: gp_Pnt(float(p[0]), float(p[1]), float(t[3])); m = Fc(wire(t[1][0], f), True)
        fc = m.Face(); holes = [Fc(wire(e, f), True).Face() for e in t[1][1:]]; v = gp_Vec(0, 0, float(t[2])); s = BRepPrimAPI_MakePrism(fc, v).Shape()
        return boole(BRepAlgoAPI_Cut, [s], [BRepPrimAPI_MakePrism(h, v).Shape() for h in holes]) if holes else s
    if k == 's': return BRepPrimAPI_MakeSphere(gp_Pnt(*map(float, t[2])), float(t[1])).Shape()
    if k == 't': return BRepPrimAPI_MakeTorus(float(t[1]), float(t[2])).Shape()
    if k == 'x': F = np.asarray(t[1], float); g = gp_Trsf(); g.SetValues(*[float(x) for x in F[:3].ravel()]); return BRepBuilderAPI_Transform(occ(t[2]), g, True).Shape()
    if k == 'u': return boole(BRepAlgoAPI_Fuse, [occ(t[1])], [occ(t[2])])
    if k == 'U': L = [occ(x) for x in t[1]]; return L[0] if len(L) == 1 else boole(BRepAlgoAPI_Fuse, L[:1], L[1:])
    if k == 'd': return boole(BRepAlgoAPI_Cut, [occ(t[1])], [occ(x) for x in t[2]])
    if k == 'i': return boole(BRepAlgoAPI_Common, [occ(t[1])], [occ(t[2])])
    if k == 'h':
        n = np.asarray(t[1], float); from core import frame; F = frame(n, None, n * (t[2])); g = gp_Trsf(); g.SetValues(*[float(x) for x in F[:3].ravel()]); b = BRepBuilderAPI_Transform(BRepPrimAPI_MakeBox(gp_Pnt(-6000, -6000, 0), gp_Pnt(6000, 6000, 6000)).Shape(), g, True).Shape(); return boole(BRepAlgoAPI_Cut, [occ(t[3])], [b])
    if k == 'p':
        _, pts, d_, di, Rb = t; P = [np.asarray(p[:3], float) for p in pts]; w = W(); a = P[0]; first = None
        for i in range(1, len(P)):
            if i < len(P) - 1:
                r = pts[i][3] if len(pts[i]) > 3 else Rb; u, v = P[i - 1] - P[i], P[i + 1] - P[i]; lu, lv = np.linalg.norm(u), np.linalg.norm(v); u, v = u / lu, v / lv; an = math.acos(np.clip(u @ v, -1, 1))
                if r > 0 and an < math.pi - .01: tt = min(r / math.tan(an / 2), .48 * lu, .48 * lv); r = tt * math.tan(an / 2); o = P[i] + (u + v) / np.linalg.norm(u + v) * r / math.sin(an / 2); p1, p2 = P[i] + u * tt, P[i] + v * tt; md = P[i] - o; md = o + md / np.linalg.norm(md) * r; w.Add(E(gp_Pnt(*a), gp_Pnt(*p1)).Edge()); w.Add(E(GC_MakeArcOfCircle(gp_Pnt(*p1), gp_Pnt(*md), gp_Pnt(*p2)).Value()).Edge()); a = p2; continue
            w.Add(E(gp_Pnt(*a), gp_Pnt(*P[i])).Edge()); a = P[i]
        z = P[1] - P[0]; ax = gp_Ax2(gp_Pnt(*P[0]), gp_Dir(*z)); c = lambda dd: BRepOffsetAPI_MakePipe(w.Wire(), Fc(W(E(gp_Circ(ax, dd / 2)).Edge()).Wire()).Face()).Shape(); s = c(d_); return boole(BRepAlgoAPI_Cut, [s], [c(di)]) if di else s
    raise ValueError(k)


def vol(s):
    from nanocct.GProp import GProp_GProps; from nanocct.BRepGProp import BRepGProp; g = GProp_GProps(); BRepGProp.VolumeProperties_s(s, g); return g.Mass()


def one(name, title, bodies, F, q):
    try:
        from nanocct.STEPControl import STEPControl_Writer, STEPControl_StepModelType; from nanocct.Interface import Interface_Static; from nanocct.BRepCheck import BRepCheck_Analyzer
        os.dup2(os.open(os.devnull, os.O_WRONLY), 1); w = STEPControl_Writer(); Interface_Static.SetCVal_s('write.step.product.name', title)
        for t, v in bodies:
            s = occ(('x', F, t)); V = abs(vol(s)); 
            if not -max(.012 * abs(v), 2) <= V - abs(v) <= max(.05 * abs(v), 2): return q.put((name, f'volume {V:.0f} instead of {abs(v):.0f}'))
            if not BRepCheck_Analyzer(s).IsValid(): return q.put((name, 'invalid solid'))
            w.Transfer(s, STEPControl_StepModelType.STEPControl_AsIs)
        w.Write(os.path.join(OUT, name + '.step')); q.put((name, 'ok'))
    except Exception as e: q.put((name, 'error ' + str(e)[:80]))


if __name__ == '__main__':
    import nanocct.BRepAlgoAPI, nanocct.STEPControl, re; t0 = time.time(); os.makedirs(OUT, exist_ok=True); D = asm.load(asm.MODS); J = []; no = 0
    for m, d in D.items():
        seen = set()
        for p in d['parts']:
            if p['geo'] in seen: continue
            seen.add(p['geo']); b = d['geo'][p['geo']]
            if any(x[4] is None for x in b): no += 1; continue
            J.append((re.sub(r'\.(L|R|\d+)$', '', p['id']), p['name'], [(x[4], x[5]) for x in b], p['at']))
    only = sys.argv[1:]; J = [j for j in J if not only or any(j[0].startswith(o) for o in only)]; q = mp.Queue(); run = {}; res = {}; i = 0; LIM = 40
    while i < len(J) or run:
        while i < len(J) and len(run) < 4: P = mp.Process(target=one, args=(*J[i], q)); P.start(); run[J[i][0]] = (P, time.time()); i += 1
        while not q.empty(): a, b = q.get(); res[a] = b
        for n in list(run):
            P, t = run[n]
            if not P.is_alive(): P.join(); run.pop(n)
            elif time.time() - t > LIM: P.kill(); run.pop(n); res[n] = 'too slow'
        time.sleep(.02)
    time.sleep(.2)
    while not q.empty(): a, b = q.get(); res[a] = b
    ok = sorted(n for n in res if res[n] == 'ok'); bad = {n: r for n, r in res.items() if r != 'ok'}; bad.update({j[0]: 'crashed' for j in J if j[0] not in res})
    if not only:
        for f in os.listdir(OUT):
            if f[:-5] not in ok: os.remove(os.path.join(OUT, f))
    print(len(ok), 'STEP files ok,', len(bad), 'failed,', no, 'free-form parts (STL from the viewer),', round(time.time() - t0), 's'); print(dict(list(bad.items())[:40])); json.dump(dict(ok=ok, bad=bad), open(os.path.join(OUT, '..', 'step_report.json'), 'w'), indent=1)
