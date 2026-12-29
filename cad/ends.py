"""open ends: every pipe end or nipple must meet another part (hose over it, plug in it, face against it)
usage: ends.py [min diameter] [max diameter]      prints the ends that touch nothing"""
import sys, time, numpy as np, asm, fasteners
from embreex import rtcore_scene as rs; from embreex.mesh_construction import TriangleMesh
# ends that are open on the car as well
FREE = {'exh.main': 'tail pipe', 'gbx.breather': 'breather', 'cool.drain': 'drain', 'eng.crkpulley': '', 'brk.booster': ''}


def rings(v, t, lo, hi):
    """flat round end faces: centre, normal, outer radius, inner radius (0 = solid)"""
    a, b, c = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]; n = np.cross(b - a, c - a); A = np.linalg.norm(n, axis=1); k = A > 1e-6; n = n[k] / A[k][:, None]; A = A[k] / 2; T = t[k]; a = a[k]
    d = (n * a).sum(1); key = np.round(np.c_[n * 200, d * 20]).astype(np.int64); _, g = np.unique(key, axis=0, return_inverse=True); g = g.ravel(); o = []; S = np.bincount(g, A); C = np.bincount(g)
    for i in np.where((S > np.pi * (lo / 2) ** 2 * .12) & (S < np.pi * (hi / 2) ** 2 * 1.02) & (C >= 6))[0]:
        f = np.where(g == i)[0]; F = T[f]; N = (n[f] * A[f][:, None]).sum(0); N /= np.linalg.norm(N)
        # connected pieces of this face
        u, q = np.unique(v[F.ravel()].round(3), axis=0, return_inverse=True); q = q.reshape(-1, 3); p = np.arange(len(u))
        for _ in range(60):
            m = p[q].min(1); w = p.copy(); np.minimum.at(w, q.ravel(), np.repeat(m, 3)); w = w[w]
            if (w == p).all(): break
            p = w
        lab = p[q[:, 0]]
        for l in np.unique(lab):
            j = lab == l; P = u[np.unique(q[j])]; ar = A[f][j].sum(); e = np.sort(q[j][:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2), axis=1); ue, ce = np.unique(e, axis=0, return_counts=True); bd = np.unique(ue[ce == 1])
            if len(bd) < 8: continue
            B = u[bd]; x = np.cross(N, (.3, .5, .81)); x /= np.linalg.norm(x); y = np.cross(N, x); Q = np.c_[B @ x, B @ y]; c0 = (Q.max(0) + Q.min(0)) / 2; r = np.linalg.norm(Q - c0, axis=1); R = r.max()
            if not lo / 2 <= R <= hi / 2: continue
            ou = r > R * .985; inn = r[~ou]; r0 = 0.
            if len(inn):
                if inn.max() - inn.min() > .03 * R + .05: continue
                r0 = float(inn.mean())
            if ou.sum() < 7 or abs(ar - np.pi * (R * R - r0 * r0)) > .06 * np.pi * R * R: continue
            o.append((c0[0] * x + c0[1] * y + (B @ N).mean() * N, N, float(R), r0))
    return o


if __name__ == '__main__':
    t0 = time.time(); lo, hi = [float(q) for q in (sys.argv[1:] + ['3.5', '70'])[:2]] if len(sys.argv) > 2 else (3.5, 70.); D = asm.load(asm.MODS); V, G, names, E = [], [], [], []
    for m, q in D.items():
        c = {}
        for p in q['parts']:
            k = len(names); names.append(p['id']); M = p['at']
            for v, tr, *_ in q['geo'][p['geo']]: w = v @ M[:3, :3].T + M[:3, 3]; V.append(w[tr]); G.append(np.full(len(tr), k))
            if p['geo'] not in c: c[p['geo']] = [r for v, tr, *_ in q['geo'][p['geo']] for r in rings(np.asarray(v, float), np.asarray(tr), lo, hi)]
            E += [(k, M[:3, :3] @ a + M[:3, 3], M[:3, :3] @ n, R, r) for a, n, R, r in c[p['geo']]]
        for b in q['bolts']:
            k = len(names); names.append('~' + (b['n'] or 'bolt'))
            for s, mat in fasteners.get(b['spec'])[0]: me = s.m.to_mesh(); w = np.asarray(me.vert_properties)[:, :3] @ b['at'][:3, :3].T + b['at'][:3, 3]; t = np.asarray(me.tri_verts); V.append(w[t]); G.append(np.full(len(t), k))
    V = np.vstack(V).astype(np.float32); G = np.concatenate(G); sc = rs.EmbreeScene(); TriangleMesh(sc, V); o, d, L, own = [], [], [], []
    for i, (k, a, n, R, r) in enumerate(E):
        x = np.cross(n, (.3, .5, .81)); x /= np.linalg.norm(x); y = np.cross(n, x)
        for w in np.arange(0, 360, 30):
            e = x * np.cos(np.radians(w)) + y * np.sin(np.radians(w)); h = (R + r) / 2 if r else R * .55
            for z in (1.2, 3.):
                o.append(a - n * z + e * (R + .03)); d.append(e); L.append(1.6); own.append(i)  # something around it
                if r: o.append(a - n * z + e * (r - .03)); d.append(-e); L.append(1.6); own.append(i)  # something inside it
            o.append(a + n * .02 + e * h); d.append(n); L.append(2.5); own.append(i)  # something in front of it
            if r: o.append(a + n * .3 + e * r * .5); d.append(-n); L.append(8.); own.append(i)  # plug or pin in the bore
    o, d, L, own = np.array(o, np.float32), np.array(d, np.float32), np.array(L), np.array(own); h = sc.run(o, d, output=1); K = np.array([e[0] for e in E]); ok = (h['primID'] >= 0) & (h['tfar'] < L); ok &= G[np.maximum(h['primID'], 0)] != K[own]; hit = np.bincount(own, ok, minlength=len(E))
    # keep only what sticks out like a nipple: seen from outside, the first thing is its own wall, at about the same radius
    o, d, own = [], [], []
    for i, (k, a, n, R, r) in enumerate(E):
        if hit[i] >= 2: continue
        x = np.cross(n, (.3, .5, .81)); x /= np.linalg.norm(x); y = np.cross(n, x)
        for w in np.arange(0, 360, 30):
            e = x * np.cos(np.radians(w)) + y * np.sin(np.radians(w))
            for z in (3., 6., 9.): o.append(a - n * z + e * (R + 5)); d.append(-e); own.append(i)
    o, d, own = np.array(o, np.float32), np.array(d, np.float32), np.array(own); h = sc.run(o, d, output=1); ok = (h['primID'] >= 0) & (np.abs(h['tfar'] - 5) < 1.7) & (G[np.maximum(h['primID'], 0)] == K[own]); fr = np.bincount(own, ok, minlength=len(E))
    bad = [(names[k], a, n, R, r) for (k, a, n, R, r), c, f in zip(E, hit, fr) if c < 2 and f >= 30]; seen = {}
    for b in bad: seen.setdefault(b[0], []).append(b)
    print(len(E), 'round ends,', len(bad), 'touch nothing', round(time.time() - t0, 1), 's')
    for i in sorted(seen):
        for _, a, n, R, r in seen[i][:8]: print(f'  {i:22s} {"pipe" if r else "stub"} {2 * R:5.1f}{f"/{2 * r:.1f}" if r else "":6s} at {np.round(a).astype(int).tolist()} facing {np.round(n, 1).tolist()} {FREE.get(i, "")}')
        if len(seen[i]) > 8: print(f'  {i:22s} … {len(seen[i]) - 8} more')
