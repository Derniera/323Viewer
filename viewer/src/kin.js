// Kinematics of the car: returns one 4x4 matrix per motion group (vehicle frame: x forward, y left, z up, mm)
import { Matrix4, Vector3, Quaternion } from './lib/three.module.js';
const V = (a) => new Vector3(a[0], a[1], a[2]), D2R = Math.PI / 180;
const Tm = (v) => new Matrix4().makeTranslation(v.x, v.y, v.z);
export function about(p, axis, ang) { return Tm(p).multiply(new Matrix4().makeRotationAxis(axis, ang)).multiply(Tm(p.clone().negate())); }
function minRot(a, b) { return new Matrix4().makeRotationFromQuaternion(new Quaternion().setFromUnitVectors(a.clone().normalize(), b.clone().normalize())); }
function move(p0, d0, p1, d1) { return Tm(p1).multiply(minRot(d0, d1)).multiply(Tm(p0.clone().negate())); }
function stretch(p, a, s) { // scale by s along unit axis a, point p fixed
  const m = new Matrix4(), k = s - 1; m.set(1 + k * a.x * a.x, k * a.x * a.y, k * a.x * a.z, 0, k * a.y * a.x, 1 + k * a.y * a.y, k * a.y * a.z, 0, k * a.z * a.x, k * a.z * a.y, 1 + k * a.z * a.z, 0, 0, 0, 0, 1);
  return Tm(p).multiply(m).multiply(Tm(p.clone().negate()));
}
const Y = new Vector3(0, 1, 0);

function solve6(A, b) { // gaussian elimination
  const n = 6; for (let i = 0; i < n; i++) { let p = i; for (let r = i + 1; r < n; r++) if (Math.abs(A[r][i]) > Math.abs(A[p][i])) p = r; [A[i], A[p]] = [A[p], A[i]];[b[i], b[p]] = [b[p], b[i]]; const d = A[i][i] || 1e-9; for (let r = 0; r < n; r++) if (r !== i) { const f = A[r][i] / d; if (f) { for (let c = i; c < n; c++) A[r][c] -= f * A[i][c]; b[r] -= f * b[i]; } } } return b.map((x, i) => x / (A[i][i] || 1e-9));
}
class Corner { // rigid upright solved from its real joints
  constructor(o) { Object.assign(this, o); this.x = [0, 0, 0, 0, 0, 0]; this.ax = o.TOP.clone().sub(o.SC).normalize(); this.n1 = new Vector3().crossVectors(this.ax, new Vector3(1, 0, 0)).normalize(); this.n2 = new Vector3().crossVectors(this.ax, this.n1).normalize(); this.wc = new Vector3(o.wx, o.wy, 0); }
  mat(x) { const w = new Vector3(x[3], x[4], x[5]), a = w.length(); const R = a > 1e-9 ? new Matrix4().makeRotationAxis(w.clone().divideScalar(a), a) : new Matrix4(); return Tm(this.wc.clone().add(new Vector3(x[0], x[1], x[2]))).multiply(R).multiply(Tm(this.wc.clone().negate())); }
  res(x, links, q) {
    const M = this.mat(x), r = []; for (const [f, m, l] of links) r.push(m.clone().applyMatrix4(M).distanceTo(f) - l);
    const s = this.SC.clone().applyMatrix4(M), d = this.TOP.clone().sub(s); r.push(d.dot(this.n1.clone().transformDirection(M)), d.dot(this.n2.clone().transformDirection(M))); r.push(x[2] - q); return r;
  }
  solve(links, q) {
    let x = this.x.slice(); for (let it = 0; it < 14; it++) {
      const r = this.res(x, links, q), e = Math.max(...r.map(Math.abs)); if (e < 1e-4) break; const J = [...Array(6)].map(() => Array(6));
      for (let k = 0; k < 6; k++) { const h = k < 3 ? .02 : 2e-5, y = x.slice(); y[k] += h; const s = this.res(y, links, q); for (let i = 0; i < 6; i++) J[i][k] = (s[i] - r[i]) / h; }
      const dx = solve6(J, r.map(v => -v)); let f = 1; const mr = Math.max(Math.abs(dx[3]), Math.abs(dx[4]), Math.abs(dx[5])); if (mr > .35) f = .35 / mr; x = x.map((v, i) => v + f * dx[i]);
    } this.x = x; return this.mat(x);
  }
}

export class Kin {
  constructor(K) {
    this.K = K; const m = (p, s) => new Vector3(p[0], p[1] * s, p[2]); this.c = {};
    const a = K.lean * D2R, co = Math.cos(a), si = Math.sin(a), o = K.eng; this.E = new Matrix4().set(co, 0, si, o[0], 0, 1, 0, o[1], -si, 0, co, o[2], 0, 0, 0, 1); // engine frame, leaning forward
    for (const [n, s] of [['L', 1], ['R', -1]]) {
      const P = { BJ: m(K.BJ, s), TOP: m(K.TOP, s), FB: m(K.FB, s), RB: m(K.RB, s), TIE: m(K.TIE, s), SC: m(K.SC, s), CVO: m(K.CVO, s), IN: m(K.RACK, s), wx: 0, wy: K.HT * s, s }; const c = new Corner(P);
      c.L = [P.BJ.distanceTo(P.FB), P.BJ.distanceTo(P.RB), P.TIE.distanceTo(P.IN)]; const len = n === 'L' ? 372.4 : 429.9, dx = P.CVO.x - K.diff[0], dz = P.CVO.z - K.diff[2]; c.I0 = new Vector3(K.diff[0], P.CVO.y - s * Math.sqrt(len * len - dx * dx - dz * dz), K.diff[2]); c.len = len; this.c['F' + n] = c;
      const Q = { TOP: m(K.R_TOP, s), SC: m(K.R_SC, s), LIF: m(K.LIF, s), LIR: m(K.LIR, s), LOF: m(K.LOF, s), LOR: m(K.LOR, s), TF: m(K.TF, s), TR: m(K.TR, s), wx: -K.WB, wy: K.HT * s, s }; const r = new Corner(Q); r.L = [Q.LOF.distanceTo(Q.LIF), Q.LOR.distanceTo(Q.LIR), Q.TR.distanceTo(Q.TF)]; this.c['R' + n] = r;
    }
    this.s = { phi: 0, gin: 0, gout: 0, gear: 0, clutch: 0, throttle: 0, vics: 0, steer: 0, qf: 0, qr: 0, rollf: 0, rollr: 0, wheel: 0, hood: 0, boot: 0, doorF: 0, doorR: 0, fuel: 0 }; this.springs = {}; this.out = {};
  }
  lift(kind, i, phi) { const K = this.K, pk = K.fire[i] + 360 + (kind === 'in' ? K.pki : K.pke); let d = ((phi - pk) % 720 + 720) % 720; if (d > 360) d -= 720; const u = Math.abs(d / 2 * D2R) / (kind === 'in' ? K.wi : K.we); return u < 1 ? (kind === 'in' ? K.Li : K.Le) * (1 - u * u) ** 2 : 0; }
  rates() { // angular speeds relative to the crank with the clutch closed
    const K = this.K, g = this.s.gear; let out = 0; if (g > 0) { const [a, b] = K.GR[g]; out = -a / b; } else if (g < 0) out = 12 / 38; return { out, diff: -out * K.FD[0] / K.FD[1] };
  }
  advance(dphi) { const s = this.s; s.phi += dphi; const cl = 1 - s.clutch; if (cl > .5) { s.gin += dphi; const r = this.rates(); s.gout += dphi * r.out; s.wheel += dphi * r.diff; } }
  strokes() { const p = ((this.s.phi % 720) + 720) % 720; return this.K.fire.map(f => { const a = ((p - f) % 720 + 720) % 720; return [['Power', 'Exhaust', 'Intake', 'Compression'][Math.floor(a / 180)], a]; }); }
  update() {
    const K = this.K, s = this.s, G = {}, ph = s.phi * D2R, pE = (x, y, z) => new Vector3(x, y, z).applyMatrix4(this.E), dE = (x, y, z) => new Vector3(x, y, z).transformDirection(this.E), e = (x, z, a) => about(pE(x, 0, z), Y, a); G.crank = e(0, 0, ph);
    for (let i = 0; i < 4; i++) {
      const t0 = (i === 0 || i === 3) ? 0 : Math.PI, t = ph + t0, r = K.r, l = K.rod, px = r * Math.sin(t), pz = r * Math.cos(t), h = Math.sqrt(l * l - px * px), p1 = pE(px, K.CY[i], pz), p0 = pE(0, K.CY[i], r * Math.cos(t0));
      G['rod' + (i + 1)] = Tm(p1).multiply(new Matrix4().makeRotationY(Math.asin(-px / l))).multiply(Tm(p0.clone().negate())); G['pis' + (i + 1)] = Tm(dE(0, 0, 1).multiplyScalar(pz + h - (r * Math.cos(t0) + l)));
      for (const [k, sg] of [['in', -1], ['ex', 1]]) { const q = this.lift(k, i, s.phi), a = dE(sg * Math.sin(K.VA * D2R), 0, Math.cos(K.VA * D2R)); G['v' + k + (i + 1)] = Tm(a.clone().multiplyScalar(-q)); const b = pE(sg * 18, 0, K.HZ + 20 * Math.tan(K.VA * D2R)).addScaledVector(a, 58.4); G['v' + k + (i + 1) + 's'] = stretch(b, a, (38 - q) / 38); }
    }
    G.cam_in = e(-K.CX, K.CZ, ph / 2); G.cam_ex = e(K.CX, K.CZ, ph / 2); const D = K.D; G.wp = e(...K.wp, ph * D[0] / D[2]); G.alt = e(...K.alt, ph * D[0] / D[3]); G.ps = e(...K.ps, ph * D[1] / D[4]); G.ac = e(...K.ac, ph * D[1] / D[5]); G.tens = e(K.tens[0], K.tens[1], -ph * K.rCrk / (K.rT + 1.6)); G.idl = e(...K.idl, -ph * K.rCrk / (K.rT + 1.6));
    if (s.gear < 0) { const p = 360 / 38, w = s.gin * 12 / 38; s.gout = w + Math.round((s.gout - w) / p) * p; } // reverse: sleeve teeth in mesh with the idler
    G.oilo = about(pE(0, 0, -3.1), Y, ph * 8 / 9); G.crkrl = new Matrix4().makeTranslation(0, -8 * s.clutch, 0).multiply(G.crank);
    const gi = s.gin * D2R, go = s.gout * D2R, gr = K.GR, sh = (d) => new Matrix4().makeTranslation(0, d, 0), wh = s.wheel * D2R, g = s.gear; G.gin = e(0, 0, gi); G.gout = e(...K.OU, go);
    for (const k of [1, 2]) G['g' + k] = e(...K.OU, -gi * gr[k][0] / gr[k][1]); for (const k of [3, 4, 5]) G['g' + k] = e(0, 0, -go * gr[k][1] / gr[k][0]);
    G.sl12 = G.gout.clone().premultiply(sh(g === 1 ? -5 : g === 2 ? 5 : 0)); G.sl34 = G.gin.clone().premultiply(sh(g === 3 ? -5 : g === 4 ? 5 : 0)); G.sl5 = G.gin.clone().premultiply(sh(g === 5 ? -5 : 0)); G.rev = e(...K.RI, -gi * 12 / 22).premultiply(sh(g < 0 ? -12 : 0)); G.diff = e(...K.DF, wh);
    G.rlb = sh(-8 * s.clutch); G.fork = about(pE(...K.fork[0]), dE(...K.fork[1]), K.fork[2] * s.clutch); G.slv = sh(K.fork[3] * s.clutch); G.throttle = about(pE(...K.thr), dE(...K.chx), -s.throttle * 1.35);
    { const v = s.vics * Math.PI / 2, d = dE(...K.chz).multiplyScalar(17 * (Math.sin(Math.PI / 4 - v) - Math.SQRT1_2)); G.vics = about(pE(K.vic[0], 0, K.vic[1]), dE(0, 1, 0), v); G.vicr = new Matrix4().makeTranslation(d.x, d.y, d.z); } // shutter valves and the rod of their actuator
    // steering
    const rk = -s.steer * 69; // rack behind the axle: steering left pushes the rack to the right
    G.rack = sh(rk); G.pinion = about(V(K.pinion[0]), V(K.pinion[1]), -rk / K.pinion[2]); G.ishaft = about(V(K.ishaft[0]), V(K.ishaft[1]), -rk / K.pinion[2]);
    for (const n of ['L', 'R']) {
      const c = this.c['F' + n], q = Math.min(45, s.qf + (n === 'L' ? 1 : -1) * s.rollf),  /* there the strut reaches its rubber stop */ I = c.IN.clone().add(new Vector3(0, rk, 0)), M = c.solve([[c.FB, c.BJ, c.L[0]], [c.RB, c.BJ, c.L[1]], [I, c.TIE, c.L[2]]], q), k = 'F' + n; G[k + '.kn'] = M;
      const bj = c.BJ.clone().applyMatrix4(M), ax = c.FB.clone().sub(c.RB).normalize(), pr = (p) => { const d = p.clone().sub(c.RB); return d.addScaledVector(ax, -d.dot(ax)); }; const a0 = pr(c.BJ), a1 = pr(bj), an = Math.atan2(new Vector3().crossVectors(a0, a1).dot(ax), a0.dot(a1)); G[k + '.arm'] = about(c.RB, ax, an); this.strut(G, k, c, M); this.bar(G, k, 'fbar' + n, K.fsta, c.s, G[k + '.arm']);
      const t1 = c.TIE.clone().applyMatrix4(M); G[k + '.tie'] = move(c.IN, c.TIE.clone().sub(c.IN), I, t1.clone().sub(I));
      const spin = about(new Vector3(0, 0, 0), Y, wh); G[k + '.wh'] = M.clone().multiply(spin); G[k + '.in'] = e(...K.DF, wh); const o = c.CVO.clone().applyMatrix4(M), dx = o.x - K.diff[0], dz = o.z - K.diff[2], iy = o.y - c.s * Math.sqrt(Math.max(1, c.len * c.len - dx * dx - dz * dz)), I1 = new Vector3(K.diff[0], iy, K.diff[2]), d0 = c.CVO.clone().sub(c.I0), d1 = o.clone().sub(I1); G[k + '.sh'] = move(c.I0, d0, I1, d1).multiply(about(c.I0, d0.clone().normalize(), wh * c.s));
      const half = (d, a) => d.clone().normalize().add(a).normalize(), a0c = new Vector3(0, c.s, 0), h0 = half(d0, a0c), h1 = half(d1, a0c.clone().transformDirection(M)); G[k + '.cg'] = move(c.CVO, h0, o, h1).multiply(about(c.CVO, h0, wh * c.s)); // cage and balls halve the joint angle
      this.out[k] = this.angles(c, M); this.out[k].plunge = (iy - c.I0.y) * c.s;
      const r = this.c['R' + n], qr = Math.min(30, s.qr + (n === 'L' ? 1 : -1) * s.rollr),  /* from there the tyre touches the edge of the rear bumper */ N = r.solve([[r.LIF, r.LOF, r.L[0]], [r.LIR, r.LOR, r.L[1]], [r.TF, r.TR, r.L[2]]], qr), kr = 'R' + n; G[kr + '.kn'] = N; this.strut(G, kr, r, N); this.bar(G, kr, 'rbar' + n, K.rsta, r.s, N); const lk = (a, b) => move(a, b.clone().sub(a), a, b.clone().applyMatrix4(N).sub(a)); G[kr + '.lf'] = lk(r.LIF, r.LOF); G[kr + '.lr'] = lk(r.LIR, r.LOR); G[kr + '.tl'] = lk(r.TF, r.TR); G[kr + '.wh'] = N.clone().multiply(about(new Vector3(-K.WB, 0, 0), Y, wh)); this.out[kr] = this.angles(r, N);
    }
    for (const [m, v] of Object.entries(K.hinge)) { const [p, a, ang, key] = v; G[m] = about(V(p), V(a), ang * D2R * (s[key] || 0)); } // panels that open
    this.G = G; return G;
  }
  bar(G, k, b, [p0, q0, ax], s, M) { // end of a stabilizer bar: turned about its bushes until the link fits
    const A0 = new Vector3(p0[0], p0[1] * s, p0[2]), B0 = new Vector3(q0[0], q0[1] * s, q0[2]), c = new Vector3(ax[0], 0, ax[1]), A = A0.clone().applyMatrix4(M), L = A0.distanceTo(B0); let t = this.out[b] || 0; const at = (u) => B0.clone().applyMatrix4(about(c, Y, u)), f = (u) => at(u).distanceTo(A) - L;
    for (let i = 0; i < 12; i++) { const v = f(t); if (Math.abs(v) < 1e-4) break; t -= v / ((f(t + 1e-4) - v) / 1e-4 || 1); if (Math.abs(t) > 1) t = 0; } this.out[b] = t; G[b] = about(c, Y, t); G[k + '.lnk'] = move(A0, B0.clone().sub(A0), A, at(t).sub(A));
  }
  strut(G, k, c, M) {
    const sc = c.SC.clone().applyMatrix4(M), d = c.TOP.clone().sub(sc), L1 = d.length(), L0 = c.TOP.distanceTo(c.SC); G[k + '.st'] = move(c.TOP, c.ax, c.TOP, d); const sp = this.springs[k[0]]; c.comp = L0 - L1; if (!sp) { G[k + '.sp'] = G[k + '.st']; return; }
    G[k + '.sp'] = G[k + '.st'].clone().multiply(stretch(c.SC.clone().addScaledVector(c.ax, sp.z0 + sp.H), c.ax, Math.max(.2, (sp.H - c.comp) / sp.H))); c.springLen = sp.H - c.comp;
  }
  angles(c, M) { const n = new Vector3(0, c.s, 0).transformDirection(M), w = c.wc.clone().applyMatrix4(M); const st = Math.atan2(-n.x * c.s, n.y * c.s) / D2R; return { camber: -Math.asin(n.z) / D2R, steer: st, toe: -st * c.s, track: (w.y - c.wc.y) * c.s, z: w.z, comp: c.comp, spring: c.springLen }; }
}
