// studio light: when nothing moves, 96 shadowed lamps are averaged -> soft shadows, occlusion, smooth edges.
// The bright picture is kept underneath and fades over during the first 24 to 40, so half-finished shadows are never seen. The rest only makes it smoother.
import * as T from './lib/three.module.js';
import { LIGHT, setLight, sky } from './materials.js';
const quad = (frag, uniforms, tone) => { const m = new T.ShaderMaterial({ vertexShader: 'varying vec2 u; void main(){ u = uv; gl_Position = vec4(position.xy,0.,1.); }', fragmentShader: frag, uniforms, depthTest: false, depthWrite: false, toneMapped: tone, blending: T.NoBlending }); const s = new T.Scene(); s.add(new T.Mesh(new T.PlaneGeometry(2, 2), m)); s.children[0].frustumCulled = false; return { s, m }; };
// N lamps around the car, placed so that each one carries the same share of the light (more of them where the sky is bright) -> even shadows with few lamps
function lamps(N) {
  const nz = 64, np = 128, W = [], Z = []; let sum = 0; for (let i = 0; i < nz; i++) { const z = 2 * (i + .5) / nz - 1, q = Math.sqrt(1 - z * z), row = []; let s = 0; for (let j = 0; j < np; j++) { const a = (j + .5) / np * 2 * Math.PI; row.push(s += sky(new T.Vector3(q * Math.cos(a), q * Math.sin(a), z))); } W.push(row); Z.push(sum += s); }
  const at = (A, u) => { const x = u * A[A.length - 1], i = Math.max(0, A.findIndex(y => y >= x)), lo = i ? A[i - 1] : 0; return i + (x - lo) / (A[i] - lo); }; const L = []; for (let i = 0; i < N; i++) { const r = at(Z, (i + .5) / N), a = at(W[Math.min(nz - 1, Math.floor(r))], (i * .6180339887) % 1) / np * 2 * Math.PI, z = 2 * r / nz - 1, q = Math.sqrt(Math.max(0, 1 - z * z)); L.push(new T.Vector3(q * Math.cos(a), q * Math.sin(a), z)); }
  const gcd = (a, b) => b ? gcd(b, a % b) : a, o = []; let step = Math.round(N * .618); while (gcd(step, N) > 1) step++; for (let i = 0, k = 0; i < N; i++) { o.push(L[k]); k = (k + step) % N; } return { dirs: o, power: 4 * Math.PI * sum / nz / np, up: N / L.reduce((a, d) => a + Math.max(0, d.z), 0) };
}
// every part in its own flat colour: tells which parts can be seen from here
const ID = new T.ShaderMaterial({ uniforms: { id: { value: new T.Vector3() } }, side: T.DoubleSide, blending: T.NoBlending, toneMapped: false, vertexShader: 'void main(){ vec4 p = vec4(position, 1.);\n#ifdef USE_INSTANCING\n p = instanceMatrix*p;\n#endif\n gl_Position = projectionMatrix*modelViewMatrix*p; }', fragmentShader: 'uniform vec3 id; void main(){ gl_FragColor = vec4(id, 1.); }' });
function tag(r, s, c, g, m) { if (m !== ID) return; const i = this.userData.tag; ID.uniforms.id.value.set((i & 255) / 255, (i >> 8 & 255) / 255, (i >> 16) / 255); ID.uniformsNeedUpdate = true; }
export class Still {
  constructor(r, scene, key, dome, floor) {
    Object.assign(this, { r, scene, key, dome, floor }); this.cam = new T.OrthographicCamera(-1, 1, 1, -1, 0, 1); this.n = 0; this.ready = 40; this.lamps(96);
    this.mix = quad('varying vec2 u; uniform sampler2D a, b; uniform float k; void main(){ gl_FragColor = mix(texture2D(a,u), texture2D(b,u), k); }', { a: { value: null }, b: { value: null }, k: { value: 1 } }, false);
    this.show = quad('varying vec2 u; uniform sampler2D a, l; uniform float w; void main(){ vec4 c = texture2D(a,u); gl_FragColor = vec4(c.rgb/max(c.a,1e-4), 1.);\n#include <tonemapping_fragment>\n#include <colorspace_fragment>\n gl_FragColor = mix(texture2D(l,u), vec4(gl_FragColor.rgb*c.a, c.a), w); }', { a: { value: null }, l: { value: null }, w: { value: 1 } }, true); this.show.m.defines = { TOE: LIGHT.still.toe.toFixed(3) };
  }
  size(w, h) { if (this.w === w && this.h === h) return; this.w = w; this.h = h; const f = () => new T.WebGLRenderTarget(w, h, { type: T.HalfFloatType, depthBuffer: false }); [this.A, this.B, this.C].forEach(t => t && t.dispose()); this.A = f(); this.B = f(); this.C = new T.WebGLRenderTarget(w, h, { type: T.HalfFloatType, depthBuffer: true }); this.n = 0; }
  lamps(n) { this.max = n; Object.assign(this, lamps(n)); this.n = 0; }
  reset() { this.n = 0; this.ready = this.max > 60 ? 40 : 24; }
  grab() { const { r } = this, z = r.getDrawingBufferSize(new T.Vector2()); if (!this.L || this.L.image.width !== z.x || this.L.image.height !== z.y) { this.L && this.L.dispose(); this.L = new T.FramebufferTexture(z.x, z.y); } r.copyFramebufferToTexture(this.L); } // call right after the bright picture was drawn
  unseen(L, camera) { // the meshes of L that do not cover a single pixel from here
    const { r } = this, z = r.getDrawingBufferSize(new T.Vector2()); if (!this.I || this.I.width !== z.x || this.I.height !== z.y) { this.I && this.I.dispose(); this.I = new T.WebGLRenderTarget(z.x, z.y, { minFilter: T.NearestFilter, magFilter: T.NearestFilter }); }
    const s = this.ids || (this.ids = new T.Scene()), S = L.filter(m => m.visible && !m.material.transparent); s.overrideMaterial = ID; s.matrixWorldAutoUpdate = false; s.children = S; S.forEach((m, i) => { m.userData.tag = i + 1; m.onBeforeRender = tag; }); r.setRenderTarget(this.I); r.setClearColor(0, 0); r.clear(); r.render(s, camera); s.children = [];
    const px = new Uint32Array(z.x * z.y), hit = new Uint8Array(S.length + 1); r.readRenderTargetPixels(this.I, 0, 0, z.x, z.y, new Uint8Array(px.buffer)); r.setRenderTarget(null); for (const v of px) hit[v & 0xffffff] = 1; return S.filter((m, i) => !hit[i + 1]);
  }
  step(camera, c, rad, shift) { // one more sample; returns false when finished
    if (this.n >= this.max) return false; const { r } = this, i = this.n, d = this.dirs[i], sz = r.getDrawingBufferSize(new T.Vector2()); this.size(sz.x, sz.y); const h = (b, i) => { let f = 1, x = 0; i++; while (i > 0) { f /= b; x += f * (i % b); i = Math.floor(i / b); } return x; };
    const now = performance.now(); if (!i) this.t0 = now; else if (i === 5) this.ready = Math.round(Math.min(this.max > 60 ? 40 : 24, Math.max(this.max > 60 ? 24 : 14, 1600 / ((now - this.t0) / 5)))); /* on a slow computer the fade ends earlier */
    const px = r.domElement.clientWidth / sz.x; shift((h(2, i) - .5) * px, (h(3, i) - .5) * px); const D = this.dome; D.visible = true; D.intensity = this.power * LIGHT.still.dome; D.position.copy(c).addScaledVector(d, rad * 2.2); D.target.position.copy(c); D.target.updateMatrixWorld();
    const kv = this.key.visible, fo = this.floor.opacity; this.key.visible = false; this.floor.opacity = fo * LIGHT.still.floor * Math.max(0, d.z) * this.up; /* a low lamp hardly lights the floor */ setLight(LIGHT.still); D.shadow.needsUpdate = true; D.shadow.autoUpdate = true; r.setRenderTarget(this.C); r.setClearColor(0, 0); r.clear(); r.render(this.scene, camera);
    this.mix.m.uniforms.a.value = this.A.texture; this.mix.m.uniforms.b.value = this.C.texture; this.mix.m.uniforms.k.value = 1 / (i + 1); r.setRenderTarget(this.B); r.render(this.mix.s, this.cam);[this.A, this.B] = [this.B, this.A]; r.setRenderTarget(null); this.n++;
    D.visible = false; this.key.visible = kv; this.floor.opacity = fo; setLight(LIGHT.live); shift(); return true;
  }
  present() { const q = this.show.m.uniforms, x = Math.min(1, Math.max(0, (this.n - 4) / (this.ready - 4))); q.a.value = this.A.texture; q.l.value = this.L; q.w.value = x * x * (3 - 2 * x); this.r.setClearColor(0, 0); this.r.clear(); this.r.render(this.show.s, this.cam); }
}
