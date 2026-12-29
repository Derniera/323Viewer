// progressive image: when nothing moves, many shadowed dome lights are averaged -> soft shadows, occlusion, smooth edges
import * as T from './lib/three.module.js';
import { U, sky } from './materials.js';
const quad = (frag, uniforms, tone) => { const m = new T.ShaderMaterial({ vertexShader: 'varying vec2 u; void main(){ u = uv; gl_Position = vec4(position.xy,0.,1.); }', fragmentShader: frag, uniforms, depthTest: false, depthWrite: false, toneMapped: tone, blending: T.NoBlending }); const s = new T.Scene(); s.add(new T.Mesh(new T.PlaneGeometry(2, 2), m)); s.children[0].frustumCulled = false; return { s, m }; };
export class Still {
  constructor(r, scene, key, dome) {
    Object.assign(this, { r, scene, key, dome }); this.cam = new T.OrthographicCamera(-1, 1, 1, -1, 0, 1); this.n = 0; this.max = 72;
    this.mix = quad('varying vec2 u; uniform sampler2D a, b; uniform float k; void main(){ gl_FragColor = mix(texture2D(a,u), texture2D(b,u), k); }', { a: { value: null }, b: { value: null }, k: { value: 1 } }, false);
    this.show = quad('varying vec2 u; uniform sampler2D a; void main(){ vec4 c = texture2D(a,u); gl_FragColor = vec4(c.rgb/max(c.a,1e-4), 1.);\n#include <tonemapping_fragment>\n#include <colorspace_fragment>\n gl_FragColor = vec4(gl_FragColor.rgb*c.a, c.a); }', { a: { value: null } }, true); this.dirs = [];
    const N = this.max, ga = Math.PI * (3 - Math.sqrt(5)); for (let i = 0; i < N; i++) { const z = 1 - 2 * (i + .5) / N, q = Math.sqrt(1 - z * z); this.dirs.push(new T.Vector3(q * Math.cos(i * ga), q * Math.sin(i * ga), z)); } const o = []; for (let i = 0, k = 0; i < N; i++) { o.push(this.dirs[k]); k = (k + 29) % N; } this.dirs = o;
  }
  size(w, h) { if (this.w === w && this.h === h) return; this.w = w; this.h = h; const f = () => new T.WebGLRenderTarget(w, h, { type: T.HalfFloatType, depthBuffer: false }); [this.A, this.B, this.C].forEach(t => t && t.dispose()); this.A = f(); this.B = f(); this.C = new T.WebGLRenderTarget(w, h, { type: T.HalfFloatType, depthBuffer: true }); this.n = 0; }
  reset() { this.n = 0; }
  step(camera, c, rad) { // one more sample; returns false when finished
    if (this.n >= this.max) return false; const { r } = this, i = this.n, d = this.dirs[i], sz = r.getDrawingBufferSize(new T.Vector2()); this.size(sz.x, sz.y); const h = (b, i) => { let f = 1, x = 0; i++; while (i > 0) { f /= b; x += f * (i % b); i = Math.floor(i / b); } return x; };
    camera.setViewOffset(sz.x, sz.y, h(2, i) - .5, h(3, i) - .5, sz.x, sz.y); const D = this.dome; D.visible = true; D.intensity = 4 * Math.PI * sky(d); D.position.copy(c).addScaledVector(d, rad * 2.2); D.target.position.copy(c); D.target.updateMatrixWorld();
    const kv = this.key.visible; this.key.visible = false; U.uDif.value = 0; U.uSpe.value = 0; U.uAO.value = 0; const sh = r.shadowMap; D.shadow.needsUpdate = true; D.shadow.autoUpdate = true; r.setRenderTarget(this.C); r.setClearColor(0, 0); r.clear(); r.render(this.scene, camera);
    this.mix.m.uniforms.a.value = this.A.texture; this.mix.m.uniforms.b.value = this.C.texture; this.mix.m.uniforms.k.value = 1 / (i + 1); r.setRenderTarget(this.B); r.render(this.mix.s, this.cam);[this.A, this.B] = [this.B, this.A]; r.setRenderTarget(null); this.n++;
    D.visible = false; this.key.visible = kv; U.uDif.value = 1; U.uSpe.value = 1; U.uAO.value = 1; camera.clearViewOffset(); return true;
  }
  present() { this.show.m.uniforms.a.value = this.A.texture; this.r.setClearColor(0, 0); this.r.clear(); this.r.render(this.show.s, this.cam); }
}
