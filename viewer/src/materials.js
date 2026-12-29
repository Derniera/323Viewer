// Physically based materials with procedural surface detail (cast grain, machining, rust, real thread pitch)
import * as T from './lib/three.module.js';
//            colour     metal rough grain mottle scale(1/mm)
const B = {
  alu_cast: ['#c0c2c4', .9, .56, .5, .16, .035], alu_cover: ['#a5a7a9', .85, .5, .35, .14, .03], alu_mach: ['#c3c5c8', 1, .3, .08, .05, .05], alu_fin: ['#b7babd', .9, .42, 0, .1, .02], alu_piston: ['#b9b6b0', 1, .4, .1, .22, .03], alu_bearing: ['#a9a8a4', 1, .3, .05, .08, .05],
  iron_paint: ['#2b2d2f', .15, .47, .6, .12, .04], iron_cast: ['#4b4845', .55, .68, .7, .3, .04], iron_raw: ['#5a524b', .6, .7, .7, .4, .04], iron_mach: ['#94928f', .95, .34, .1, .1, .04], iron_disc: ['#a19f9b', 1, .28, .1, .1, .05], iron_exh: ['#54433a', .35, .82, .8, .6, .03],
  steel: ['#9fa2a6', 1, .36, .1, .1, .04], steel_dark: ['#707377', .95, .42, .12, .12, .04], steel_black: ['#333539', .7, .45, .1, .1, .05], steel_chrome: ['#d3d5d8', 1, .1, 0, .02, .02], steel_polished: ['#c2c4c7', 1, .17, .02, .04, .03], steel_forged: ['#7c756e', .8, .55, .45, .3, .04], steel_gear: ['#96989b', 1, .3, .06, .1, .05], steel_spring: ['#8c8d8e', 1, .34, .05, .1, .05], steel_valve: ['#a6a49f', 1, .3, .05, .12, .05], steel_exv: ['#8f8477', 1, .4, .1, .3, .05], steel_zinc: ['#b2b5b9', .92, .4, .1, .12, .04], steel_exh: ['#8b857c', .85, .5, .15, .34, .02], steel_alum: ['#b5b5b2', .85, .5, .22, .22, .025],
  zinc: ['#b0975a', .88, .4, .08, .2, .06], rust: ['#6d4632', .25, .86, .7, .6, .06], copper: ['#b26a42', 1, .32, .05, .15, .04], brass: ['#b99a55', 1, .32, .08, .15, .04], lead: ['#7f8184', .7, .6, .2, .2, .05],
  rubber: ['#29292a', 0, .78, .25, .12, .06], rubber_tyre: ['#242526', 0, .88, .4, .14, .05], rubber_brown: ['#4a2c1f', 0, .62, .1, .1, .06], rubber_green: ['#1d5a4a', 0, .6, .1, .1, .06], rubber_grey: ['#5c5e60', 0, .75, .1, .1, .06], rubber_blue: ['#1f3a68', 0, .5, .05, .08, .06], rubber_red: ['#8d2119', 0, .55, .05, .08, .06], belt: ['#2a2b2d', 0, .8, .4, .1, .1],
  plastic_black: ['#2c2d30', 0, .5, .22, .08, .08], plastic_grey: ['#333538', 0, .5, .2, .08, .08], plastic_white: ['#d9d8d2', 0, .45, .05, .05, .05], plastic_clear: ['#dcd6c2', 0, .32, 0, .04, .03], plastic_brown: ['#3a2519', 0, .4, .05, .06, .05], plastic_green: ['#2f6b4d', 0, .45, .05, .05, .05], plastic_blue: ['#24508c', 0, .45, .05, .05, .05], plastic_yellow: ['#d8a61a', 0, .45, .05, .05, .05],
  paint_black: ['#2f3134', .1, .36, .1, .06, .04], paint_body: ['#7d8a92', .25, .36, .04, .03, .02], paint_silver: ['#b4b8bc', .55, .36, .05, .04, .03], paint_blue: ['#1d3f7a', .2, .3, .03, .04, .04], paint_spring: ['#34373c', .1, .34, .05, .06, .05],
  gasket: ['#4b4740', 0, .85, .2, .2, .06], gasket_steel: ['#7f8285', .85, .42, .06, .15, .05], ceramic: ['#ece9e2', 0, .18, 0, .02, .02], ceramic_cat: ['#b9ab93', 0, .9, .2, .15, .05], pad_lining: ['#4d453f', .15, .9, .9, .5, .12], clutch_lining: ['#8a6a4b', .05, .85, .6, .4, .1], paper: ['#d9c99d', 0, .9, .1, .1, .05], foam_yellow: ['#b98f33', 0, .9, .4, .15, .1],
  thread_z: ['#ad9a66', .9, .4, 0, .15, .05], thread_s: ['#8f9195', 1, .38, 0, .1, .05], thread_k: ['#35373a', .7, .45, 0, .1, .05], thread_r: ['#6d4a36', .4, .8, .3, .5, .06]
};
export const U = { uCapOn: { value: 0 }, uAO: { value: 1 }, uDif: { value: 1 }, uSpe: { value: 1 }, uDet: { value: null } };

export function detailTexture() { // tileable value noise: R fine height, G medium, B large mottling
  const n = 256, d = new Uint8Array(n * n * 4), rnd = (s) => { const x = Math.sin(s * 127.1) * 43758.5453; return x - Math.floor(x); };
  const noise = (per, seed) => { const g = new Float32Array(per * per).map((_, i) => rnd(i + seed * 971)); return (x, y) => { x *= per / n; y *= per / n; const i = Math.floor(x), j = Math.floor(y), f = x - i, h = y - j, u = f * f * (3 - 2 * f), v = h * h * (3 - 2 * h), a = (p, q) => g[((q % per) + per) % per * per + ((p % per) + per) % per]; return (a(i, j) * (1 - u) + a(i + 1, j) * u) * (1 - v) + (a(i, j + 1) * (1 - u) + a(i + 1, j + 1) * u) * v; }; };
  const a = noise(64, 1), b = noise(128, 2), c = noise(16, 3), e = noise(32, 4), f = noise(4, 5), g = noise(9, 6), h = noise(20, 7);
  for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) { const k = (y * n + x) * 4; d[k] = 255 * (a(x, y) * .55 + b(x, y) * .45); d[k + 1] = 255 * (c(x, y) * .6 + e(x, y) * .4); d[k + 2] = 255 * (f(x, y) * .5 + g(x, y) * .3 + h(x, y) * .2); d[k + 3] = 255; }
  const t = new T.DataTexture(d, n, n); t.wrapS = t.wrapT = T.RepeatWrapping; t.magFilter = T.LinearFilter; t.minFilter = T.LinearMipmapLinearFilter; t.generateMipmaps = true; t.anisotropy = 2; t.needsUpdate = true; return t;
}

function patch(m, grain, mottle, scale, pitch) {
  m.userData.p = { value: new T.Vector4(scale, grain, mottle, pitch) };
  m.onBeforeCompile = (s) => {
    Object.assign(s.uniforms, U, { uP: m.userData.p });
    s.vertexShader = s.vertexShader.replace('#include <common>', '#include <common>\nattribute float ao; varying vec3 vOP; varying vec3 vON; varying float vAO;').replace('#include <begin_vertex>', '#include <begin_vertex>\nvOP = position; vON = normal; vAO = ao;');
    s.fragmentShader = s.fragmentShader.replace('#include <common>', `#include <common>
      varying vec3 vOP; varying vec3 vON; varying float vAO; uniform vec4 uP; uniform float uCapOn, uAO, uDif, uSpe; uniform sampler2D uDet;
      vec3 tri(float k){ vec3 w = pow(abs(vON), vec3(3.)); w /= w.x+w.y+w.z+1e-4; vec3 p = vOP*k; return texture2D(uDet,p.yz).rgb*w.x + texture2D(uDet,p.zx).rgb*w.y + texture2D(uDet,p.xy).rgb*w.z; }
      vec3 bumpN(vec3 P, vec3 N, float h, float fd){ vec3 sx=dFdx(P), sy=dFdy(P); vec3 r1=cross(sy,N), r2=cross(N,sx); float det=dot(sx,r1)*fd; vec3 g=sign(det)*(dFdx(h)*r1+dFdy(h)*r2); return normalize(abs(det)*N-g); }`)
      .replace('#include <color_fragment>', `#include <color_fragment>
      vec3 dtl = tri(uP.x); float mot = (dtl.b-.5)*1.6 + (dtl.g-.5)*.5; diffuseColor.rgb *= 1. + mot*uP.z*1.5;`)
      .replace('#include <roughnessmap_fragment>', `#include <roughnessmap_fragment>
      roughnessFactor = clamp(roughnessFactor + mot*uP.z*.7, .05, 1.);`)
      .replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>
      { float px = length(fwidth(vOP)); float fade = clamp(1.6 - px*uP.x*26., 0., 1.); float H = (dtl.r*.55 + dtl.g*.45)*uP.y*.9*fade;
        if(uP.w > 0.){ float ph = vOP.z/uP.w + atan(vOP.y,vOP.x)/6.2831853; float t = abs(fract(ph)-.5)*2.; float f2 = clamp(1.5 - px/uP.w*3., 0., 1.); H += t*uP.w*.55*f2; diffuseColor.rgb *= mix(.78, .55+.45*t, f2); }
        normal = bumpN(-vViewPosition, normal, H, faceDirection); }`)
      .replace('#include <aomap_fragment>', `#include <aomap_fragment>
      { float a = mix(1., vAO, uAO); reflectedLight.indirectDiffuse *= a*uDif; reflectedLight.indirectSpecular *= mix(1., a, .75)*mix(1., uSpe, smoothstep(.18,.42,material.roughness)); }`)
      .replace('#include <opaque_fragment>', `if(uCapOn > .5 && !gl_FrontFacing){ vec2 q = gl_FragCoord.xy; float st = step(.5, fract((q.x+q.y)/9.)); vec3 cc = mix(diffuse, vec3(.62,.2,.12), .55); outgoingLight = cc*(.55+.18*st)+.05; diffuseColor.a = 1.; }
      #include <opaque_fragment>`);
  };
  m.customProgramCacheKey = () => 'mz1'; return m;
}
export function makeMaterial(name) {
  const [n, p] = name.split(':'), b = B[n] || ['#888', .5, .5, .1, .1, .04]; const m = new T.MeshStandardMaterial({ color: b[0], metalness: b[1], roughness: b[2] }); m.name = name;
  if (n === 'plastic_clear') { m.transparent = true; m.opacity = .72; }
  m.shadowSide = T.DoubleSide; return patch(m, b[3], b[4], b[5], p ? parseFloat(p) : 0);
}
export function cloneMaterial(m) { const c = m.clone(); c.shadowSide = T.DoubleSide; const q = m.userData.p.value; patch(c, q.y, q.z, q.x, q.w); return c; }
export const ghostMaterial = (col = '#6f8797', k = 1) => new T.ShaderMaterial({
  transparent: true, depthWrite: false, side: T.FrontSide, uniforms: { c: { value: new T.Color(col) }, k: { value: k } },
  vertexShader: 'varying vec3 n; varying vec3 v; void main(){ vec4 p = vec4(position,1.); vec3 q = normal;\n#ifdef USE_INSTANCING\n p = instanceMatrix*p; q = mat3(instanceMatrix)*q;\n#endif\n p = modelViewMatrix*p; n = normalMatrix*q; v = -p.xyz; gl_Position = projectionMatrix*p; }',
  fragmentShader: 'varying vec3 n; varying vec3 v; uniform vec3 c; uniform float k; void main(){ float f = 1.-abs(dot(normalize(n),normalize(v))); float a = (.035+.42*f*f*f)*k; gl_FragColor = vec4(c*a, a); }', premultipliedAlpha: true, blending: T.CustomBlending, blendSrc: T.OneFactor, blendDst: T.OneMinusSrcAlphaFactor
});
// ---- studio light: one radiance function used for reflections and for the accumulated dome light
export const SKY = `float sky(vec3 d){ float u = d.z; float L = mix(.34, .95, smoothstep(-.15,.9,u)); L = mix(L, .30, smoothstep(.02,-.25,u)); vec3 a = normalize(vec3(.55,.35,.75)), b = normalize(vec3(-.6,.55,.45)); L += 2.1*smoothstep(.86,.95,dot(d,a)) + 1.0*smoothstep(.9,.97,dot(d,b)); L += .8*smoothstep(.985,1.,u); return L; }`;
export function sky(d) { const ss = (a, b, x) => { x = Math.min(1, Math.max(0, (x - a) / (b - a))); return x * x * (3 - 2 * x); }, mix = (a, b, t) => a + (b - a) * t; let L = mix(.34, .95, ss(-.15, .9, d.z)); L = mix(L, .30, ss(.02, -.25, d.z)); const n = (x, y, z) => { const l = Math.hypot(x, y, z); return (d.x * x + d.y * y + d.z * z) / l; }; return L + 2.1 * ss(.86, .95, n(.55, .35, .75)) + ss(.9, .97, n(-.6, .55, .45)) + .8 * ss(.985, 1, d.z); }
export function studioEnv(renderer) {
  const s = new T.Scene(), m = new T.Mesh(new T.SphereGeometry(10, 64, 32), new T.ShaderMaterial({ side: T.BackSide, vertexShader: 'varying vec3 d; void main(){ d = position; gl_Position = projectionMatrix*modelViewMatrix*vec4(position,1.); }', fragmentShader: `varying vec3 d; ${SKY} void main(){ gl_FragColor = vec4(vec3(sky(normalize(d))),1.); }` })); s.add(m);
  const g = new T.PMREMGenerator(renderer), t = g.fromScene(s, 0, .1, 100).texture; g.dispose(); return t;
}
