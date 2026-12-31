// Physically based materials with procedural surface detail (cast grain, machining, rust, real thread pitch)
import * as T from './lib/three.module.js';
//            colour     metal rough grain mottle scale(1/mm)
const B = {
  alu_cast: ['#c0c2c4', .9, .56, .5, .16, .035], alu_cover: ['#a5a7a9', .85, .5, .35, .14, .03], alu_mach: ['#c3c5c8', 1, .3, .08, .05, .05], alu_fin: ['#b7babd', .9, .42, 0, .1, .02], alu_piston: ['#b9b6b0', 1, .4, .1, .22, .03], alu_bearing: ['#a9a8a4', 1, .3, .05, .08, .05],
  iron_paint: ['#2b2d2f', .15, .47, .6, .12, .04], iron_cast: ['#4b4845', .55, .68, .7, .3, .04], iron_raw: ['#5a524b', .6, .7, .7, .4, .04], iron_mach: ['#94928f', .95, .34, .1, .1, .04], iron_disc: ['#a19f9b', 1, .28, .1, .05, .017], iron_exh: ['#54433a', .35, .82, .8, .6, .03],
  steel: ['#9fa2a6', 1, .36, .1, .1, .04], steel_dark: ['#707377', .95, .42, .12, .12, .04], steel_black: ['#333539', .7, .45, .1, .1, .05], steel_chrome: ['#d3d5d8', 1, .1, 0, .02, .02], steel_polished: ['#c2c4c7', 1, .17, .02, .04, .03], steel_forged: ['#7c756e', .8, .55, .45, .3, .04], steel_gear: ['#96989b', 1, .3, .06, .1, .05], steel_spring: ['#8c8d8e', 1, .34, .05, .1, .05], steel_valve: ['#a6a49f', 1, .3, .05, .12, .05], steel_exv: ['#8f8477', 1, .4, .1, .3, .05], steel_zinc: ['#b2b5b9', .92, .4, .1, .12, .04], steel_exh: ['#8b857c', .85, .5, .15, .34, .02], steel_alum: ['#b5b5b2', .85, .5, .22, .22, .025],
  zinc: ['#b0975a', .88, .4, .08, .2, .06], rust: ['#6d4632', .25, .86, .7, .6, .06], copper: ['#b26a42', 1, .32, .05, .15, .04], brass: ['#b99a55', 1, .32, .08, .15, .04], lead: ['#7f8184', .7, .6, .2, .2, .05],
  rubber: ['#29292a', 0, .78, .25, .12, .06], rubber_tyre: ['#242526', 0, .88, .4, .14, .05], rubber_brown: ['#4a2c1f', 0, .62, .1, .1, .06], rubber_green: ['#1d5a4a', 0, .6, .1, .1, .06], rubber_grey: ['#5c5e60', 0, .75, .1, .1, .06], rubber_blue: ['#1f3a68', 0, .5, .05, .08, .06], rubber_red: ['#8d2119', 0, .55, .05, .08, .06], belt: ['#2a2b2d', 0, .8, .4, .1, .1],
  plastic_black: ['#2c2d30', 0, .5, .22, .08, .08], plastic_grey: ['#333538', 0, .5, .2, .08, .08], plastic_fog: ['#7f8486', 0, .46, .06, .06, .05], plastic_maroon: ['#6a1d22', 0, .42, .06, .05, .05], plastic_natural: ['#bdbab0', 0, .5, .06, .08, .06], plastic_white: ['#d9d8d2', 0, .45, .05, .05, .05], plastic_clear: ['#dcd6c2', 0, .32, 0, .04, .03], plastic_brown: ['#3a2519', 0, .4, .05, .06, .05], plastic_green: ['#2f6b4d', 0, .45, .05, .05, .05], plastic_blue: ['#24508c', 0, .45, .05, .05, .05], plastic_yellow: ['#dcc41e', 0, .45, .05, .05, .05], plastic_cream: ['#d9cfa4', 0, .48, .06, .05, .05], plastic_amber: ['#b8862f', 0, .4, .05, .05, .05], cable_blue: ['#2451cc', 0, .42, .08, .04, .04], paint_olive: ['#65634a', .1, .46, .12, .08, .05],
  paint_black: ['#2f3134', .1, .36, .1, .06, .04], paint_body: ['#7d8a92', .25, .36, .04, .03, .02], paint_silver: ['#b4b8bc', .55, .36, .05, .04, .03], paint_blue: ['#1d3f7a', .2, .3, .03, .04, .04], paint_spring: ['#34373c', .1, .34, .05, .06, .05],
  gasket: ['#4b4740', 0, .85, .2, .2, .06], gasket_steel: ['#7f8285', .85, .42, .06, .15, .05], ceramic: ['#ece9e2', 0, .18, 0, .02, .02], ceramic_cat: ['#b9ab93', 0, .9, .2, .15, .05], pad_lining: ['#4d453f', .15, .9, .9, .5, .12], clutch_lining: ['#8a6a4b', .05, .85, .6, .4, .1], paper: ['#d9c99d', 0, .9, .1, .1, .05], foam_yellow: ['#b98f33', 0, .9, .4, .15, .1],
  paint_under: ['#3a3d41', .05, .7, .35, .12, .05], paint_grey: ['#5f6265', .15, .5, .2, .08, .04], foam: ['#3b3c3e', 0, .95, .35, .1, .1], body_paint: ['#a29e95', .5, .4, 0, .012, .4], glass_tint: ['#16201e', 0, .04, 0, 0, .02], glass_clear: ['#dfe6e6', 0, .04, 0, 0, .02], lens_clear: ['#e6eaec', 0, .06, 0, 0, .02], lens_flute: ['#e2e7ea', 0, .08, 0, 0, .02], lens_orange: ['#cb6004', 0, .12, 0, .02, .05], lens_red: ['#960b0f', 0, .1, 0, .02, .05], lens_smoke: ['#4a0b0e', 0, .1, 0, .02, .05], mirror: ['#dde3e6', 1, .03, 0, 0, .02], plate_white: ['#efefe9', 0, .38, 0, .01, .05],
  thread_z: ['#ad9a66', .9, .4, 0, .15, .05], thread_s: ['#8f9195', 1, .38, 0, .1, .05], thread_k: ['#35373a', .7, .45, 0, .1, .05], thread_r: ['#6d4a36', .4, .8, .3, .5, .06]
};
export const U = { uCapOn: { value: 0 }, uAO: { value: 1 }, uDif: { value: 1 }, uSpe: { value: 1 }, uLamp: { value: 0 }, uLin: { value: 0 }, uDet: { value: null } };
// The two lights.  key: lamp from above, sha: how dark its shadow is, dome: shadowed light from all sides (96 lamps, one after the other),
// dif: light from all sides without shadows, ao: how much corners darken it, lamp: soft light that sits at the camera and reaches everything you can see, spe: 0 = the dome makes the highlights, toe: how much the darkest tones are pressed towards black, floor: floor shadow compared with the bright light, lin: see-through parts are mixed before (1) or after (0) the picture curve
export const LIGHT = { live: { key: 1.6, sha: .8, dif: .95, ao: .6, lamp: .35, spe: 1, toe: .15, lin: 0 }, still: { dome: 1.05, dif: .25, ao: .6, lamp: .23, spe: 0, toe: .2, floor: 1.7, lin: 1 } };
export function setLight(q) { U.uDif.value = q.dif; U.uAO.value = q.ao; U.uLamp.value = q.lamp; U.uSpe.value = q.spe; U.uLin.value = q.lin; }

export function detailTexture() { // tileable value noise: R fine height, G medium, B large mottling
  const n = 256, d = new Uint8Array(n * n * 4), rnd = (s) => { const x = Math.sin(s * 127.1) * 43758.5453; return x - Math.floor(x); };
  const noise = (per, seed) => { const g = new Float32Array(per * per).map((_, i) => rnd(i + seed * 971)); return (x, y) => { x *= per / n; y *= per / n; const i = Math.floor(x), j = Math.floor(y), f = x - i, h = y - j, u = f * f * (3 - 2 * f), v = h * h * (3 - 2 * h), a = (p, q) => g[((q % per) + per) % per * per + ((p % per) + per) % per]; return (a(i, j) * (1 - u) + a(i + 1, j) * u) * (1 - v) + (a(i, j + 1) * (1 - u) + a(i + 1, j + 1) * u) * v; }; };
  const a = noise(64, 1), b = noise(128, 2), c = noise(16, 3), e = noise(32, 4), f = noise(4, 5), g = noise(9, 6), h = noise(20, 7);
  for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) { const k = (y * n + x) * 4; d[k] = 255 * (a(x, y) * .55 + b(x, y) * .45); d[k + 1] = 255 * (c(x, y) * .6 + e(x, y) * .4); d[k + 2] = 255 * (f(x, y) * .5 + g(x, y) * .3 + h(x, y) * .2); d[k + 3] = 255; }
  const t = new T.DataTexture(d, n, n); t.wrapS = t.wrapT = T.RepeatWrapping; t.magFilter = T.LinearFilter; t.minFilter = T.LinearMipmapLinearFilter; t.generateMipmaps = true; t.anisotropy = 2; t.needsUpdate = true; return t;
}

export const ENV = { room: null };
export const GLASS = { plastic_clear: .72, glass_tint: .6, glass_clear: .12, lens_clear: .2, lens_flute: .3, lens_orange: .9, lens_red: .84, lens_smoke: .92 }; // how much light the material itself blocks
{ // picture curve: the Khronos "neutral" one, but dark parts stay readable while paint keeps its colour (TOE 1 would be the original, which shows everything below 2 % as black)
  const c = T.ShaderChunk, k = 'tonemapping_pars_fragment', a = 'vec3 CustomToneMapping( vec3 color ) { return color; }'; if (c[k].includes(a)) c[k] = c[k].replace(a, `
#ifndef TOE
#define TOE ${LIGHT.live.toe.toFixed(3)}
#endif
vec3 CustomToneMapping( vec3 color ) { color *= toneMappingExposure; float x = min(color.r, min(color.g, color.b)); float p = max(color.r, max(color.g, color.b)), o = mix(TOE, 1., smoothstep(.03, .3, p))*(x < .08 ? x - 6.25*x*x : .04); color -= o; p -= o; if (p < .76) return color; float q = 1. - .0576/(p - .52); return mix(color*q/p, vec3(q), 1. - 1./(.15*(p - q) + 1.)); }`);
}
{ // soft shadow edge with 5 samples instead of 17: much faster on built-in graphics, same look at this map size
  const c = T.ShaderChunk, k = 'shadowmap_pars_fragment', a = c[k].indexOf('#if defined( SHADOWMAP_TYPE_PCF )'), b = c[k].indexOf('#elif defined( SHADOWMAP_TYPE_PCF_SOFT )'); if (a > 0 && b > a) c[k] = c[k].slice(0, a) + `#if defined( SHADOWMAP_TYPE_PCF )
			vec2 ts = shadowRadius / shadowMapSize; vec2 q = shadowCoord.xy; float zc = shadowCoord.z;
			shadow = ( texture2DCompare( shadowMap, q, zc ) * 2. + texture2DCompare( shadowMap, q + vec2( ts.x, ts.y*.4 ), zc ) + texture2DCompare( shadowMap, q + vec2( -ts.x, -ts.y*.4 ), zc ) + texture2DCompare( shadowMap, q + vec2( -ts.x*.4, ts.y ), zc ) + texture2DCompare( shadowMap, q + vec2( ts.x*.4, -ts.y ), zc ) ) / 6.;
		` + c[k].slice(b);
}
function patch(m, grain, mottle, scale, pitch) {
  const glass = m.name in GLASS && m.name !== 'plastic_clear', flute = m.name === 'lens_flute' ? 1 : 0, lens = /^lens_(orange|red|smoke|clear)/.test(m.name) ? 1 : 0, plain = !grain && mottle < .03 && !pitch;
  m.userData.p = { value: new T.Vector4(scale, grain, mottle, pitch) };
  m.onBeforeCompile = (s) => {
    Object.assign(s.uniforms, U, { uP: m.userData.p });
    s.vertexShader = s.vertexShader.replace('#include <common>', '#include <common>\nattribute float ao; varying vec3 vOP; varying vec3 vON; varying float vAO;').replace('#include <begin_vertex>', '#include <begin_vertex>\nvOP = position; vON = normal; vAO = ao;');
    s.fragmentShader = s.fragmentShader.replace('#include <common>', `#include <common>
      varying vec3 vOP; varying vec3 vON; varying float vAO; uniform vec4 uP; uniform float uCapOn, uAO, uDif, uSpe, uLamp; uniform sampler2D uDet; float gRib = 0.;
      vec3 tri(float k){ vec3 w = pow(abs(vON), vec3(3.)); w /= w.x+w.y+w.z+1e-4; vec3 p = vOP*k; p += .45*sin(p.yzx*1.3) + .2*sin(p.zxy*2.9); return texture2D(uDet,p.yz).rgb*w.x + texture2D(uDet,p.zx).rgb*w.y + texture2D(uDet,p.xy).rgb*w.z; }
      vec3 bumpN(vec3 P, vec3 N, float h, float fd){ vec3 sx=dFdx(P), sy=dFdy(P); vec3 r1=cross(sy,N), r2=cross(N,sx); float det=dot(sx,r1)*fd; vec3 g=sign(det)*(dFdx(h)*r1+dFdy(h)*r2); return normalize(abs(det)*N-g); }`)
      .replace('#include <color_fragment>', `#include <color_fragment>
      vec3 dtl = ${plain ? 'vec3(.5)' : 'tri(uP.x)'}; float mot = (dtl.b-.5)*1.6 + (dtl.g-.5)*.5; diffuseColor.rgb *= 1. + mot*uP.z*1.5;`)
      .replace('#include <roughnessmap_fragment>', `#include <roughnessmap_fragment>
      roughnessFactor = clamp(roughnessFactor + mot*uP.z*.7, .05, 1.);`)
      .replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>
      { float px = length(fwidth(vOP)); float fade = clamp(1.6 - px*uP.x*26., 0., 1.); float H = (dtl.r*.55 + dtl.g*.45)*uP.y*.9*fade;
        if(uP.w > 0.){ float ph = vOP.z/uP.w + atan(vOP.y,vOP.x)/6.2831853; float t = abs(fract(ph)-.5)*2.; float f2 = clamp(1.5 - px/uP.w*3., 0., 1.); H += t*uP.w*.55*f2; diffuseColor.rgb *= mix(.78, .55+.45*t, f2); }
        ${flute ? 'float rb = 1. - abs(sin(vOP.y*.55)), rf = clamp(1.4 - px*.5, 0., 1.); gRib = mix(.16, rb*rb, rf); H += (1. - rb)*.9*rf;' : ''}${lens ? 'H += (abs(sin(vOP.y*.9)) + abs(sin(vOP.z*.9)))*.16*clamp(1.4 - px*.7, 0., 1.);' : ''}
        ${plain && !flute && !lens ? '' : 'normal = bumpN(-vViewPosition, normal, H, faceDirection);'} }`)
      .replace('#include <lights_fragment_maps>', `#include <lights_fragment_maps>
      { float a = mix(1., vAO, uAO), rs = smoothstep(.25, .62, material.roughness), c = saturate(dot(geometryNormal, geometryViewDir)), l = uLamp*mix(1., vAO, .35);
        iblIrradiance = iblIrradiance*a*uDif + PI*l*mix(.4, 1., c); radiance = radiance*mix(1., a, .75)*mix(1., uDif, rs) + l*mix(.3, 1., c*c)*mix(.3, 1., rs);
        #ifdef USE_CLEARCOAT
        clearcoatRadiance *= mix(1., a, .6);
        #endif
      }`)
      .replace('#include <aomap_fragment>', `#include <aomap_fragment>
      { reflectedLight.directSpecular *= mix(uSpe, 1., smoothstep(.25, .62, material.roughness));
        #ifdef USE_CLEARCOAT
        clearcoatSpecularDirect *= uSpe;
        #endif
      }`)
      .replace('#include <opaque_fragment>', `if(uCapOn > .5 && !gl_FrontFacing){ vec2 q = gl_FragCoord.xy; float st = step(.5, fract((q.x+q.y)/9.)); vec3 cc = mix(diffuse, vec3(.62,.2,.12), .55); outgoingLight = cc*(.55+.18*st)+.05; diffuseColor.a = 1.; }
      ${glass ? 'else { ' + (flute ? 'totalDiffuse *= 1. - .5*gRib; diffuseColor.a = mix(diffuseColor.a, .82, gRib); ' : '') + 'float F = .03 + .97*pow(1. - min(1., abs(dot(normal, normalize(vViewPosition)))), 5.); float a2 = 1. - (1. - diffuseColor.a)*(1. - F); outgoingLight = (totalDiffuse*diffuseColor.a + totalSpecular)/a2 + totalEmissiveRadiance; diffuseColor.a = a2; }' : ''}
      #include <opaque_fragment>`);
  };
  m.customProgramCacheKey = () => 'mz6' + (glass ? 'g' : '') + (flute ? 'f' : '') + (lens ? 'l' : '') + (plain ? 'p' : ''); return m;
}
export function makeMaterial(name) {
  const [n, p] = name.split(':'), b = B[n] || ['#888', .5, .5, .1, .1, .04]; const m = n === 'body_paint' ? new T.MeshPhysicalMaterial({ color: b[0], metalness: b[1], roughness: b[2], clearcoat: 1, clearcoatRoughness: .03, envMap: ENV.room }) : new T.MeshStandardMaterial({ color: b[0], metalness: b[1], roughness: b[2], envMap: /^(glass|lens|mirror|steel_chrome)/.test(n) ? ENV.room : null }); m.name = name;
  if (n in GLASS) { m.transparent = true; m.opacity = GLASS[n]; m.depthWrite = n === 'plastic_clear' || GLASS[n] > .7; }
  m.shadowSide = T.DoubleSide; return patch(m, b[3], b[4], b[5], p ? parseFloat(p) : 0);
}
export function cloneMaterial(m) { const c = m.clone(); c.shadowSide = T.DoubleSide; const q = m.userData.p.value; patch(c, q.y, q.z, q.x, q.w); return c; }
export const plainMaterial = (o) => { const m = new T.MeshStandardMaterial(o); m.name = 'plain'; return patch(m, 0, 0, .05, 0); }; // coloured bolts and your own part: same light as the rest
export const ghostMaterial = (col = '#6f8797', k = 1, face = .035) => // face: how much a surface seen straight on covers, k: strength of the outlines
  new T.ShaderMaterial({
  transparent: true, depthWrite: false, side: T.FrontSide, uniforms: { c: { value: new T.Color(col) }, k: { value: k }, a0: { value: face }, uLin: U.uLin },
  vertexShader: 'varying vec3 n; varying vec3 v; void main(){ vec4 p = vec4(position,1.); vec3 q = normal;\n#ifdef USE_INSTANCING\n p = instanceMatrix*p; q = mat3(instanceMatrix)*q;\n#endif\n p = modelViewMatrix*p; n = normalMatrix*q; v = -p.xyz; gl_Position = projectionMatrix*p; }',
  fragmentShader: 'varying vec3 n; varying vec3 v; uniform vec3 c; uniform float k, a0, uLin; void main(){ float f = 1.-abs(dot(normalize(n),normalize(v))); float a = (a0+.42*f*f*f)*k; gl_FragColor = vec4(mix(c, pow(c, vec3(2.2))/1.3, uLin)*a, a); }', premultipliedAlpha: true, blending: T.CustomBlending, blendSrc: T.OneFactor, blendDst: T.OneMinusSrcAlphaFactor
});
// ---- studio light: one radiance function used for reflections and for the accumulated dome light
export const SKY = `float sky(vec3 d){ float u = d.z; float L = mix(.34, .95, smoothstep(-.15,.9,u)); L = mix(L, .30, smoothstep(.02,-.25,u)); vec3 a = normalize(vec3(.55,.35,.75)), b = normalize(vec3(-.6,.55,.45)); L += 2.1*smoothstep(.86,.95,dot(d,a)) + 1.0*smoothstep(.9,.97,dot(d,b)); L += .8*smoothstep(.985,1.,u); return L; }`;
export function sky(d) { const ss = (a, b, x) => { x = Math.min(1, Math.max(0, (x - a) / (b - a))); return x * x * (3 - 2 * x); }, mix = (a, b, t) => a + (b - a) * t; let L = mix(.34, .95, ss(-.15, .9, d.z)); L = mix(L, .30, ss(.02, -.25, d.z)); const n = (x, y, z) => { const l = Math.hypot(x, y, z); return (d.x * x + d.y * y + d.z * z) / l; }; return L + 2.1 * ss(.86, .95, n(.55, .35, .75)) + ss(.9, .97, n(-.6, .55, .45)) + .8 * ss(.985, 1, d.z); }
// clearer surroundings for paint, glass and chrome: horizon, dark far line, long light panels
const ROOM = `float room(vec3 d){ float u = d.z; float L = mix(.62, 1.15, smoothstep(0.,.85,u)); L = mix(L, .16, smoothstep(.012,-.012,u)); L = mix(L, .30, smoothstep(-.02,-.5,u)); L *= mix(1., .42, smoothstep(.0,.02,u)*(1.-smoothstep(.07 + .03*sin(atan(d.y,d.x)*9.), .12, u)));
  float a = atan(d.y,d.x), e = asin(clamp(u,-1.,1.)); L += 2.6*smoothstep(.02,.0,abs(e-.95)-.09)*smoothstep(.05,.0,abs(sin(a-.6))-.62); L += 1.5*smoothstep(.02,.0,abs(e-.55)-.05)*smoothstep(.04,.0,abs(sin(a-2.2))-.35); return L; }`;
export function roomEnv(renderer) { return makeEnv(renderer, ROOM, 'room'); }
export function studioEnv(renderer) { return makeEnv(renderer, SKY, 'sky'); }
function makeEnv(renderer, code, fn) {
  const s = new T.Scene(), m = new T.Mesh(new T.SphereGeometry(10, 64, 32), new T.ShaderMaterial({ side: T.BackSide, vertexShader: 'varying vec3 d; void main(){ d = position; gl_Position = projectionMatrix*modelViewMatrix*vec4(position,1.); }', fragmentShader: `varying vec3 d; ${code} void main(){ gl_FragColor = vec4(vec3(${fn}(normalize(d))),1.); }` })); s.add(m);
  const g = new T.PMREMGenerator(renderer), t = g.fromScene(s, 0, .1, 100).texture; g.dispose(); return t;
}
