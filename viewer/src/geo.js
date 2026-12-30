// turns the packed bytes of one body into a three.js geometry. Two packings of the same numbers: pack.py writes plain arrays, phone.py smaller ones for the way over the internet (differences, one plane per byte)
import * as T from './lib/three.module.js';
export function geometry(buf, [, o, nv, ni, x, bb, , , , fine, flex], enc) {
  const A = fine ? Int16Array : Int8Array, pos = new Float32Array(nv * 3), nor = new A(nv * 4), ao = new Uint8Array(nv), g = new T.BufferGeometry(); let ix, w = null; // w: bend weight of hoses and cables.  fine: outer body panels, 16-bit normals
  if (enc) {
    const b = new Uint8Array(buf, o); let k = 0, top = 0; const num = () => { let c = 0, s = 0, v; do { v = b[k++]; c |= (v & 127) << s; s += 7; } while (v > 127); return c; };
    const plane = (out, n, j, st, wide) => { let a = 0; for (let i = 0; i < n; i++) { const z = wide ? b[k + i] | b[k + n + i] << 8 : b[k + i]; a += z & 1 ? -(z + 1) / 2 : z / 2; out[i * st + j] = a; } k += wide ? 2 * n : n; };
    ix = nv > 65535 ? new Uint32Array(ni) : new Uint16Array(ni); for (let i = 0; i < ni; i++) { const c = num(); ix[i] = top - c; if (!c) top++; }
    const back = new Uint32Array(nv), Q = new Uint16Array(x * 3); for (let i = 0; i < nv; i++) back[i] = num(); for (let j = 0; j < 3; j++) plane(Q, x, j, 3, true); // x corners have a place of their own, the others share one (sharp edges)
    for (let i = 0, n = 0; i < nv; i++) { const c = back[i], a = i * 3; if (c) { pos[a] = pos[a - c * 3]; pos[a + 1] = pos[a - c * 3 + 1]; pos[a + 2] = pos[a - c * 3 + 2]; } else { for (let j = 0; j < 3; j++) pos[a + j] = Q[n + j] / 65535 * bb[3 + j] + bb[j]; n += 3; } }
    if (flex) plane(w = new Uint16Array(nv), nv, 0, 1, true); for (let j = 0; j < 3; j++) plane(nor, nv, j, 4, fine); if (fine) for (let i = 0; i < nv * 4; i++) nor[i] *= 8; plane(ao, nv, 0, 1, false);
  } else {
    const q = new Uint16Array(buf, o, nv * 4), n = new A(buf, o + nv * 8, nv * 4), f = o + nv * (fine ? 16 : 12); w = new Uint16Array(nv); ix = x ? new Uint32Array(buf.slice(f, f + ni * 4)) : new Uint16Array(buf.slice(f, f + ni * 2));
    for (let i = 0; i < nv; i++) { for (let k = 0; k < 3; k++) { pos[i * 3 + k] = q[i * 4 + k] / 65535 * bb[3 + k] + bb[k]; nor[i * 4 + k] = n[i * 4 + k]; } w[i] = q[i * 4 + 3]; ao[i] = n[i * 4 + 3]; }
  }
  for (let i = 0; i < nv; i++) ao[i] = Math.min(255, ao[i] * 2);
  g.userData = { w }; g.setIndex(new T.BufferAttribute(ix, 1)); g.setAttribute('position', new T.BufferAttribute(pos, 3)); g.setAttribute('normal', new T.InterleavedBufferAttribute(new T.InterleavedBuffer(nor, 4), 3, 0, true)); g.setAttribute('ao', new T.BufferAttribute(ao, 1, true));
  g.boundingBox = new T.Box3(new T.Vector3(bb[0], bb[1], bb[2]), new T.Vector3(bb[0] + bb[3], bb[1] + bb[4], bb[2] + bb[5])); g.boundingSphere = g.boundingBox.getBoundingSphere(new T.Sphere()); return g;
}
