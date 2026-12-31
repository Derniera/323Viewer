// Unpacks gzip data where the browser cannot do it itself: iPhones before iOS 16.4 and old Android browsers.
const LB = [3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258], LX = [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0];
const DB = [1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577], DX = [0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13], OR = [16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15];
function table(len) { // every bit pattern of the longest code length -> symbol << 4 | length
  let max = 1; const cnt = new Uint16Array(17), next = new Uint16Array(17); for (const l of len) { if (l) cnt[l]++; if (l > max) max = l; } for (let i = 1, c = 0; i <= max; i++) next[i] = c = c + cnt[i - 1] << 1; const t = new Uint32Array(1 << max);
  for (let s = 0; s < len.length; s++) { const l = len[s]; if (!l) continue; let c = next[l]++, r = 0; for (let i = 0; i < l; i++) { r = r << 1 | c & 1; c >>= 1; } for (; r < t.length; r += 1 << l) t[r] = s << 4 | l; } return { t, max };
}
export function inflate(src) {
  const f = src[3], n = src.length; let p = 10; if (f & 4) p += 2 + (src[p] | src[p + 1] << 8); if (f & 8) while (src[p++]); if (f & 16) while (src[p++]); if (f & 2) p += 2;
  const out = new Uint8Array((src[n - 4] | src[n - 3] << 8 | src[n - 2] << 16 | src[n - 1] << 24) >>> 0); let o = 0, bit = 0, hold = 0; // the last four bytes are the size
  const need = (k) => { while (bit < k) { hold |= src[p++] << bit; bit += 8; } }, get = (k) => { need(k); const v = hold & (1 << k) - 1; hold >>>= k; bit -= k; return v; }, sym = (h) => { need(h.max); const e = h.t[hold & (1 << h.max) - 1], l = e & 15; hold >>>= l; bit -= l; return e >> 4; };
  for (let last = 0; !last;) {
    last = get(1); const ty = get(2); let L, D;
    if (ty === 0) { p -= bit >> 3; bit = hold = 0; const k = src[p] | src[p + 1] << 8; p += 4; out.set(src.subarray(p, p + k), o); p += k; o += k; continue; }
    if (ty === 1) { const l = new Uint8Array(288).fill(8); l.fill(9, 144, 256); l.fill(7, 256, 280); L = table(l); D = table(new Uint8Array(30).fill(5)); } else {
      const nl = get(5) + 257, nd = get(5) + 1, nc = get(4) + 4, c = new Uint8Array(19); for (let i = 0; i < nc; i++) c[OR[i]] = get(3); const C = table(c), l = new Uint8Array(nl + nd);
      for (let i = 0; i < nl + nd;) { const s = sym(C); if (s < 16) l[i++] = s; else { const v = s === 16 ? l[i - 1] : 0; let r = s === 16 ? 3 + get(2) : s === 17 ? 3 + get(3) : 11 + get(7); while (r--) l[i++] = v; } } L = table(l.subarray(0, nl)); D = table(l.subarray(nl));
    }
    for (;;) { const s = sym(L); if (s < 256) out[o++] = s; else if (s === 256) break; else { const k = LB[s - 257] + get(LX[s - 257]), d = sym(D), b = DB[d] + get(DX[d]); for (let i = 0; i < k; i++, o++) out[o] = out[o - b]; } }
  }
  if (o !== out.length) throw new Error('The data is damaged'); return out.buffer;
}
