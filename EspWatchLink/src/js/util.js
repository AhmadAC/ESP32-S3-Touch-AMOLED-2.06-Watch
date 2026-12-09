// Small pure helpers (DOM lookup, formatting, hex/bytes, error text, file saving).

export const $ = id => document.getElementById(id);
export const msg = e => (e && (e.message || e.errorMessage)) || String(e);
export const esc = s => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
export const fmtBytes = n => n >= 1048576 ? (n / 1048576).toFixed(1) + ' MB' : n >= 1024 ? (n / 1024).toFixed(1) + ' KB' : n + ' B';
export const svgIcon = (id, cls) => `<svg class="svg ${cls || ''}"><use href="#${id}"/></svg>`;
export const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

export function bytesToHex(u8) { return Array.from(u8, b => b.toString(16).padStart(2, '0')).join(' '); }
export function strToHex(s) { return bytesToHex(new TextEncoder().encode(s)); }
export function hexToBytes(h) {
  if (h instanceof Uint8Array) return h;
  if (h instanceof ArrayBuffer) return new Uint8Array(h);
  if (ArrayBuffer.isView(h)) return new Uint8Array(h.buffer, h.byteOffset, h.byteLength);
  const c = String(h || '').replace(/[^0-9a-fA-F]/g, '');
  const b = new Uint8Array(c.length >> 1);
  for (let i = 0; i < b.length; i++) b[i] = parseInt(c.substr(i * 2, 2), 16);
  return b;
}
export function hexToStr(h) { return new TextDecoder().decode(hexToBytes(h)); }

export function base64ToBytes(b64) {
  const bin = atob(b64), out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
  return out;
}

/** Turn a low-level error into something worth showing in a toast. */
export function friendly(e) {
  const m = msg(e);
  if (/cancel/i.test(m)) return 'Cancelled';
  if (/not enabled|powered|poweredOff|unauthor/i.test(m)) return 'Turn on Bluetooth and allow it for the launcher';
  if (/timeout|timed out/i.test(m)) return 'Watch did not answer. Is it awake and close?';
  return m;
}

/** Share sheet on iOS, plain download elsewhere. */
export async function saveBlob(blob, filename) {
  try {
    const file = new File([blob], filename, { type: blob.type || 'text/plain' });
    if (navigator.canShare && navigator.canShare({ files: [file] })) {
      await navigator.share({ files: [file], title: filename });
      return;
    }
  } catch (e) { if (e && e.name === 'AbortError') return; }
  const u = URL.createObjectURL(blob), a = document.createElement('a');
  a.href = u; a.download = filename; document.body.appendChild(a); a.click(); document.body.removeChild(a);
  setTimeout(() => URL.revokeObjectURL(u), 4000);
}
