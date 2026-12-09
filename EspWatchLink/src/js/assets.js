// Bundled binary assets (the original Arial Narrow Bold font).
// Dev (served folder): fetched from ../assets/. Single-file build: embedded as base64 in window.__ASSETS__.

import { base64ToBytes } from './util.js';

const cache = new Map();

export async function loadAsset(name) {
  if (cache.has(name)) return cache.get(name);
  let bytes;
  const inline = window.__ASSETS__ && window.__ASSETS__[name];
  if (inline) bytes = base64ToBytes(inline);
  else {
    const r = await fetch(new URL('../assets/' + name, import.meta.url).href);
    if (!r.ok) throw new Error('Missing bundled asset ' + name);
    bytes = new Uint8Array(await r.arrayBuffer());
  }
  cache.set(name, bytes);
  return bytes;
}
