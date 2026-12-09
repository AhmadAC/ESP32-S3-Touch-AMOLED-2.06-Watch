// Preview fonts. Registers TTF bytes with the browser (FontFace) so the preview matches what the watch will draw.

import { BUNDLED_FONT } from './model.js';
import { loadAsset } from '../assets.js';

const families = new Map();   // 'NAME.TTF' (upper case) -> css family
let seq = 0;

const key = name => String(name).toUpperCase();
export const hasFont = name => families.has(key(name));

export async function registerFont(name, bytes) {
  const family = 'espclock' + (++seq);
  const face = new FontFace(family, bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength));
  await face.load();
  document.fonts.add(face);
  families.set(key(name), family);
  return family;
}

/** The built-in compiled font is Arial Narrow Bold, so it previews with the bundled copy of that TTF. */
export async function ensureBundledFont() {
  if (hasFont(BUNDLED_FONT)) return;
  try { await registerFont(BUNDLED_FONT, await loadAsset('fonts/' + BUNDLED_FONT)); } catch (e) {}
}

/** CSS font-family for a model font ('builtin' or 'NAME.TTF'), with a fallback while it loads. */
export function familyFor(font) {
  const k = font === 'builtin' ? BUNDLED_FONT : font;
  const fam = families.get(key(k));
  return (fam ? '"' + fam + '", ' : '') + '"Arial Narrow", Arial, sans-serif';
}
