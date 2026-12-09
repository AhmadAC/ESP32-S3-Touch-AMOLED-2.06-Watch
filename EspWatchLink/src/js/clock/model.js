// Clock style model: defaults, validation, and (de)serialisation of /sdcard/CLOCK.JSN.
//
// In memory   : { font:'builtin'|'NAME.TTF', size, hc:'#rrggbb', mc:'#rrggbb', hx, hy, mx, my }
// On the watch: {"v":1,"font":"builtin"|"FONTS/NAME.TTF","size":160,"hc":"0096FF","mc":"FFFFFF","hx":0,"hy":-110,"mx":0,"my":110}
// Positions are offsets of the label's centre from the screen centre, in watch pixels (same as the firmware's lv_obj_align CENTER).

import { WF_W, WF_H, SD_ROOT } from '../config.js';
import { store } from '../store.js';
import { clamp } from '../util.js';

export const CLOCK_CFG_PATH = SD_ROOT + '/CLOCK.JSN';
export const FONT_DIR = SD_ROOT + '/FONTS';
export const BUNDLED_FONT = 'ARIALNB.TTF';     // shipped in assets/fonts, also the look of the built-in font
export const BUILTIN_SIZE = 160;               // the compiled-in bitmap font only exists at this size
export const SIZE_MIN = 40;
export const SIZE_MAX = 320;
export const X_LIM = WF_W / 2;
export const Y_LIM = WF_H / 2;

export const DEFAULT_CLOCK = Object.freeze({
  font: 'builtin', size: BUILTIN_SIZE,
  hc: '#0096ff', mc: '#ffffff',
  hx: 0, hy: -110, mx: 0, my: 110
});

const num = (v, d) => (typeof v === 'number' && isFinite(v)) ? Math.round(v) : d;
const col = (v, d) => (typeof v === 'string' && /^#?[0-9a-f]{6}$/i.test(v.trim())) ? '#' + v.trim().replace('#', '').toLowerCase() : d;

export function normalizeClock(c) {
  c = c || {};
  const d = DEFAULT_CLOCK;
  const font = (typeof c.font === 'string' && /^[A-Za-z0-9_-]{1,32}\.TTF$/i.test(c.font)) ? c.font : 'builtin';
  return {
    font,
    size: font === 'builtin' ? BUILTIN_SIZE : clamp(num(c.size, d.size), SIZE_MIN, SIZE_MAX),
    hc: col(c.hc, d.hc), mc: col(c.mc, d.mc),
    hx: clamp(num(c.hx, d.hx), -X_LIM, X_LIM), hy: clamp(num(c.hy, d.hy), -Y_LIM, Y_LIM),
    mx: clamp(num(c.mx, d.mx), -X_LIM, X_LIM), my: clamp(num(c.my, d.my), -Y_LIM, Y_LIM)
  };
}

export function clockToJson(c) {
  c = normalizeClock(c);
  return JSON.stringify({
    v: 1,
    font: c.font === 'builtin' ? 'builtin' : 'FONTS/' + c.font,
    size: c.size,
    hc: c.hc.slice(1).toUpperCase(), mc: c.mc.slice(1).toUpperCase(),
    hx: c.hx, hy: c.hy, mx: c.mx, my: c.my
  });
}

export function clockFromJson(text) {
  const j = JSON.parse(text);
  const f = typeof j.font === 'string' ? j.font : 'builtin';
  return normalizeClock(Object.assign({}, j, { font: f.startsWith('FONTS/') ? f.slice(6) : 'builtin' }));
}

export const loadLocalClock = () => normalizeClock(store.get('clock', DEFAULT_CLOCK));
export const saveLocalClock = c => store.set('clock', normalizeClock(c));

/** 8.3-safe name on the SD card for a font file picked on the phone. */
export function sdFontName(fileName) {
  const stem = fileName.replace(/\.[^.]*$/, '');
  let clean = stem.toUpperCase().replace(/[^A-Z0-9_-]/g, '');
  if (clean.length > 8 || clean !== stem.toUpperCase()) {
    let h = 0; for (const ch of stem) h = (h * 31 + ch.charCodeAt(0)) >>> 0;
    clean = (clean.slice(0, 6) || 'FONT') + h.toString(36).toUpperCase().slice(-2).padStart(2, '0');
  }
  return clean.slice(0, 8) + '.TTF';
}
