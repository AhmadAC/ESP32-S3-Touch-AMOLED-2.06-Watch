// Clock style editor: font, colour, size and position of the hour/minute digits, with a live preview.
// "Apply" uploads the font (once) and /sdcard/CLOCK.JSN, then sends {cmd:"clock_reload"}; the watch re-reads the file.

import { WF_W, WF_H } from '../config.js';
import { isLive } from '../state.js';
import { $, esc, clamp, msg, friendly, fmtBytes } from '../util.js';
import { toast, busyBtn, openSheet, log } from '../ui.js';
import { command } from '../transport.js';
import { sdUploadBytes, sdDownloadBytes, sdList, sdMkdir } from './transfer.js';
import { drawBackdrop } from './watchface.js';
import { loadAsset } from '../assets.js';
import {
  CLOCK_CFG_PATH, FONT_DIR, BUNDLED_FONT, BUILTIN_SIZE, SIZE_MIN, SIZE_MAX, X_LIM, Y_LIM,
  DEFAULT_CLOCK, normalizeClock, clockToJson, clockFromJson, loadLocalClock, saveLocalClock, sdFontName
} from '../clock/model.js';
import { registerFont, hasFont } from '../clock/fonts.js';
import { drawClock } from '../clock/preview.js';

const MAX_FONT_BYTES = 2 * 1024 * 1024;       // firmware refuses anything above 3 MB; keep uploads sane
const POS = [                                   // [cfg key, label, limit]
  ['hx', 'Hours X', X_LIM], ['hy', 'Hours Y', Y_LIM],
  ['mx', 'Minutes X', X_LIM], ['my', 'Minutes Y', Y_LIM]
];

let cfg = loadLocalClock();
let dirty = false;                              // edited and not yet applied: keep it when the sheet is reopened
let lastFileSize = cfg.font === 'builtin' ? 120 : cfg.size;   // size to restore when switching from the built-in font to a TTF
let watchFonts = new Set();                     // upper-case names found in /sdcard/FONTS on the watch
const localFonts = new Map();                   // upper-case name -> { name, bytes }: picked on the phone, not on the watch yet
let items = [], active = 'h', fontToken = 0;

/* Only one watch transfer at a time: BLE has a single request slot. */
let chain = Promise.resolve();
const exclusive = fn => { const p = chain.then(fn, fn); chain = p.catch(() => {}); return p; };

const key = n => String(n).toUpperCase();
const note = t => { $('ckNote').textContent = t || ''; };

function edit(patch) {
  cfg = normalizeClock(Object.assign({}, cfg, patch));
  if (cfg.font !== 'builtin') lastFileSize = cfg.size;
  dirty = true;
  syncControls();
  renderPreview();
}

function renderPreview() {
  const ctx = $('ckCanvas').getContext('2d');
  drawBackdrop(ctx);
  items = drawClock(ctx, cfg, new Date(), { guides: true, active });
}

/* ---------- controls ---------- */
function fontOptions() {
  const others = new Set([...watchFonts, ...localFonts.keys()]);
  if (cfg.font !== 'builtin') others.add(key(cfg.font));
  others.delete(BUNDLED_FONT);
  const opts = [['builtin', 'Built-in (Arial Narrow Bold)'], [BUNDLED_FONT, 'Arial Narrow Bold (any size)']];
  for (const k of [...others].sort()) opts.push([k, k + (watchFonts.has(k) && !localFonts.has(k) ? '' : ' (uploads on apply)')]);
  return opts;
}

function syncControls() {
  const sel = $('ckFont');
  sel.innerHTML = fontOptions().map(([v, t]) => `<option value="${esc(v)}">${esc(t)}</option>`).join('');
  sel.value = cfg.font === 'builtin' ? 'builtin' : key(cfg.font);

  const builtin = cfg.font === 'builtin';
  $('ckSize').disabled = builtin;
  $('ckSize').value = cfg.size;
  $('ckSizeV').textContent = builtin ? '(fixed at ' + BUILTIN_SIZE + ' px)' : cfg.size + ' px';
  $('ckHc').value = cfg.hc; $('ckMc').value = cfg.mc;
  for (const [k] of POS) { $('ck_' + k).value = cfg[k]; $('ck_' + k + 'V').textContent = cfg[k]; }
}

function buildPositionSliders() {
  $('ckPos').innerHTML = POS.map(([k, label, lim]) =>
    `<div class="pos-row"><span>${label}</span><input type="range" id="ck_${k}" min="${-lim}" max="${lim}" step="1"><output id="ck_${k}V"></output></div>`
  ).join('');
  for (const [k] of POS) {
    $('ck_' + k).oninput = e => { active = k[0]; edit({ [k]: Number(e.target.value) }); };
  }
}

/* ---------- preview font ---------- */
async function ensurePreviewFont() {
  const token = ++fontToken;
  const name = cfg.font === 'builtin' ? BUNDLED_FONT : cfg.font;
  if (!hasFont(name)) {
    const k = key(name);
    try {
      let bytes = null;
      if (localFonts.has(k)) bytes = localFonts.get(k).bytes;
      else if (k === BUNDLED_FONT) bytes = await loadAsset('fonts/' + BUNDLED_FONT);
      else if (watchFonts.has(k) && isLive()) {
        note('Loading font from the watch...');
        bytes = await exclusive(() => sdDownloadBytes(FONT_DIR + '/' + name, (p, t) => note('Loading font from the watch... ' + t)));
      } else note('Connect to the watch to preview ' + name);
      if (bytes) { await registerFont(name, bytes); note(''); }
    } catch (e) { note('Preview font unavailable: ' + friendly(e)); log('clock font: ' + msg(e)); }
  }
  if (token === fontToken) renderPreview();
}

/* ---------- reading what is on the watch ---------- */
async function refreshFromWatch() {
  if (!isLive()) return;
  await exclusive(async () => {
    try {
      const d = await sdList(FONT_DIR);
      watchFonts = new Set((d.items || []).filter(i => !i.dir && /\.ttf$/i.test(i.name)).map(i => key(i.name)));
    } catch (e) { watchFonts = new Set(); }                       // folder does not exist yet
    if (!dirty) {
      try {
        const u8 = await sdDownloadBytes(CLOCK_CFG_PATH);
        if (u8.length) { cfg = clockFromJson(new TextDecoder().decode(u8)); saveLocalClock(cfg); log('Clock style read from watch'); }
      } catch (e) { /* no CLOCK.JSN yet: the watch is on the defaults */ }
    }
  });
  syncControls();
  await ensurePreviewFont();
}

/* ---------- adding a font from the phone ---------- */
async function addFontFile(file) {
  if (file.size > MAX_FONT_BYTES) return toast('Font is larger than ' + fmtBytes(MAX_FONT_BYTES), true);
  const bytes = new Uint8Array(await file.arrayBuffer());
  const magic = String.fromCharCode(...bytes.subarray(0, 4));
  if (magic === 'OTTO') return toast('This is an OpenType/CFF font. The watch needs a plain TrueType .ttf', true);
  if (!(bytes[0] === 0 && bytes[1] === 1 && bytes[2] === 0 && bytes[3] === 0) && magic !== 'true') return toast('That does not look like a .ttf font file', true);
  const name = sdFontName(file.name);
  try { await registerFont(name, bytes); }
  catch (e) { return toast('This browser cannot read that font file', true); }
  localFonts.set(key(name), { name, bytes });
  watchFonts.delete(key(name));                                   // a new file under this name replaces the one on the watch
  edit({ font: name, size: cfg.font === 'builtin' ? lastFileSize : cfg.size });
  toast(file.size > 400 * 1024 ? 'Added ' + name + ' (large: uploads slowly over Bluetooth)' : 'Added ' + name);
}

/* ---------- apply ---------- */
async function apply() {
  if (!isLive()) return toast('Connect to the watch first', true);
  const b = $('ckApply'); busyBtn(b, true);
  $('ckProgWrap').classList.remove('hide');
  const prog = label => (p, t) => { $('ckBar').style.width = p + '%'; $('ckProgTxt').textContent = label + (t ? ' ' + t : ''); };
  try {
    await exclusive(async () => {
      if (cfg.font !== 'builtin') {
        const k = key(cfg.font), local = localFonts.get(k);
        if (local || !watchFonts.has(k)) {
          const bytes = local ? local.bytes : (k === BUNDLED_FONT ? await loadAsset('fonts/' + BUNDLED_FONT) : null);
          if (!bytes) throw new Error('Font file is no longer available. Add it again.');
          await sdMkdir(FONT_DIR);
          await sdUploadBytes(FONT_DIR + '/' + cfg.font, bytes, false, prog('Uploading font'));
          watchFonts.add(k); localFonts.delete(k);
        }
      }
      await sdUploadBytes(CLOCK_CFG_PATH, new TextEncoder().encode(clockToJson(cfg)), false, prog('Saving style'));
      prog('Applying')(100, '');
      await command({ cmd: 'clock_reload' }, 20000);
    });
    saveLocalClock(cfg); dirty = false;
    syncControls();
    toast('Clock style applied');
  } catch (e) {
    const m = msg(e);
    toast(/timed out|HTTP 400/i.test(m) ? 'Watch did not confirm. Is the watch firmware updated for clock styles?' : friendly(e), true);
    log('clock apply: ' + m);
  }
  $('ckProgWrap').classList.add('hide');
  busyBtn(b, false);
}

/* ---------- dragging the digits on the preview ---------- */
function initDrag() {
  const cv = $('ckCanvas');
  let drag = null;
  const pt = e => { const r = cv.getBoundingClientRect(); const s = WF_W / r.width; return { x: (e.clientX - r.left) * s, y: (e.clientY - r.top) * s, s }; };

  cv.onpointerdown = e => {
    const p = pt(e);
    let best = null, bd = Infinity;
    for (const it of items) {
      const dx = p.x - (it.left + it.w / 2), dy = p.y - (it.top + it.h / 2);
      const inside = Math.abs(dx) <= it.w / 2 + 20 && Math.abs(dy) <= it.h / 2 + 20;
      const d = Math.hypot(dx, dy) - (inside ? 1e6 : 0);
      if (d < bd) { bd = d; best = it; }
    }
    if (!best) return;
    active = best.key;
    drag = { key: best.key, cx: e.clientX, cy: e.clientY, x0: cfg[active + 'x'], y0: cfg[active + 'y'], s: p.s };
    cv.setPointerCapture(e.pointerId);
    renderPreview();
    e.preventDefault();
  };
  cv.onpointermove = e => {
    if (!drag) return;
    let x = drag.x0 + (e.clientX - drag.cx) * drag.s, y = drag.y0 + (e.clientY - drag.cy) * drag.s;
    x = Math.round(clamp(x, -X_LIM, X_LIM)); y = Math.round(clamp(y, -Y_LIM, Y_LIM));
    if (Math.abs(x) < 6) x = 0;                                     // snap to the vertical centre line
    edit({ [drag.key + 'x']: x, [drag.key + 'y']: y });
  };
  const end = () => { drag = null; };
  cv.onpointerup = end; cv.onpointercancel = end;
}

export function initClockStyle() {
  buildPositionSliders();
  initDrag();

  $('aClock').onclick = () => {
    if (!dirty) cfg = loadLocalClock();
    syncControls(); renderPreview(); note(''); openSheet('shClock');
    ensurePreviewFont();
    refreshFromWatch();
  };

  $('ckFont').onchange = e => {
    const v = e.target.value;
    edit(v === 'builtin' ? { font: 'builtin' } : { font: v, size: lastFileSize });
    ensurePreviewFont();
  };
  $('ckFontAdd').onclick = () => $('ckFontFile').click();
  $('ckFontFile').onchange = async e => {
    const f = e.target.files[0]; e.target.value = '';
    if (f) await addFontFile(f);
  };
  $('ckSize').oninput = e => edit({ size: Number(e.target.value) });
  $('ckHc').oninput = e => edit({ hc: e.target.value });
  $('ckMc').oninput = e => edit({ mc: e.target.value });
  $('ckReset').onclick = () => { edit(Object.assign({}, DEFAULT_CLOCK)); ensurePreviewFont(); };
  $('ckApply').onclick = apply;

  $('ckSize').min = SIZE_MIN; $('ckSize').max = SIZE_MAX; $('ckSize').step = 2;
}
