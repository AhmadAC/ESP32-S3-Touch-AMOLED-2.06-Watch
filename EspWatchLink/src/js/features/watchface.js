// Watch-face studio: pick an image, fit it to 410x502, preview with the current clock style, upload / export as C.

import { WF_W, WF_H } from '../config.js';
import { S } from '../state.js';
import { $, saveBlob, friendly, msg } from '../util.js';
import { toast, busyBtn, openSheet, action, log } from '../ui.js';
import { bleOp } from '../transport.js';
import { http } from '../http.js';
import { sdUploadBytes } from './transfer.js';
import { drawClock } from '../clock/preview.js';
import { loadLocalClock } from '../clock/model.js';
import { ensureBundledFont } from '../clock/fonts.js';

let wfImg = null, wfFit = 'cover';

/** Black background + the chosen image fitted to the watch screen. Shared by preview, upload and export. */
export function drawBackdrop(ctx) {
  ctx.fillStyle = '#000';
  ctx.fillRect(0, 0, WF_W, WF_H);
  if (!wfImg) return;
  const iw = wfImg.naturalWidth || wfImg.width || WF_W;
  const ih = wfImg.naturalHeight || wfImg.height || WF_H;
  const ir = iw / ih, cr = WF_W / WF_H;
  let dw, dh, dx, dy;
  const useCover = (wfFit === 'cover') ? (ir > cr) : (ir < cr);
  if (useCover) { dh = WF_H; dw = dh * ir; dx = (WF_W - dw) / 2; dy = 0; }
  else { dw = WF_W; dh = dw / ir; dx = 0; dy = (WF_H - dh) / 2; }
  ctx.drawImage(wfImg, dx, dy, dw, dh);
}

export function renderWfCanvas(drawDigits) {
  const ctx = $('wfCanvas').getContext('2d');
  drawBackdrop(ctx);
  if (drawDigits && $('wfDigits').checked) drawClock(ctx, loadLocalClock(), new Date());
}

function getCleanWfCanvas() {
  const c = document.createElement('canvas');
  c.width = WF_W; c.height = WF_H;
  drawBackdrop(c.getContext('2d'));
  return c;
}

export function normalizeSvgUrl(svgText) {
  const doc = new DOMParser().parseFromString(svgText, 'image/svg+xml');
  const el = doc.documentElement;
  if (el && el.nodeName.toLowerCase() === 'svg') {
    if (!el.getAttribute('xmlns')) el.setAttribute('xmlns', 'http://www.w3.org/2000/svg');
    const vb = (el.getAttribute('viewBox') || '').trim().split(/[\s,]+/).map(Number);
    let w = parseFloat(el.getAttribute('width')), h = parseFloat(el.getAttribute('height'));
    if (!(w > 0) || !(h > 0) || String(el.getAttribute('width')).includes('%') || String(el.getAttribute('height')).includes('%')) {
      if (vb.length === 4 && vb[2] > 0 && vb[3] > 0) {
        const s = Math.max(WF_W / vb[2], WF_H / vb[3], 1);
        w = Math.round(vb[2] * s); h = Math.round(vb[3] * s);
      } else { w = WF_W; h = WF_H; }
      el.setAttribute('width', String(w));
      el.setAttribute('height', String(h));
    }
    const xml = new XMLSerializer().serializeToString(doc);
    return URL.createObjectURL(new Blob([xml], { type: 'image/svg+xml;charset=utf-8' }));
  }
  return URL.createObjectURL(new Blob([svgText], { type: 'image/svg+xml;charset=utf-8' }));
}

export function loadWfSource(url, revokeAfter) {
  const im = new Image();
  im.onload = () => {
    wfImg = im; renderWfCanvas(true);
    $('wfApply').disabled = false; $('wfExpC').disabled = false;
    if (revokeAfter) URL.revokeObjectURL(url);
  };
  im.onerror = () => { if (revokeAfter) URL.revokeObjectURL(url); toast('Could not load image', true); };
  im.src = url;
}

/** RGB565 little-endian C array, ready to drop into the firmware as an LVGL image. */
function exportWatchfaceC() {
  if (!wfImg) return;
  const c = getCleanWfCanvas();
  const px = c.getContext('2d').getImageData(0, 0, WF_W, WF_H).data;
  const total = WF_W * WF_H, bytes = new Uint8Array(total * 2);
  for (let i = 0; i < total; i++) {
    const r = px[i * 4], g = px[i * 4 + 1], b = px[i * 4 + 2];
    const v = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
    bytes[i * 2] = v & 0xFF; bytes[i * 2 + 1] = (v >> 8) & 0xFF;
  }
  const rows = [];
  for (let i = 0; i < bytes.length; i += 16) {
    let line = '  ';
    for (let j = i; j < Math.min(i + 16, bytes.length); j++) line += '0x' + bytes[j].toString(16).padStart(2, '0') + ',';
    rows.push(line);
  }
  const txt = `#include "lvgl.h"\n\nstatic const uint8_t img_watchface_map[] = {\n${rows.join('\n')}\n};\n\n` +
    `const lv_image_dsc_t img_watchface = {\n` +
    `  .header = {\n    .magic = LV_IMAGE_HEADER_MAGIC,\n    .cf = LV_COLOR_FORMAT_RGB565,\n    .flags = 0,\n` +
    `    .w = ${WF_W},\n    .h = ${WF_H},\n    .stride = ${WF_W * 2},\n    .reserved_2 = 0,\n  },\n` +
    `  .data_size = sizeof(img_watchface_map),\n  .data = img_watchface_map,\n  .reserved = NULL,\n};\n`;
  saveBlob(new Blob([txt], { type: 'text/plain;charset=utf-8' }), 'watchface.c');
  toast('Exported watchface.c');
}

export function initWatchface() {
  $('aFace').onclick = () => {
    renderWfCanvas(true); openSheet('shFace');
    ensureBundledFont().then(() => renderWfCanvas(true));   // so the built-in clock style previews in the right typeface
  };
  $('wfPick').onclick = () => $('wfFile').click();
  $('wfFile').onchange = async e => {
    const f = e.target.files[0]; if (!f) return;
    e.target.value = '';
    if (f.type === 'image/svg+xml' || /\.svg$/i.test(f.name)) {
      loadWfSource(normalizeSvgUrl(await f.text()), true);
    } else {
      const r = new FileReader();
      r.onload = () => loadWfSource(r.result, false);
      r.readAsDataURL(f);
    }
  };
  document.querySelectorAll('#wfFit button').forEach(b => b.onclick = () => {
    wfFit = b.dataset.v;
    document.querySelectorAll('#wfFit button').forEach(x => x.classList.toggle('on', x === b));
    renderWfCanvas(true);
  });
  $('wfDigits').onchange = () => renderWfCanvas(true);
  $('wfExpC').onclick = exportWatchfaceC;

  $('wfApply').onclick = async () => {
    if (!wfImg) return;
    const b = $('wfApply'); busyBtn(b, true);
    $('wfProgWrap').classList.remove('hide');
    try {
      const blob = await new Promise(res => getCleanWfCanvas().toBlob(res, 'image/jpeg', 0.85));
      const u8 = new Uint8Array(await blob.arrayBuffer());
      await sdUploadBytes('/sdcard/WFACE.JPG', u8, true, (pct, txt) => {
        $('wfBar').style.width = pct + '%'; $('wfProgTxt').textContent = txt;
      });
      toast('Watch face applied');
    } catch (e) { toast(friendly(e), true); log('WF ERR: ' + msg(e)); }
    $('wfProgWrap').classList.add('hide');
    busyBtn(b, false);
  };

  $('wfClear').onclick = () => action(async () => {
    if (S.state === 'ble') await bleOp({ cmd: 'wf_clear' }, 6000);
    else await http(S.host, '/api/watchface', { method: 'DELETE', timeout: 6000 });
  }, 'Watch face reset to black');
}
