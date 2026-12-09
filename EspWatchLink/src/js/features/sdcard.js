// SD card explorer & text editor sheet.

import { S } from '../state.js';
import { $, esc, fmtBytes, friendly, svgIcon, saveBlob } from '../util.js';
import { toast, busyBtn, openSheet, closeSheets } from '../ui.js';
import { bleOp } from '../transport.js';
import { http } from '../http.js';
import { sdUploadBytes, sdDownloadBytes, sdList, sdMkdir } from './transfer.js';
import { normalizeSvgUrl, loadWfSource } from './watchface.js';

let sdDir = '/sdcard', sdCurFile = null, sdCurBytes = null, sdObjUrl = null, sdBusy = false, listToken = 0;

function sdProgress(pct, txt) {
  if (pct === null) { $('sdProgWrap').classList.add('hide'); return; }
  $('sdProgWrap').classList.remove('hide');
  $('sdBar').style.width = pct + '%';
  $('sdProgTxt').textContent = txt || '';
}

function showSdBrowser() {
  if (sdObjUrl) { URL.revokeObjectURL(sdObjUrl); sdObjUrl = null; }
  $('sdAud').pause(); $('sdAud').removeAttribute('src');
  $('sdImg').removeAttribute('src');
  $('sdView').classList.add('hide');
  $('sdBrowser').classList.remove('hide');
}

async function sdLoadDir(path) {
  sdDir = path || '/sdcard';
  const token = ++listToken;
  $('sdPath').textContent = sdDir;
  $('sdList').innerHTML = '<div class="sd-meta">Loading...</div>';
  busyBtn($('sdRef'), true);
  showSdBrowser();
  try {
    const data = await sdList(sdDir);
    if (token !== listToken) return;
    if (!data.mounted) { $('sdList').innerHTML = '<div class="sd-meta">SD card not mounted on watch</div>'; busyBtn($('sdRef'), false); return; }
    const dedup = new Map();
    for (const it of (data.items || [])) if (it && it.name) dedup.set(it.name, it);
    const items = Array.from(dedup.values()).sort((a, b) => (b.dir - a.dir) || a.name.localeCompare(b.name));
    $('sdList').innerHTML = '';
    if (!items.length) { $('sdList').innerHTML = '<div class="sd-meta">Empty folder</div>'; busyBtn($('sdRef'), false); return; }
    for (const it of items) {
      const full = sdDir.replace(/\/$/, '') + '/' + it.name;
      const isImg = !it.dir && /\.(jpe?g|png|webp|svg)$/i.test(it.name);
      const row = document.createElement('div');
      row.className = 'sd-it';
      const iconId = it.dir ? 'ic-sd' : (isImg ? 'ic-face' : 'ic-file');
      row.innerHTML = `<span style="color:${it.dir ? 'var(--warn)' : 'var(--acc)'}">${svgIcon(iconId, 'sm')}</span>` +
        `<div class="sd-name">${esc(it.name)}<div class="sd-meta">${it.dir ? 'Folder' : fmtBytes(it.size)}</div></div>` +
        `<button class="ibtn" title="Rename">${svgIcon('ic-edit', 'sm')}</button>` +
        `<button class="ibtn bad" title="Delete">${svgIcon('ic-trash', 'sm')}</button>`;
      row.querySelector('.sd-name').onclick = () => it.dir ? sdLoadDir(full) : sdOpenFile(full, it);
      const btns = row.querySelectorAll('.ibtn');
      btns[0].onclick = () => sdRename(full, it.name);
      btns[1].onclick = () => sdDelete(full, it.name, btns[1]);
      $('sdList').appendChild(row);
    }
  } catch (e) {
    if (token === listToken) $('sdList').innerHTML = `<div class="sd-meta">${esc(friendly(e))}</div>`;
  }
  if (token === listToken) busyBtn($('sdRef'), false);
}

async function sdOpenFile(path, it) {
  if (sdBusy) return;
  sdBusy = true;
  try {
    const u8 = await sdDownloadBytes(path, sdProgress);
    sdProgress(null);
    sdCurFile = path; sdCurBytes = u8;
    $('sdBrowser').classList.add('hide');
    $('sdView').classList.remove('hide');
    $('sdViewPath').textContent = path;
    ['sdTextWrap', 'sdImg', 'sdAud', 'sdSetWf'].forEach(id => $(id).classList.add('hide'));
    if (/\.svg$/i.test(it.name)) {
      sdObjUrl = normalizeSvgUrl(new TextDecoder('utf-8', { fatal: false }).decode(u8));
      $('sdImg').src = sdObjUrl; $('sdImg').classList.remove('hide'); $('sdSetWf').classList.remove('hide');
    } else if (/\.(jpe?g|png|webp|bmp)$/i.test(it.name)) {
      sdObjUrl = URL.createObjectURL(new Blob([u8]));
      $('sdImg').src = sdObjUrl; $('sdImg').classList.remove('hide'); $('sdSetWf').classList.remove('hide');
    } else if (/\.(mp3|wav)$/i.test(it.name)) {
      sdObjUrl = URL.createObjectURL(new Blob([u8]));
      $('sdAud').src = sdObjUrl; $('sdAud').classList.remove('hide');
    } else {
      $('sdEditor').value = new TextDecoder('utf-8', { fatal: false }).decode(u8);
      $('sdTextWrap').classList.remove('hide');
    }
  } catch (e) { sdProgress(null); toast(friendly(e), true); }
  sdBusy = false;
}

async function sdDelete(path, name, btn) {
  if (sdBusy) return;
  if (!confirm('Delete "' + name + '"?')) return;
  sdBusy = true;
  if (btn) btn.disabled = true;
  try {
    if (S.state === 'ble') await bleOp({ cmd: 'sd_rm', path }, 15000);
    else await http(S.host, '/api/sd/rm', { method: 'POST', body: JSON.stringify({ path }), timeout: 15000 });
    toast('Deleted');
    sdBusy = false;
    await sdLoadDir(sdDir);
    return;
  } catch (e) { toast(friendly(e), true); }
  if (btn) btn.disabled = false;
  sdBusy = false;
}

async function sdRename(path, oldName) {
  if (sdBusy) return;
  const next = prompt('New name (8.3 max, e.g. FILE.TXT):', oldName);
  if (!next || next === oldName || next.includes('/')) return;
  const to = sdDir.replace(/\/$/, '') + '/' + next;
  sdBusy = true;
  try {
    if (S.state === 'ble') await bleOp({ cmd: 'sd_mv', from: path, to }, 8000);
    else await http(S.host, '/api/sd/mv', { method: 'POST', body: JSON.stringify({ from: path, to }) });
    toast('Renamed');
    sdBusy = false;
    await sdLoadDir(sdDir);
    return;
  } catch (e) { toast(friendly(e), true); }
  sdBusy = false;
}

export function initSdcard() {
  $('aFiles').onclick = () => { openSheet('shFiles'); sdLoadDir(sdDir); };
  $('sdBack').onclick = showSdBrowser;
  $('sdRef').onclick = () => sdLoadDir(sdDir);
  $('sdUp').onclick = () => {
    if (sdDir === '/sdcard') return;
    const idx = sdDir.lastIndexOf('/');
    sdLoadDir(idx > 7 ? sdDir.slice(0, idx) : '/sdcard');
  };
  $('sdNewDir').onclick = async () => {
    const n = prompt('New folder name (8 chars max):'); if (!n || n.includes('/')) return;
    try { await sdMkdir(sdDir.replace(/\/$/, '') + '/' + n); sdLoadDir(sdDir); }
    catch (e) { toast(friendly(e), true); }
  };
  $('sdNewFile').onclick = () => {
    const n = prompt('New file name (8.3 max, e.g. NOTES.TXT):'); if (!n || n.includes('/')) return;
    sdCurFile = sdDir.replace(/\/$/, '') + '/' + n;
    sdCurBytes = new Uint8Array(0);
    $('sdBrowser').classList.add('hide'); $('sdView').classList.remove('hide');
    $('sdViewPath').textContent = sdCurFile;
    ['sdImg', 'sdAud', 'sdSetWf'].forEach(id => $(id).classList.add('hide'));
    $('sdEditor').value = '';
    $('sdTextWrap').classList.remove('hide');
  };
  $('sdSaveText').onclick = async () => {
    if (!sdCurFile) return;
    const b = $('sdSaveText'); busyBtn(b, true);
    try {
      const u8 = new TextEncoder().encode($('sdEditor').value);
      await sdUploadBytes(sdCurFile, u8, false);
      sdCurBytes = u8;
      toast('Saved to SD card');
    } catch (e) { toast(friendly(e), true); }
    busyBtn(b, false);
  };
  $('sdDl').onclick = () => {
    if (!sdCurBytes || !sdCurFile) return;
    saveBlob(new Blob([sdCurBytes]), sdCurFile.split('/').pop());
  };
  $('sdSetWf').onclick = () => {
    if (!sdObjUrl) return;
    const u = sdObjUrl; sdObjUrl = null;
    closeSheets(); openSheet('shFace'); loadWfSource(u, true);
  };
  $('sdUpBtn').onclick = () => $('sdUpInput').click();
  $('sdUpInput').onchange = async e => {
    const f = e.target.files[0]; if (!f) return;
    e.target.value = '';
    try {
      const u8 = new Uint8Array(await f.arrayBuffer());
      const path = sdDir.replace(/\/$/, '') + '/' + f.name;
      await sdUploadBytes(path, u8, false, (p, t) => sdProgress(p, t));
      sdProgress(null);
      toast('Uploaded ' + f.name);
      sdLoadDir(sdDir);
    } catch (err) { sdProgress(null); toast(friendly(err), true); }
  };
}
