// Generic UI plumbing: log, toast, busy buttons, bottom sheets.

import { $, friendly, msg } from './util.js';

const logLines = [];
export function log(s) {
  logLines.push(new Date().toTimeString().slice(0, 8) + '  ' + s);
  if (logLines.length > 120) logLines.shift();
  const el = $('log');
  if (el) el.textContent = logLines.join('\n');
}

let toastT;
export function toast(s, bad) {
  const t = $('toast'); t.textContent = s; t.className = 'toast show' + (bad ? ' bad' : '');
  clearTimeout(toastT); toastT = setTimeout(() => t.classList.remove('show'), 3200);
}

export function busyBtn(btn, on) { btn.classList.toggle('busy', on); btn.disabled = on; }

/** Run an async action; toast the result or the error. */
export async function action(fn, okMsg) {
  try { await fn(); if (okMsg) toast(okMsg); }
  catch (e) { toast(friendly(e), true); log('ERR ' + msg(e)); }
}

export function openSheet(id) { $('scrim').classList.add('open'); $(id).classList.add('open'); }
export function closeSheets() {
  $('scrim').classList.remove('open');
  document.querySelectorAll('.sheet').forEach(s => s.classList.remove('open'));
}
export function initSheets() {
  $('scrim').onclick = closeSheets;
  document.querySelectorAll('[data-close]').forEach(b => b.onclick = closeSheets);
}
