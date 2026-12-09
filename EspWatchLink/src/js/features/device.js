// Small device actions: time sync, status refresh, hotspot sheet, app settings sheet.

import { CH_STATUS } from '../config.js';
import { S } from '../state.js';
import { store, savedWatchIp } from '../store.js';
import { $, friendly } from '../util.js';
import { toast, busyBtn, openSheet, closeSheets, action } from '../ui.js';
import { send } from '../transport.js';
import { http } from '../http.js';
import { render } from '../render.js';
import { applyStatus, checkLan } from '../status.js';
import { disconnectAll, connectHotspot, findWatchOnLan } from '../connection.js';

export function initDevice() {
  $('aTime').onclick = () => action(() => send({ cmd: 'time', epoch: Math.floor(Date.now() / 1000), tz: new Date().getTimezoneOffset() }), 'Time synced to watch');
  $('aPing').onclick = () => action(async () => {
    if (S.state === 'ble') applyStatus(JSON.parse(await S.be.read(S.dev.id, CH_STATUS)));
    else applyStatus(await http(S.host, '/api/status'));
    S.lanIp = ''; if (S.state === 'ble') await checkLan();
  }, 'Status updated');

  /* hotspot */
  $('aAp').onclick = () => openSheet('shAp');
  $('apStart').onclick = async () => {
    if (S.state === 'none') return toast('Connect over Bluetooth first, or start Hotspot on the watch', true);
    busyBtn($('apStart'), true); await action(() => send({ cmd: 'ap' }), 'Hotspot starting'); busyBtn($('apStart'), false);
  };
  $('apGo').onclick = async () => {
    busyBtn($('apGo'), true);
    try { await connectHotspot(); closeSheets(); toast('Connected over hotspot'); }
    catch (e) { toast(friendly(e) + '. Are you on Smartwatch_AP?', true); }
    busyBtn($('apGo'), false);
  };

  /* settings */
  $('btnSettings').onclick = () => {
    $('sAuto').checked = store.get('auto', true);
    $('sAutoTime').checked = store.get('autoTime', true);
    $('sIp').value = savedWatchIp();
    document.querySelectorAll('#sOrder button').forEach(b => b.classList.toggle('on', b.dataset.v === store.get('order', 'ble')));
    openSheet('shSet');
  };
  $('sAuto').onchange = e => store.set('auto', e.target.checked);
  $('sAutoTime').onchange = e => store.set('autoTime', e.target.checked);
  $('sIp').onchange = e => { const v = e.target.value.trim(); v ? store.set('manualIp', v) : store.del('manualIp'); render(); };
  $('sFind').onclick = async () => {
    if (!store.get('key', '')) return toast('Connect over Bluetooth once first to pair', true);
    const b = $('sFind'); busyBtn(b, true);
    try { await findWatchOnLan(); $('sIp').value = savedWatchIp(); toast('Found watch at ' + savedWatchIp()); }
    catch (e) { toast(friendly(e), true); }
    busyBtn(b, false);
  };
  document.querySelectorAll('#sOrder button').forEach(b => b.onclick = () => {
    store.set('order', b.dataset.v); document.querySelectorAll('#sOrder button').forEach(x => x.classList.toggle('on', x === b));
  });
  $('sForget').onclick = async () => {
    await disconnectAll(); ['dev', 'key', 'ip', 'manualIp'].forEach(k => store.del(k)); S.manual = false; render(); closeSheets(); toast('Watch forgotten');
  };
}
