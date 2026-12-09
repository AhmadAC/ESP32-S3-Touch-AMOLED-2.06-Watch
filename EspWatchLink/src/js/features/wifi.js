// Wi-Fi sheet: scan networks, send credentials, follow the join progress.

import { CH_STATUS } from '../config.js';
import { S } from '../state.js';
import { store } from '../store.js';
import { $, esc, svgIcon, friendly } from '../util.js';
import { toast, busyBtn, openSheet, action, log } from '../ui.js';
import { send } from '../transport.js';
import { http } from '../http.js';
import { bleBus } from '../ble-data.js';
import { applyStatus, checkLan, onStatus } from '../status.js';
import { wifiOk, wifiLabel } from '../render.js';

function setJoinStat(text, kind) { const e = $('fStat'); e.textContent = text || ''; e.className = 'jstat' + (kind ? ' ' + kind : ''); }

function joinStart(ssid) {
  joinStop();
  S.join = {
    ssid, t0: Date.now(),
    legacy: !!(S.st && !S.st.wifi && wifiOk(S.st) && S.st.ssid === ssid),   // old firmware still reports the previous join until it drops
    t: setTimeout(() => joinDone(false, 'No answer yet. Check the password, and that the network is 2.4 GHz (the watch cannot use 5 GHz).'), 30000),
    poll: setInterval(async () => {
      try {
        if (S.state === 'ble') applyStatus(JSON.parse(await S.be.read(S.dev.id, CH_STATUS)));
        else if (S.host) applyStatus(await http(S.host, '/api/status', { timeout: 2500 }));
      } catch (e) {}
    }, 2500)
  };
  setJoinStat('Watch is joining ' + ssid + '...');
}
function joinStop() { if (S.join) { clearTimeout(S.join.t); clearInterval(S.join.poll); S.join = null; } }
function joinDone(ok, text) {
  joinStop(); setJoinStat(text, ok ? 'ok' : 'bad'); toast(text, !ok); log('Wi-Fi: ' + text);
  if (ok) checkLan();
}

function renderScanList(nets) {
  const box = $('wScanList');
  box.classList.remove('hide'); box.innerHTML = '';
  if (!nets || !nets.length) { box.innerHTML = '<div class="sd-meta">No networks found</div>'; return; }
  for (const n of nets) {
    const b = document.createElement('button');
    b.type = 'button'; b.className = 'scan-it';
    b.innerHTML = `<span>${esc(n.ssid)}</span><span class="sd-meta inline">${n.sec ? svgIcon('ic-lock', 'sm') : 'Open'} ${n.rssi} dBm · ch ${n.ch}</span>`;
    b.onclick = () => { $('fSsid').value = n.ssid; $('fPass').focus(); };
    box.appendChild(b);
  }
}

export function initWifi() {
  // Called on every status update: watch for the network the user just asked the watch to join.
  onStatus((incoming, merged) => {
    if (!S.join) return;
    if (incoming.wifi === 'failed') joinDone(false, merged.why || 'Could not join ' + S.join.ssid);
    else if (wifiOk(merged) && merged.ssid === S.join.ssid && !(S.join.legacy && Date.now() - S.join.t0 < 4000)) joinDone(true, 'Watch joined ' + merged.ssid + ' (' + merged.ip + ')');
  });

  $('wScanBtn').onclick = async () => {
    const b = $('wScanBtn'); busyBtn(b, true);
    try {
      let nets;
      if (S.state === 'ble') {
        nets = await new Promise((res, rej) => {
          const t = setTimeout(() => { bleBus.scan = null; rej(new Error('Wi-Fi scan timed out')); }, 15000);
          bleBus.scan = { items: [], res: v => { clearTimeout(t); res(v); }, rej: e => { clearTimeout(t); rej(e); } };
          send({ cmd: 'wifi_scan' }).catch(e => { clearTimeout(t); bleBus.scan = null; rej(e); });
        });
      } else {
        const r = await http(S.host, '/api/wifi/scan', { timeout: 15000 });
        nets = r.nets || [];
      }
      renderScanList(nets);
    } catch (e) { toast(friendly(e), true); }
    busyBtn(b, false);
  };

  $('aWifi').onclick = () => {
    if (!S.join) setJoinStat(S.st ? 'Watch Wi-Fi: ' + wifiLabel(S.st) + (wifiOk(S.st) ? ' - ' + S.st.ssid : '') : '', wifiOk(S.st) ? 'ok' : '');
    const w = store.get('wifi', {}); $('fSsid').value = w.ssid || (S.st && S.st.ssid) || '';
    $('fPass').value = w.pass || ''; $('fId').value = w.identity || '';
    $('fPass').type = 'password'; $('fShow').textContent = 'Show'; openSheet('shWifi');
  };
  $('fShow').onclick = () => { const p = $('fPass'); const show = p.type === 'password'; p.type = show ? 'text' : 'password'; $('fShow').textContent = show ? 'Hide' : 'Show'; };
  $('fSend').onclick = async () => {
    const ssid = $('fSsid').value.trim(); if (!ssid) return toast('Enter the network name', true);
    const w = { ssid, pass: $('fPass').value, identity: $('fId').value.trim() };
    store.set('wifi', w); busyBtn($('fSend'), true);
    await action(async () => { await send({ cmd: 'wifi', ssid: w.ssid, pass: w.pass, identity: w.identity }); joinStart(w.ssid); }, '');
    busyBtn($('fSend'), false);
  };
}
