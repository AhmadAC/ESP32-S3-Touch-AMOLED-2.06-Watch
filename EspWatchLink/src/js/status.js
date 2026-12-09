// Watch status handling: merge incoming status, remember key/ip, probe Wi-Fi reachability.

import { S } from './state.js';
import { store } from './store.js';
import { on } from './events.js';
import { http } from './http.js';
import { log } from './ui.js';
import { render, wifiLabel, wifiOk } from './render.js';

const hooks = [];
/** Register fn(incoming, merged), called on every status update before the screen re-renders. */
export const onStatus = fn => { hooks.push(fn); };

export function applyStatus(st) {
  if (!st || typeof st !== 'object') return;
  S.st = Object.assign({}, S.st || {}, st);
  if (st.key) store.set('key', st.key);
  if (st.mode === 'sta' && st.ip && st.ip !== '0.0.0.0') store.set('ip', st.ip);
  const w = wifiLabel(S.st);
  if (w !== S.lastW) { S.lastW = w; log('Watch Wi-Fi: ' + w + (wifiOk(S.st) ? ' (' + S.st.ssid + ', ' + S.st.ip + ')' : '')); }
  for (const fn of hooks) fn(st, S.st);
  if (S.state === 'ble') {
    if (!wifiOk(S.st)) { S.lan = null; S.lanIp = ''; }
    else if (S.st.ip !== S.lanIp) checkLan();
  }
  render();
}

/** Can this phone actually reach the watch over Wi-Fi? (needed for fast transfers and Wi-Fi auto-connect) */
export async function checkLan() {
  const ip = S.st && S.st.ip;
  if (S.state !== 'ble' || !ip || !wifiOk(S.st)) return;
  S.lanIp = ip; S.lan = 'checking'; render();
  try { await http(ip, '/api/status', { timeout: 3500 }); S.lan = 'ok'; store.set('ip', ip); }
  catch (e) { S.lan = e.locked ? 'locked' : 'fail'; }
  log('Phone to watch over Wi-Fi (' + ip + '): ' + S.lan);
  render();
}

// Wi-Fi progress lines pushed by the watch over the BLE data channel
on('wifi', obj => {
  if (obj.s === 'ok') { S.rssi = obj.rssi; applyStatus({ wifi: 'ok', ssid: obj.ssid, ip: obj.ip, mode: 'sta' }); }
  else if (obj.s === 'failed') applyStatus({ wifi: 'failed', why: obj.why || '' });
  else if (obj.s) applyStatus({ wifi: obj.s });
});
