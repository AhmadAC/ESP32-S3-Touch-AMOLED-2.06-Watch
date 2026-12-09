// Connecting, disconnecting and auto-reconnect over BLE / Wi-Fi / hotspot.

import { CH_STATUS, CH_DATA, AP_HOST } from './config.js';
import { S } from './state.js';
import { store, savedWatchIp } from './store.js';
import { $, msg, friendly } from './util.js';
import { log, toast, busyBtn } from './ui.js';
import { getBackend } from './bridge.js';
import { http, scanSubnet } from './http.js';
import { onDataNotification, resetDataBuffer } from './ble-data.js';
import { send } from './transport.js';
import { render, setState } from './render.js';
import { applyStatus, checkLan } from './status.js';

async function bleConnect(allowPicker) {
  const be = await getBackend();
  if (!be) throw new Error('Bluetooth is not available in this view');
  setState('scanning');
  let dev = store.get('dev', null), connected = false;
  try {
    await be.init();
    const open = async d => { await be.connect(d.id, () => onLost('ble')); connected = true; };
    if (dev) {
      try { await open(dev); }
      catch (e) { log('saved watch: ' + msg(e)); dev = null; if (!allowPicker) throw e; }
    }
    if (!dev) { dev = await be.request(); store.set('dev', dev); await open(dev); }
    log('BLE connected to ' + dev.name);
    const st = JSON.parse(await be.read(dev.id, CH_STATUS, 25000));
    await be.subscribe(dev.id, CH_STATUS, t => { try { applyStatus(JSON.parse(t)); } catch (e) {} }, false);
    try { await be.subscribe(dev.id, CH_DATA, onDataNotification, true); } catch (e) { log('data ch: ' + msg(e)); }
    S.be = be; S.dev = dev; S.host = null; S.st = null; resetDataBuffer();
    applyStatus(st); setState('ble');
    onConnected();
  } catch (e) {
    if (connected) { try { await be.disconnect(dev.id); } catch (x) {} }
    setState('none'); throw e;
  }
}

async function lanConnect(onlyHost, deep) {
  const hosts = onlyHost ? [onlyHost] : [...new Set([store.get('manualIp', ''), store.get('ip', ''), AP_HOST].filter(Boolean))];
  if (!hosts.length) throw new Error('No saved watch IP');
  let locked = false;
  const probes = hosts.map(h => http(h, '/api/status', { timeout: 2200 }).then(st => ({ h, st }), e => { if (e.locked) locked = true; throw e; }));
  let hit = null;
  try { hit = await Promise.any(probes); } catch (e) {}
  if (!hit && deep && !onlyHost) {
    const base = store.get('manualIp', '') || store.get('ip', '');
    if (base) hit = await scanSubnet(base);
  }
  if (!hit) {
    if (locked) throw new Error('Watch found on Wi-Fi, but not paired yet. Connect via Bluetooth once.');
    throw new Error('Watch not reachable on Wi-Fi');
  }
  S.host = hit.h; S.dev = null; S.st = null; S.fails = 0;
  if (hit.h !== AP_HOST) store.set('ip', hit.h);
  log('HTTP link ' + hit.h);
  applyStatus(hit.st); setState(hit.h === AP_HOST ? 'ap' : 'lan');
  clearInterval(S.poll);
  S.poll = setInterval(async () => {
    try { applyStatus(await http(S.host, '/api/status')); S.fails = 0; }
    catch (e) { if (++S.fails >= 2) onLost(S.state); }
  }, 5000);
  onConnected();
}

function onConnected() {
  S.lanIp = ''; if (S.state === 'ble') checkLan();
  if (store.get('autoTime', true)) {
    send({ cmd: 'time', epoch: Math.floor(Date.now() / 1000), tz: new Date().getTimezoneOffset() })
      .then(() => log('Auto time sync sent'))
      .catch(e => log('Auto time sync failed: ' + msg(e)));
  }
}

function onLost(kind) {
  if (S.state !== kind) return;
  clearInterval(S.poll); S.poll = null;
  if (kind === 'ble' && S.be && S.be.cleanup) S.be.cleanup();
  log('Link lost: ' + kind);
  setState('none');
  if (store.get('auto', true) && !S.manual) setTimeout(autoConnect, 2500);
}

export async function disconnectAll() {
  S.manual = true; clearInterval(S.poll); S.poll = null;
  if (S.state === 'ble' && S.be && S.dev) { try { await S.be.disconnect(S.dev.id); } catch (e) {} }
  S.st = null; setState('none');
}

export async function autoConnect() {
  if (S.busy || S.state !== 'none' || S.manual) return;
  S.busy = true; render();
  try {
    const order = store.get('order', 'ble') === 'wifi' ? ['lan', 'ble'] : ['ble', 'lan'];
    for (const step of order) {
      if (S.manual) break;
      try {
        if (step === 'ble') { if (!store.get('dev')) continue; await bleConnect(false); }
        else { if (!savedWatchIp() || !store.get('key', '')) continue; await lanConnect(null, true); }
        return;
      } catch (e) { log('auto ' + step + ': ' + friendly(e)); if (S.state !== 'none') setState('none'); }
    }
  } finally { S.busy = false; render(); }
}

async function tapMain() {
  if (S.state === 'ble' || S.state === 'lan' || S.state === 'ap') return disconnectAll();
  S.manual = false; S.busy = true; render();
  try { await bleConnect(true); }
  catch (e) {
    log('BLE: ' + msg(e));
    try { await lanConnect(null, true); toast('Connected over Wi-Fi'); }
    catch (e2) { toast(friendly(e) === 'Cancelled' ? 'Cancelled' : friendly(e), true); }
  } finally { S.busy = false; render(); }
}

/** Used by the hotspot sheet: BLE is dropped and the HTTP link opened on the watch's own AP. */
export async function connectHotspot() {
  if (S.state === 'ble') await disconnectAll();
  S.manual = false;
  await lanConnect(AP_HOST, false);
}

/** Used by Settings -> Find IP. */
export const findWatchOnLan = () => lanConnect(null, true);

export function initConnection() {
  $('btnMain').onclick = tapMain;
  $('btnWifiQuick').onclick = async () => {
    const b = $('btnWifiQuick'); busyBtn(b, true); S.manual = false;
    try { await lanConnect(null, true); toast('Connected over Wi-Fi'); }
    catch (e) { toast(friendly(e), true); }
    busyBtn(b, false);
  };
  document.addEventListener('visibilitychange', () => { if (!document.hidden && store.get('auto', true)) autoConnect(); });
}
