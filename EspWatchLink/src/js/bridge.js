// BLE backends. Picks, in order: direct Capacitor plugin, launcher postMessage bridge, Web Bluetooth.
// Every backend exposes the same interface: init/request/connect/disconnect/read/write/writeBytes/subscribe/cleanup.

import { SVC, CH_STATUS, CH_CMD, CH_DATA } from './config.js';
import { hexToBytes, hexToStr, bytesToHex, strToHex, msg } from './util.js';
import { log } from './ui.js';

/* ---------- launcher postMessage bridge ---------- */
const pending = new Map(), cbs = new Map();
let callSeq = 0, cbSeq = 0;

window.addEventListener('message', e => {
  const d = e.data; if (!d) return;
  if (d.__wlcapr) { const p = pending.get(d.id); if (p) { pending.delete(d.id); d.error ? p.rej(new Error(d.error)) : p.res(d); } }
  else if (d.__wlcb) { const f = cbs.get(d.cb); if (f) f.apply(null, d.args || []); }
});

function bridgeCall(op, payload, timeout) {
  return new Promise((res, rej) => {
    const id = ++callSeq;
    const t = setTimeout(() => { pending.delete(id); rej(new Error('Launcher bridge timed out')); }, timeout || 30000);
    pending.set(id, { res: v => { clearTimeout(t); res(v); }, rej: x => { clearTimeout(t); rej(x); } });
    try { window.parent.postMessage(Object.assign({ __wlcap: 1, id, op }, payload), '*'); }
    catch (e) { clearTimeout(t); pending.delete(id); rej(e); }
  });
}

/* ---------- Capacitor BluetoothLe (direct or through the bridge) ---------- */
function capBackend(call, listen) {
  let inited = false; const subs = [];
  return {
    name: 'capacitor',
    async init() { if (inited) return; await call('initialize', { androidNeverForLocation: true }); inited = true; },
    async request() { const d = await call('requestDevice', { services: [SVC] }); return { id: d.deviceId, name: d.name || 'EspWatch' }; },
    async cleanup() { for (const h of subs.splice(0)) { try { await h.remove(); } catch (e) {} } },
    async connect(id, onDisc) {
      await this.cleanup();
      const h = await listen('disconnected|' + id, onDisc); subs.push(h);
      try { await call('getDevices', { deviceIds: [id] }); } catch (e) {}   // lets iOS find a saved watch without a new scan
      try { await call('connect', { deviceId: id, timeout: 10000 }); }
      catch (e) { await this.cleanup(); throw e; }
    },
    async disconnect(id) {
      await this.cleanup();
      try { await call('disconnect', { deviceId: id }); } catch (e) {}
    },
    async read(id, chr, timeout) { const r = await call('read', { deviceId: id, service: SVC, characteristic: chr, timeout: timeout || 8000 }); return hexToStr(r.value); },
    async write(id, chr, s) { await call('write', { deviceId: id, service: SVC, characteristic: chr, value: strToHex(s), timeout: 8000 }); },
    async writeBytes(id, chr, u8) { await call('write', { deviceId: id, service: SVC, characteristic: chr, value: bytesToHex(u8), timeout: 8000 }); },
    async subscribe(id, chr, cb, raw) {
      subs.push(await listen('notification|' + id + '|' + SVC + '|' + chr, ev => {
        const val = ev && ev.value;
        cb(raw ? hexToBytes(val) : hexToStr(val));
      }));
      await call('startNotifications', { deviceId: id, service: SVC, characteristic: chr });
    }
  };
}

/* ---------- Web Bluetooth (desktop Chrome / Android) ---------- */
function webBackend() {
  let dev, srv, ch = {};
  const dec = v => new TextDecoder().decode(v);
  return {
    name: 'web',
    async init() {},
    async request() { dev = await navigator.bluetooth.requestDevice({ filters: [{ services: [SVC] }] }); return { id: dev.id, name: dev.name || 'EspWatch' }; },
    async cleanup() {},
    async connect(id, onDisc) {
      if (!dev) throw new Error('Pick the watch first');
      dev.addEventListener('gattserverdisconnected', onDisc);
      srv = await dev.gatt.connect(); const s = await srv.getPrimaryService(SVC);
      ch[CH_STATUS] = await s.getCharacteristic(CH_STATUS); ch[CH_CMD] = await s.getCharacteristic(CH_CMD);
      try { ch[CH_DATA] = await s.getCharacteristic(CH_DATA); } catch (e) {}
    },
    async disconnect() { try { dev && dev.gatt.disconnect(); } catch (e) {} },
    async read(id, c) { return dec(await ch[c].readValue()); },
    async write(id, c, s) { await ch[c].writeValueWithResponse(new TextEncoder().encode(s)); },
    async writeBytes(id, c, u8) { await ch[c].writeValueWithResponse(u8); },
    async subscribe(id, c, cb, raw) {
      if (!ch[c]) return;
      await ch[c].startNotifications();
      ch[c].addEventListener('characteristicvaluechanged', e => {
        const v = e.target.value;
        cb(raw ? new Uint8Array(v.buffer, v.byteOffset, v.byteLength) : dec(v));
      });
    }
  };
}

let backendP = null;
export function getBackend() {
  if (backendP) return backendP;
  backendP = (async () => {
    let p = null;
    try { const c = window.Capacitor; p = window.BluetoothLe || (c && c.Plugins && c.Plugins.BluetoothLe) || null; } catch (e) {}
    if (!p) { try { p = window.parent.Capacitor.Plugins.BluetoothLe || window.parent.BluetoothLe || null; } catch (e) {} }
    if (p) { log('BLE: direct plugin'); return capBackend((m, o) => p[m](o), (n, cb) => p.addListener(n, cb)); }
    if (window.parent && window.parent !== window) {
      try {
        const r = await bridgeCall('ping', {}, 1500);
        if (r.has && r.has.BluetoothLe) {
          log('BLE: launcher bridge');
          return capBackend(
            async (m, o) => (await bridgeCall('call', { plugin: 'BluetoothLe', method: m, args: [o] })).result,
            async (n, cb) => {
              const id = ++cbSeq; cbs.set(id, cb);
              const h = (await bridgeCall('call', { plugin: 'BluetoothLe', method: 'addListener', args: [n, { __cb: id }] })).result;
              return { remove: async () => { cbs.delete(id); if (h && h.__handle) await bridgeCall('handleRemove', { handle: h.__handle }); } };
            });
        }
      } catch (e) { log('bridge ping: ' + msg(e)); }
    }
    if (navigator.bluetooth) { log('BLE: Web Bluetooth'); return webBackend(); }
    return null;
  })();
  return backendP;
}
