// Command transport: same JSON command goes over BLE (CH_CMD) or HTTP (/api/cmd), whichever link is up.

import { CH_CMD } from './config.js';
import { S } from './state.js';
import { http } from './http.js';
import { bleBus } from './ble-data.js';

export async function send(cmd) {
  const s = JSON.stringify(cmd);
  if (S.state === 'ble') return S.be.write(S.dev.id, CH_CMD, s);
  if (S.state === 'lan' || S.state === 'ap') return http(S.host, '/api/cmd', { method: 'POST', body: s, timeout: 6000 });
  throw new Error('Not connected');
}

/** BLE request that waits for the watch's OK:/ERR: reply on the data channel. */
export function bleOp(cmd, timeout) {
  return new Promise((res, rej) => {
    const t = setTimeout(() => { bleBus.op = null; rej(new Error('Watch timed out')); }, timeout || 12000);
    bleBus.op = { res: v => { clearTimeout(t); res(v); }, rej: e => { clearTimeout(t); rej(e); } };
    send(cmd).catch(e => { clearTimeout(t); bleBus.op = null; rej(e); });
  });
}

/** Send a command and wait for the watch to confirm it, on whichever link is up. */
export async function command(cmd, timeout) {
  if (S.state === 'ble') return bleOp(cmd, timeout);
  if (S.state === 'lan' || S.state === 'ap') return http(S.host, '/api/cmd', { method: 'POST', body: JSON.stringify(cmd), timeout: timeout || 6000 });
  throw new Error('Not connected');
}

/** Host to use for big transfers, or null when only Bluetooth is available. */
export function xferHost() {
  if (S.state === 'lan' || S.state === 'ap') return S.host;
  if (S.state === 'ble' && S.lan === 'ok' && S.lanIp) return S.lanIp;   // BLE is connected, but Wi-Fi is much faster
  return null;
}
