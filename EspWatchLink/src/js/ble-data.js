// BLE DATA channel parser (WSCAN / SDLS / SDGET / WIFI / OK / ERR lines + binary 0x01 download chunks).
// "bleBus" holds whichever request is currently waiting for an answer.

import { emit } from './events.js';
import { toast } from './ui.js';

let datLineBuf = '', lsSeq = 0;
export const bleBus = { scan: null, ls: null, get: null, op: null };

export const nextLsSeq = () => ++lsSeq;
export const resetDataBuffer = () => { datLineBuf = ''; };

export function onDataNotification(bytes) {
  if (!bytes || !bytes.length) return;
  if (bytes[0] === 0x01 && bytes.length > 5) {
    const off = (bytes[1] | (bytes[2] << 8) | (bytes[3] << 16) | (bytes[4] << 24)) >>> 0;
    if (bleBus.get) bleBus.get.onChunk(off, bytes.subarray(5));
    return;
  }
  datLineBuf += new TextDecoder().decode(bytes);
  const lines = datLineBuf.split('\n');
  datLineBuf = lines.pop() || '';
  for (const raw of lines) {
    const line = raw.trim();
    if (!line) continue;
    const i = line.indexOf(':');
    const tag = i > 0 ? line.slice(0, i) : line;
    let obj = {};
    try { obj = i > 0 ? JSON.parse(line.slice(i + 1)) : {}; } catch (e) {}
    if (tag === 'WSCAN' && bleBus.scan) bleBus.scan.items.push(obj);
    else if (tag === 'WSCANEND' && bleBus.scan) { const s = bleBus.scan; bleBus.scan = null; s.res(s.items); }
    else if (tag === 'SDLS' && bleBus.ls) {
      if (obj.seq === undefined || obj.seq === bleBus.ls.seq) bleBus.ls.items.set(obj.name, obj);
    } else if (tag === 'SDLSEND' && bleBus.ls) {
      if (obj.seq === undefined || obj.seq === bleBus.ls.seq) {
        const l = bleBus.ls; bleBus.ls = null;
        l.res({ mounted: !!obj.mounted, path: obj.path, items: Array.from(l.items.values()) });
      }
    } else if (tag === 'SDGET' && bleBus.get) bleBus.get.onHead(obj.size);
    else if (tag === 'SDGETEND' && bleBus.get) bleBus.get.onEnd(obj.size, obj.crc);
    else if (tag === 'WIFI') emit('wifi', obj);
    else if (tag === 'OK') { if (bleBus.op) { const o = bleBus.op; bleBus.op = null; o.res(obj); } }
    else if (tag === 'ERR') {
      const err = new Error(obj.msg || obj.op || 'Watch error');
      if (obj.op === 'wifi_scan' && bleBus.scan) { const s = bleBus.scan; bleBus.scan = null; s.rej(err); }
      else if (obj.op === 'sd_ls' && bleBus.ls && (obj.seq === undefined || obj.seq === bleBus.ls.seq)) { const l = bleBus.ls; bleBus.ls = null; l.rej(err); }
      else if (obj.op === 'sd_get' && bleBus.get) { const g = bleBus.get; bleBus.get = null; g.rej(err); }
      else if (bleBus.op) { const o = bleBus.op; bleBus.op = null; o.rej(err); }
      else toast(err.message, true);
    }
  }
}
