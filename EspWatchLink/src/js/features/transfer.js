// File transfer primitives over the best available link (Wi-Fi when reachable, otherwise Bluetooth).
// Used by the watch-face studio, the SD explorer and the clock-style editor.

import { CH_CMD } from '../config.js';
import { S } from '../state.js';
import { fmtBytes, msg } from '../util.js';
import { log } from '../ui.js';
import { render } from '../render.js';
import { http, xhrXfer, logSpeed } from '../http.js';
import { send, bleOp, xferHost } from '../transport.js';
import { bleBus, nextLsSeq } from '../ble-data.js';

/** progFn(percent, text) is optional everywhere. */
export async function sdUploadBytes(path, u8, isWf, progFn) {
  const t0 = performance.now(), xh = xferHost();
  if (xh) {
    const ep = isWf ? '/api/watchface' : ('/api/sd/file?path=' + encodeURIComponent(path));
    progFn && progFn(0, 'Uploading over Wi-Fi...');
    try {
      await xhrXfer(xh, ep, {
        method: 'POST', body: u8, timeout: 30000 + Math.round(u8.length / 8),
        onProgress: (l, t) => progFn && progFn(Math.round(l / t * 100), fmtBytes(l) + ' / ' + fmtBytes(t) + ' (Wi-Fi)')
      });
      progFn && progFn(100, 'Done');
      logSpeed('Upload', u8.length, t0, 'Wi-Fi ' + xh);
      return;
    } catch (e) {
      if (S.state !== 'ble') throw e;               // on a pure Wi-Fi link there is no fallback
      log('Wi-Fi upload failed (' + msg(e) + '), using Bluetooth'); S.lan = 'fail'; render();
    }
  }
  if (S.state !== 'ble') throw new Error('Not connected');
  await bleOp({ cmd: 'sd_put_start', path, size: u8.length, wf: !!isWf }, 6000);
  const CHUNK = 180;
  for (let off = 0; off < u8.length; off += CHUNK) {
    const part = u8.subarray(off, Math.min(off + CHUNK, u8.length));
    const pkt = new Uint8Array(5 + part.length);
    pkt[0] = 0x02;
    pkt[1] = off & 0xFF; pkt[2] = (off >> 8) & 0xFF; pkt[3] = (off >> 16) & 0xFF; pkt[4] = (off >> 24) & 0xFF;
    pkt.set(part, 5);
    await S.be.writeBytes(S.dev.id, CH_CMD, pkt);
    progFn && progFn(Math.round(((off + part.length) / u8.length) * 100), `${off + part.length} / ${u8.length} B`);
  }
  await bleOp({ cmd: 'sd_put_end' }, 10000);
  logSpeed('Upload', u8.length, t0, 'Bluetooth');
}

export async function sdDownloadBytes(path, progFn) {
  const xh = xferHost();
  if (xh) {
    const t0 = performance.now();
    progFn && progFn(0, 'Downloading over Wi-Fi...');
    const u8 = await xhrXfer(xh, '/api/sd/file?path=' + encodeURIComponent(path), {
      down: true, timeout: 120000,
      onProgress: (l, t) => progFn && progFn(t ? Math.round(l / t * 100) : 50, fmtBytes(l) + (t ? ' / ' + fmtBytes(t) : '') + ' (Wi-Fi)')
    });
    logSpeed('Download', u8.length, t0, 'Wi-Fi ' + xh);
    return u8;
  }
  return new Promise((res, rej) => {
    let buf = null, got = 0, total = 0;
    const t = setTimeout(() => { bleBus.get = null; send({ cmd: 'sd_get_abort' }).catch(() => {}); rej(new Error('Download timed out')); }, 60000);
    bleBus.get = {
      onHead(sz) { total = sz; buf = new Uint8Array(sz); progFn && progFn(0, `0 / ${fmtBytes(sz)}`); },
      onChunk(off, part) {
        if (!buf) return;
        buf.set(part, off);
        got += part.length;
        progFn && progFn(total ? Math.round((got / total) * 100) : 100, `${fmtBytes(got)} / ${fmtBytes(total)}`);
      },
      onEnd() { clearTimeout(t); bleBus.get = null; res(buf || new Uint8Array(0)); },
      rej(e) { clearTimeout(t); bleBus.get = null; rej(e); }
    };
    send({ cmd: 'sd_get', path }).catch(e => { clearTimeout(t); bleBus.get = null; rej(e); });
  });
}

/** Directory listing -> { mounted, items:[{name,dir,size}] } */
export async function sdList(path) {
  if (S.state === 'ble') {
    const seq = nextLsSeq();
    return new Promise((res, rej) => {
      const t = setTimeout(() => { if (bleBus.ls && bleBus.ls.seq === seq) { bleBus.ls = null; rej(new Error('Directory list timed out')); } }, 12000);
      bleBus.ls = { seq, items: new Map(), res: v => { clearTimeout(t); res(v); }, rej: e => { clearTimeout(t); rej(e); } };
      send({ cmd: 'sd_ls', path, seq }).catch(e => { clearTimeout(t); if (bleBus.ls && bleBus.ls.seq === seq) bleBus.ls = null; rej(e); });
    });
  }
  return http(S.host, '/api/sd/ls?path=' + encodeURIComponent(path), { timeout: 8000 });
}

export async function sdMkdir(path) {
  if (S.state === 'ble') await bleOp({ cmd: 'sd_mkdir', path }, 6000);
  else await http(S.host, '/api/sd/mkdir', { method: 'POST', body: JSON.stringify({ path }) });
}
