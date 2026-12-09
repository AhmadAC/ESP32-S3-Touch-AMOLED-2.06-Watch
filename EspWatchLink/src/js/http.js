// HTTP transport to the watch (port 8080, header X-Link-Key) + XHR for big transfers + subnet scan.

import { PORT } from './config.js';
import { store } from './store.js';
import { fmtBytes } from './util.js';
import { log } from './ui.js';

export async function http(host, path, opt) {
  opt = opt || {};
  const ctl = new AbortController(), t = setTimeout(() => ctl.abort(), opt.timeout || 3500);
  try {
    const hdr = Object.assign({ 'X-Link-Key': store.get('key', '') }, opt.raw ? {} : { 'Content-Type': 'application/json' });
    const r = await fetch('http://' + host + ':' + PORT + path, {
      method: opt.method || 'GET', body: opt.body, signal: ctl.signal, cache: 'no-store', headers: hdr
    });
    if (opt.blob) {
      if (r.status === 401) { const err = new Error('locked'); err.locked = true; throw err; }
      if (!r.ok) throw new Error('HTTP ' + r.status);
      return new Uint8Array(await r.arrayBuffer());
    }
    let j = null; try { j = await r.json(); } catch (e) {}
    if (r.status === 401) { const err = new Error('locked'); err.locked = true; throw err; }
    if (!r.ok) throw new Error((j && j.error) || ('HTTP ' + r.status));
    return j;
  } catch (e) { if (e.name === 'AbortError') throw new Error('timeout'); throw e; }
  finally { clearTimeout(t); }
}

export async function probeHost(h, ms) {
  try { return { h, st: await http(h, '/api/status', { timeout: ms || 2200 }) }; }
  catch (e) { if (e.locked) throw e; return null; }
}

export async function scanSubnet(baseIp) {
  const m = /^(\d+\.\d+\.\d+)\.(\d+)$/.exec(baseIp || '');
  if (!m) return null;
  log('Scanning ' + m[1] + '.x for watch...');
  const ips = [];
  for (let i = 1; i < 255; i++) ips.push(m[1] + '.' + i);
  for (let i = 0; i < ips.length; i += 32) {
    const res = await Promise.all(ips.slice(i, i + 32).map(h => probeHost(h, 900).catch(() => null)));
    const hit = res.find(Boolean);
    if (hit) return hit;
  }
  return null;
}

/** XHR so we get real upload/download progress. */
export function xhrXfer(host, path, o) {
  return new Promise((res, rej) => {
    const x = new XMLHttpRequest();
    x.open(o.method || 'GET', 'http://' + host + ':' + PORT + path);
    x.setRequestHeader('X-Link-Key', store.get('key', ''));
    if (o.down) x.responseType = 'arraybuffer';
    x.timeout = o.timeout || 30000;
    const prog = e => { if (o.onProgress && e.lengthComputable) o.onProgress(e.loaded, e.total); };
    if (o.down) x.onprogress = prog; else x.upload.onprogress = prog;
    x.onload = () => {
      if (x.status === 401) { const err = new Error('locked'); err.locked = true; return rej(err); }
      if (x.status < 200 || x.status >= 300) {
        let m = 'HTTP ' + x.status;
        try { if (!o.down) m = JSON.parse(x.responseText).error || m; } catch (e) {}
        return rej(new Error(m));
      }
      res(o.down ? new Uint8Array(x.response) : null);
    };
    x.onerror = () => rej(new Error('Wi-Fi transfer failed'));
    x.ontimeout = () => rej(new Error('timeout'));
    x.send(o.body || null);
  });
}

export function logSpeed(what, bytes, t0, via) {
  const s = Math.max((performance.now() - t0) / 1000, 0.001);
  log(what + ': ' + fmtBytes(bytes) + ' in ' + s.toFixed(1) + ' s = ' + Math.round(bytes / 1024 / s) + ' KB/s via ' + via);
}
