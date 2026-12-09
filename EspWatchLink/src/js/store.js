// Persistent settings (localStorage with an in-memory fallback for sandboxed views).

const mem = {};

export const store = {
  get(k, d) {
    try { const v = localStorage.getItem('espwatch.' + k); if (v !== null) return JSON.parse(v); } catch (e) {}
    return k in mem ? mem[k] : d;
  },
  set(k, v) { mem[k] = v; try { localStorage.setItem('espwatch.' + k, JSON.stringify(v)); } catch (e) {} },
  del(k) { delete mem[k]; try { localStorage.removeItem('espwatch.' + k); } catch (e) {} }
};

export function savedWatchIp() { return store.get('manualIp', '') || store.get('ip', ''); }
