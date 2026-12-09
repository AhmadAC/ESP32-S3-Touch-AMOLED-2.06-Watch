// Main-screen rendering (hero card, info tiles, chips, buttons). Pure view code driven by S.

import { S } from './state.js';
import { store, savedWatchIp } from './store.js';
import { $ } from './util.js';

export function wifiOk(st) {
  if (!st) return false;
  if (st.wifi) return st.wifi === 'ok';                                      // new firmware
  return st.mode === 'sta' && !!st.ip && st.ip !== '0.0.0.0' && !!st.ssid;   // old firmware: ssid/ip only exist once joined
}

export function wifiLabel(st) {
  if (!st) return '--';
  if (st.mode === 'ap' || st.wifi === 'ap') return 'Hotspot';
  if (st.wifi) return ({ ok: 'Connected', connecting: 'Connecting...', failed: 'Failed', idle: 'No network saved', off: 'Off' })[st.wifi] || '--';
  if (st.mode === 'off') return 'Off';
  return wifiOk(st) ? 'Connected' : 'Not connected';
}

function renderLan(st, info) {
  const el = $('iLan'), hint = $('iLanHint'); hint.classList.add('hide'); el.className = '';
  if (st === 'lan' || st === 'ap') { el.textContent = 'In use'; el.className = 'okc'; return; }
  if (!wifiOk(info)) { el.textContent = 'Watch is not on Wi-Fi'; return; }
  const ip = info.ip || '';
  if (S.lan === 'ok') { el.textContent = 'Reachable at ' + ip; el.className = 'okc'; }
  else if (S.lan === 'checking') el.textContent = 'Checking...';
  else if (S.lan === 'locked') { el.textContent = 'Not paired for Wi-Fi'; el.className = 'badc'; hint.textContent = 'Connect over Bluetooth once so the phone gets the watch key.'; hint.classList.remove('hide'); }
  else if (S.lan === 'fail') {
    el.textContent = 'Not reachable'; el.className = 'badc';
    hint.textContent = 'Watch joined Wi-Fi, but this iPhone cannot reach ' + ip + '. Use the same Wi-Fi (not guest/isolated), and allow Local Network for the launcher in iOS Settings.';
    hint.classList.remove('hide');
  } else el.textContent = 'Not checked yet';
}

export function render() {
  const st = S.state, info = S.st, savedIp = savedWatchIp();
  $('app').dataset.state = st;
  const on = (id, v, warn) => { $(id).className = 'chip' + (v ? ' on' : '') + (v && warn ? ' warn' : ''); };
  on('chBle', st === 'ble'); on('chLan', st === 'lan'); on('chAp', st === 'ap', true);

  const T = {
    none: ['Not connected', store.get('dev') ? 'Tap to reconnect to ' + store.get('dev').name : (savedIp ? 'Saved IP: ' + savedIp : 'Tap connect to find your watch')],
    scanning: ['Looking for your watch', 'Keep it close and awake'],
    ble: ['Connected', 'Bluetooth' + (S.lan === 'ok' ? ' - Wi-Fi link ready' : '')],
    lan: ['Connected', 'Wi-Fi at ' + (S.host || '')],
    ap: ['Connected', 'Watch hotspot']
  }[st];
  $('stateTitle').textContent = T[0]; $('stateSub').textContent = T[1];

  const live = st === 'ble' || st === 'lan' || st === 'ap';
  $('info').classList.toggle('hide', !live || !info);
  $('wface').textContent = live && info && info.bat >= 0 ? info.bat + '%' : '--';
  $('wsub').textContent = live ? (info && info.chg ? 'CHARGING' : 'BATTERY') : (st === 'scanning' ? 'SEARCHING' : 'NO LINK');
  if (info) {
    $('iBat').textContent = info.bat >= 0 ? info.bat + '%' : '--';
    $('chgIc').classList.toggle('hide', !info.chg);
    $('iMode').textContent = wifiLabel(info);
    $('iMode').className = wifiOk(info) ? 'okc' : (info.wifi === 'failed' ? 'badc' : '');
    renderLan(st, info);
    $('iSsid').textContent = info.ssid || '--';
    $('iIp').textContent = info.ip || savedIp || '--';
  }
  const m = $('btnMain');
  m.classList.toggle('busy', S.busy || st === 'scanning');
  m.classList.toggle('ghost', live);
  $('btnMainTxt').textContent = live ? 'Disconnect' : (st === 'scanning' ? 'Searching...' : 'Connect watch');
  m.disabled = st === 'scanning';

  $('btnWifiQuick').classList.toggle('hide', live || !savedIp || !store.get('key', ''));
  // Clock style (aClock) is deliberately not here: it can be designed offline and applied once connected.
  ['aFace', 'aFiles', 'aTime', 'aWifi', 'aPing'].forEach(id => { $(id).disabled = !live; });
}

export function setState(s) { S.state = s; render(); }
