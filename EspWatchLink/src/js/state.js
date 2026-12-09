// The one shared mutable state object. Everything that changes at runtime lives here.
//   state : 'none' | 'scanning' | 'ble' | 'lan' | 'ap'

export const S = {
  state: 'none', be: null, dev: null, host: null, st: null,
  busy: false, manual: false, poll: null, fails: 0,
  lan: null, lanIp: '', join: null, lastW: undefined, rssi: undefined
};

export const isLive = () => S.state === 'ble' || S.state === 'lan' || S.state === 'ap';
