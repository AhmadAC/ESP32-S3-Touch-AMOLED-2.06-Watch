// Entry point: wire every feature to the page, then try to reconnect.

import { store } from './store.js';
import { log, initSheets } from './ui.js';
import { render } from './render.js';
import { initConnection, autoConnect } from './connection.js';
import { initDevice } from './features/device.js';
import { initWatchface } from './features/watchface.js';
import { initClockStyle } from './features/clockstyle.js';
import { initSdcard } from './features/sdcard.js';
import { initWifi } from './features/wifi.js';

initSheets();
initConnection();
initDevice();
initWatchface();
initClockStyle();
initSdcard();
initWifi();

render();
log('EspWatch Link ready');
if (store.get('auto', true)) setTimeout(autoConnect, 400);
