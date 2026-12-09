// Tiny pub/sub. Lets low-level modules (BLE parser) notify high-level ones (status) without importing them.

const handlers = new Map();

export function on(name, fn) {
  if (!handlers.has(name)) handlers.set(name, []);
  handlers.get(name).push(fn);
}
export function emit(name, ...args) {
  for (const fn of handlers.get(name) || []) fn(...args);
}
