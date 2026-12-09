#!/usr/bin/env node
// Bundles src/ into ONE self-contained EspWatchLink.html (what the launcher loads).
//   node scripts/build.mjs            -> writes ../EspWatchLink.html
//   node scripts/build.mjs --out x.html
//
// No dependencies. Supported module syntax (the build fails loudly on anything else):
//   import { a, b as c } from './x.js';     import './side-effect.js';
//   export function f() {}   export async function f() {}   export const x = ...;   export class C {}
// Not supported: default exports, `export { a }` lists, `export let/var`, `import * as`, import cycles, dynamic import().

import { readFileSync, writeFileSync, existsSync } from 'node:fs';
import { dirname, join, posix, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const ROOT = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const SRC = join(ROOT, 'src');
const argOut = process.argv.indexOf('--out');
const OUT = argOut > 0 ? resolve(process.argv[argOut + 1]) : join(ROOT, 'EspWatchLink.html');
const ASSETS = ['fonts/ARIALNB.TTF'];

const fail = m => { console.error('build error: ' + m); process.exit(1); };

/* ---------- module graph ---------- */
const mods = new Map();      // id -> { code, deps:[ids] }
const order = [];
const visiting = new Set();

const IMPORT_NAMED = /^import\s*\{([^}]*)\}\s*from\s*(['"])(\.{1,2}\/[^'"]+)\2\s*;?[ \t]*$/gm;
const IMPORT_BARE  = /^import\s*(['"])(\.{1,2}\/[^'"]+)\1\s*;?[ \t]*$/gm;

function load(id, from) {
  if (mods.has(id)) return;
  if (visiting.has(id)) fail(`import cycle: ${[...visiting, id].join(' -> ')}`);
  const file = join(SRC, 'js', id);
  if (!existsSync(file)) fail(`${from} imports missing module ${id}`);
  visiting.add(id);
  let code = readFileSync(file, 'utf8');
  const deps = [];
  const dir = posix.dirname(id);
  const res = spec => posix.normalize(posix.join(dir, spec));

  if (/^export\s+default\b/m.test(code)) fail(`${id}: default exports are not supported`);
  if (/^export\s*\{/m.test(code)) fail(`${id}: use "export function/const" instead of export lists`);
  if (/^export\s+(let|var)\b/m.test(code)) fail(`${id}: export let/var would lose live bindings; export a function or const`);
  if (/^import\s+\*\s+as\b/m.test(code) || /^import\s+\w+\s*(,|from)/m.test(code)) fail(`${id}: only named imports are supported`);
  if (/\bimport\s*\(/.test(code)) fail(`${id}: dynamic import() is not supported`);

  const imports = [];   // [{ dep, name }] checked against the target's exports once everything is loaded
  code = code.replace(IMPORT_NAMED, (_, names, _q, spec) => {
    const dep = res(spec); deps.push(dep);
    const parts = names.split(',').map(s => s.trim()).filter(Boolean)
      .map(s => { const m = /^([\w$]+)\s+as\s+([\w$]+)$/.exec(s); if (m) { imports.push({ dep, name: m[1] }); return `${m[1]}: ${m[2]}`; } imports.push({ dep, name: s }); return s; });
    return `const { ${parts.join(', ')} } = __m(${JSON.stringify(dep)});`;
  });
  code = code.replace(IMPORT_BARE, (_, _q, spec) => { const dep = res(spec); deps.push(dep); return `__m(${JSON.stringify(dep)});`; });
  if (/^import\b/m.test(code)) fail(`${id}: unsupported import syntax`);

  const exported = [];
  code = code.replace(/^export\s+((?:async\s+)?function\s*\*?\s*([\w$]+)|(?:const|class)\s+([\w$]+))/gm, (_, decl, fn, other) => {
    exported.push(fn || other); return decl;
  });
  if (/^export\b/m.test(code)) fail(`${id}: unsupported export syntax`);

  for (const d of deps) load(d, id);
  mods.set(id, { code, exported, deps, imports });
  order.push(id);
  visiting.delete(id);
}
load('main.js', '(entry)');

// A browser would refuse to link a module that imports a name the target does not export; the bundle must not hide that.
for (const [id, m] of mods) {
  for (const { dep, name } of m.imports) {
    if (!mods.get(dep).exported.includes(name)) fail(`${id} imports "${name}" from ${dep}, which does not export it (one "export const" per name please)`);
  }
}

/* ---------- emit ---------- */
let js = 'const __defs = {}, __cache = {};\n' +
  'function __m(id) { if (!__cache[id]) { const e = {}; __cache[id] = e; __defs[id](e); } return __cache[id]; }\n';
for (const id of order) {
  const { code, exported } = mods.get(id);
  js += `\n/* ===== ${id} ===== */\n__defs[${JSON.stringify(id)}] = function (__e) {\n${code.trimEnd()}\n` +
        exported.map(n => `__e.${n} = ${n};`).join('\n') + '\n};\n';
}
js += '\n__m("main.js");\n';
js = js.replace(/<\/script/gi, '<\\/script');

const css = readFileSync(join(SRC, 'css', 'app.css'), 'utf8').trim();
const assets = {};
for (const a of ASSETS) assets[a] = readFileSync(join(SRC, 'assets', a)).toString('base64');

let html = readFileSync(join(SRC, 'index.html'), 'utf8');
const linkTag = '<link rel="stylesheet" href="css/app.css">';
const scriptTag = '<script type="module" src="js/main.js"></script>';
if (!html.includes(linkTag) || !html.includes(scriptTag)) fail('index.html must contain the css <link> and the module <script> tags exactly as written');
html = html.replace(linkTag, () => `<style>\n${css}\n</style>`)
           .replace(scriptTag, () => `<script>window.__ASSETS__=${JSON.stringify(assets)};</script>\n<script type="module">\n${js}</script>`);
html = '<!-- GENERATED by scripts/build.mjs from src/. Edit the files in src/ and rebuild; changes made here are overwritten. -->\n' + html;

writeFileSync(OUT, html);
console.log(`built ${OUT}  (${(html.length / 1024).toFixed(0)} KB, ${order.length} modules: ${order.join(', ')})`);
