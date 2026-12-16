#!/usr/bin/env node
// Packs the built site (dist/) into one HTML file with the script, styles and
// both compiled sketches inline: dist/self-balancing-robot.html. It opens
// straight from disk (no server) and can be attached or hosted anywhere.
// Run after `npm run build`, or use `npm run build:single`.
import { readFileSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';

const dist = join(dirname(fileURLToPath(import.meta.url)), '..', 'dist');
let html = readFileSync(join(dist, 'index.html'), 'utf8');
const read = (path) => readFileSync(join(dist, path));

const firmware = {
  original: read('firmware/original.wasm').toString('base64'),
  improved: read('firmware/improved.wasm').toString('base64'),
};

let scripts = 0;
html = html.replace(/<script type="module" crossorigin src="\.\/([^"]+)"><\/script>/g, (_, path) => {
  scripts++;
  const code = read(path).toString('utf8').replace(/<\/script/gi, '<\\/script');
  return `<script>globalThis.SELF_BALANCE_FIRMWARE=${JSON.stringify(firmware)}</script>\n<script type="module">${code}</script>`;
});
let styles = 0;
html = html.replace(/<link rel="stylesheet" crossorigin href="\.\/([^"]+)">/g, (_, path) => {
  styles++;
  return `<style>${read(path).toString('utf8')}</style>`;
});
if (scripts !== 1 || styles !== 1) throw new Error(`expected one script and one stylesheet, found ${scripts} and ${styles}`);

const out = join(dist, 'self-balancing-robot.html');
writeFileSync(out, html);
console.log(`${out} (${(html.length / 1024).toFixed(0)} KB)`);
