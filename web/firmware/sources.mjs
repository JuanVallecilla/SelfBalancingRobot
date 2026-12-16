// Which files each firmware build is made from, and a hash of them, so a test
// can tell when the committed .wasm no longer matches the sketch.
import { createHash } from 'node:crypto';
import { readdirSync, readFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';

const here = dirname(fileURLToPath(import.meta.url));
const repo = join(here, '..', '..');

export const BUILDS = {
  original: {
    label: 'web/firmware/original/selfBalance.ino',
    sketch: join(here, 'original', 'selfBalance.ino'),
    define: 'FW_ORIGINAL',
    extra: [join(here, 'src', 'pid_v1.cpp')],
  },
  improved: {
    label: 'selfBalance/selfBalance.ino',
    sketch: join(repo, 'selfBalance', 'selfBalance.ino'),
    define: 'FW_IMPROVED',
    extra: [],
  },
};

function filesIn(dir) {
  return readdirSync(dir, { withFileTypes: true })
    .filter((entry) => entry.isFile())
    .map((entry) => join(dir, entry.name))
    .sort();
}

export function sourceHash(name) {
  const build = BUILDS[name];
  const files = [
    build.sketch,
    ...filesIn(join(here, 'include')),
    ...filesIn(join(here, 'src')),
    ...filesIn(join(here, 'vendor', 'PID_v1')),
    join(here, 'build.mjs'),
  ];
  const hash = createHash('sha256');
  for (const file of files) {
    // Normalise line endings so a Windows checkout hashes the same.
    hash.update(readFileSync(file, 'utf8').replace(/\r\n/g, '\n'));
  }
  return hash.digest('hex').slice(0, 16);
}
