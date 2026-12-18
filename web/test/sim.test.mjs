// Runs both compiled sketches against the physics model, headless.
// `npm test` from web/ (Node 20+).
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { test } from 'node:test';
import { sourceHash } from '../firmware/sources.mjs';
import { Simulation } from '../src/sim/simulation.js';

const wasm = (name) => readFileSync(new URL(`../public/firmware/${name}.wasm`, import.meta.url));
const modules = { original: new WebAssembly.Module(wasm('original')), improved: new WebAssembly.Module(wasm('improved')) };

// Boots lying on its front (the README's starting position), then a hand
// raises it to its balance point, like the README says.
function standUp(firmware, options = {}) {
  const sim = new Simulation({ modules, firmware, seed: 3, ...options });
  sim.run(1.0);
  sim.standUp(0.7);
  sim.run(1.2);
  return sim;
}

// Runs `seconds` and reports the largest tilt seen and whether it fell.
function watch(sim, seconds) {
  let maxTilt = 0;
  for (let t = 0; t < seconds; t += 0.01) {
    sim.run(0.01);
    maxTilt = Math.max(maxTilt, Math.abs(sim.tilt));
    if (sim.fallen) return { fell: true, maxTilt };
  }
  return { fell: false, maxTilt };
}

function serialLog(sim) {
  const lines = [];
  sim.onSerial((line) => lines.push(line));
  return lines;
}

test('the committed .wasm files were built from the current sketches', () => {
  const manifest = JSON.parse(readFileSync(new URL('../public/firmware/manifest.json', import.meta.url), 'utf8'));
  for (const name of ['original', 'improved']) {
    assert.equal(manifest.builds[name].sourceHash, sourceHash(name), `${name}.wasm is stale: run npm run build:firmware`);
  }
});

test('first version balances when started from its front', () => {
  const sim = standUp('original');
  const { fell, maxTilt } = watch(sim, 8);
  assert.equal(fell, false);
  assert.ok(maxTilt < 10, `max tilt ${maxTilt.toFixed(1)}°`);
});

test('first version leaves the L298N direction pins as inputs; v2 does not', () => {
  const original = standUp('original');
  const improved = standUp('improved');
  assert.ok(original.inputPinWrites() > 100);
  assert.equal(improved.inputPinWrites(), 0);
});

test('v2 balances, runs every 10 ms and stays near where it started', () => {
  const sim = standUp('improved');
  const { fell, maxTilt } = watch(sim, 10);
  assert.equal(fell, false);
  assert.ok(maxTilt < 4, `max tilt ${maxTilt.toFixed(1)}°`);
  assert.ok(Math.abs(sim.physics.s.x) < 0.15, `drifted ${sim.physics.s.x.toFixed(2)} m`);
  const period = sim.controlPeriod();
  assert.ok(Math.abs(period.mean - 10) < 0.2 && period.spread < 0.5, JSON.stringify(period));
});

test('v2 shrugs off a 0.06 N s push either way', () => {
  for (const impulse of [0.06, -0.06]) {
    const sim = standUp('improved');
    sim.run(1);
    sim.poke(impulse);
    const { fell, maxTilt } = watch(sim, 4);
    assert.equal(fell, false, `fell after ${impulse} N s`);
    assert.ok(maxTilt < 12, `max tilt ${maxTilt.toFixed(1)}°`);
  }
});

test('v2 learns its balance point when the 9 V battery moves', () => {
  const sim = standUp('improved', { batteryShift: 0.02 });
  const { fell } = watch(sim, 15);
  assert.equal(fell, false);
  const { trim } = sim.probe();
  // Moving the battery 2 cm forward moves the balance point about 2 degrees.
  assert.ok(trim < -1.4 && trim > -2.8, `trim ${trim.toFixed(2)}°`);
});

test('v2 cuts the motors when it falls and starts again when stood up', () => {
  const sim = standUp('improved');
  const lines = serialLog(sim);
  sim.run(0.5);
  sim.poke(0.5);
  sim.run(2);
  assert.ok(sim.fallen);
  assert.ok(lines.includes('# motors off: fell over'), lines.join('\n'));
  assert.equal(sim.drive, 0);
  sim.standUp(0.7);
  sim.run(1);
  assert.ok(lines.includes('# balancing'));
  assert.equal(watch(sim, 3).fell, false);
});

test('v2 takes its gains over the serial port', () => {
  const sim = standUp('improved');
  const lines = serialLog(sim);
  sim.sendSerial('kp 25');
  sim.sendSerial('kd 1.5');
  sim.run(0.2);
  assert.equal(sim.probe().kp, 25);
  assert.equal(sim.probe().kd, 1.5);
  assert.ok(lines.includes('# kp 25.00') && lines.includes('# kd 1.500'), lines.join('\n'));
  assert.equal(watch(sim, 3).fell, false);
});

test('a wall inside the sonar range stretches the first version’s control loop, not v2’s', () => {
  const original = standUp('original', { wallX: 0.6 });
  const improved = standUp('improved', { wallX: 0.6 });
  original.run(0.5);
  improved.run(0.5);
  assert.ok(original.controlPeriod().mean > 12, JSON.stringify(original.controlPeriod()));
  assert.ok(Math.abs(improved.controlPeriod().mean - 10) < 0.2, JSON.stringify(improved.controlPeriod()));
});
