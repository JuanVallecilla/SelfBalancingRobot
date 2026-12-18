// Page wiring: the firmware-in-the-loop simulation, the 3D stage, the scope and
// the control panel.
import './style.css';
import * as THREE from 'three';
import { PROBE } from './sim/firmware.js';
import { Simulation } from './sim/simulation.js';
import { SONAR_AT } from './sim/robot.js';
import { createStage } from './scene/stage.js';
import { createScope } from './ui/scope.js';
import { findDeclarations, renderCode } from './ui/code.js';
import improvedSource from '../../selfBalance/selfBalance.ino?raw';
import originalSource from '../firmware/original/selfBalance.ino?raw';

const $ = (id) => document.getElementById(id);
const escapeHtml = (text) => text.replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
const signed = (v, digits) => `${v > 0 ? '+' : v < 0 ? '−' : ''}${Math.abs(v).toFixed(digits)}`;
const PUSH = 0.04; // N s, the push buttons' shove at the top of the mast

// --------------------------------------------------------------------------- firmware

// Tunable constants. `cmd` is the improved sketch's serial command; the first
// version has no commands, so its values are poked straight into memory.
const TUNING = [
  { key: 'setpoint', cmd: 'sp', name: 'Setpoint', unit: 'reading', min: 170, max: 192, step: 0.1, digits: 1, probe: 'setpoint', poke: PROBE.SETPOINT,
    help: 'What the sketch reads when the robot is balanced. Off by a degree and it leans and rolls.' },
  { key: 'Kp', cmd: 'kp', name: 'Kp', unit: 'PWM per °', min: 0, max: 60, step: 0.5, digits: 1, probe: 'kp', poke: PROBE.KP,
    help: 'Pushes back against the tilt. Too little and it falls, too much and it shakes.' },
  { key: 'Ki', cmd: 'ki', name: 'Ki', unit: 'PWM per °·s', min: 0, max: 400, step: 5, digits: 0, probe: 'ki', poke: PROBE.KI,
    help: 'Builds up while it keeps leaning one way, so it stops drifting.' },
  { key: 'Kd', cmd: 'kd', name: 'Kd', unit: 'PWM per °/s', min: 0, max: 5, step: 0.05, digits: 2, probe: 'kd', poke: PROBE.KD,
    help: 'Damps the swing: reacts to how fast it is tipping.' },
  { key: 'deadband', cmd: 'db', name: 'Deadband', unit: 'PWM', min: 0, max: 80, step: 1, digits: 0, probe: 'deadband',
    help: 'Added to every non-zero command: the gear motors don’t turn below about 30.' },
  { key: 'Kspeed', cmd: 'ks', name: 'Speed lean', unit: '° per PWM', min: 0, max: 0.1, step: 0.005, digits: 3, probe: 'kspeed',
    help: 'Leans back against rolling away.' },
  { key: 'Ktrim', cmd: 'kt', name: 'Trim rate', unit: '°/PWM·s', min: 0, max: 0.15, step: 0.005, digits: 3, probe: 'ktrim',
    help: 'How fast it learns where it really balances (try moving the 9 V battery).' },
];

const FIRMWARE = {
  original: {
    source: originalSource,
    type: 'double',
    keys: ['setpoint', 'Kp', 'Ki', 'Kd'],
    tuneNote:
      'The first version reads no serial commands, so these sliders change its constants directly, as if you edited them and uploaded it again. v2 adds deadband, speed lean and trim.',
    codeNote:
      'The first version, as committed in March 2022, compiled unchanged. Red: the bug v2 fixes. Amber: a slow call that stretches the control loop.',
    marks(source) {
      const marks = {};
      const lines = source.split(/\r?\n/);
      let first = true;
      lines.forEach((line, i) => {
        if (/pinMode\(\w+,\s*LOW\)/.test(line)) {
          marks[i + 1] = { kind: 'bug', note: first ? 'LOW here means INPUT' : '' };
          first = false;
        }
        if (/sonar\.ping_cm\(\)/.test(line)) marks[i + 1] = { kind: 'warn', note: 'waits for the echo, up to 5 ms, every loop' };
      });
      return marks;
    },
  },
  improved: {
    source: improvedSource,
    type: 'float',
    keys: TUNING.map((t) => t.key),
    tuneNote:
      'Each slider sends a serial command, the way you tune the real robot over USB (see Serial). Nothing is saved on the board: copy the numbers into the sketch when you like them.',
    codeNote:
      'selfBalance/selfBalance.ino, compiled unchanged. Lines you have changed here are tagged with their new values.',
    marks: () => ({}),
  },
};
for (const fw of Object.values(FIRMWARE)) fw.defaults = findDeclarations(fw.source, fw.keys);

async function loadFirmware() {
  // Single-file builds (scripts/single-file.mjs) carry the firmware inline.
  const embedded = globalThis.SELF_BALANCE_FIRMWARE;
  const load = async (name) => {
    if (embedded?.[name]) return WebAssembly.compile(Uint8Array.from(atob(embedded[name]), (c) => c.charCodeAt(0)));
    const url = new URL(`./firmware/${name}.wasm`, document.baseURI);
    try {
      return await WebAssembly.compileStreaming(fetch(url));
    } catch {
      const res = await fetch(url); // served without the application/wasm type
      if (!res.ok) throw new Error(`${url.pathname}: ${res.status}`);
      return WebAssembly.compile(await res.arrayBuffer());
    }
  };
  const [original, improved] = await Promise.all([load('original'), load('improved')]);
  return { original, improved };
}

// --------------------------------------------------------------------------- state

const WORLD = [
  { key: 'supplyVoltage', name: 'Battery pack', unit: 'V', min: 4.5, max: 9, step: 0.1, value: 6, digits: 1,
    help: 'Powers the 6 V gear motors through the L298N, which loses about 1.8 V.' },
  { key: 'batteryShift', name: '9 V battery position', unit: 'mm', min: -30, max: 30, step: 1, value: 0, digits: 0,
    help: 'Slide it forward or back: the balance point moves with it.' },
  { key: 'wallX', name: 'Wall', unit: 'm ahead', min: 0.3, max: 3, step: 0.05, value: 1.5, digits: 2,
    help: 'The HC-SR04 sees it within the sketch’s 80 cm range.' },
  { key: 'noise', name: 'Sensor noise', unit: '° RMS', min: 0, max: 0.5, step: 0.01, value: 0.02, digits: 2,
    help: 'Random error on the angle the MPU-6050 reports.' },
];

const state = {
  firmware: 'improved',
  speed: 1,
  paused: false,
  crashed: null,
  world: Object.fromEntries(WORLD.map((w) => [w.key, w.value])),
  pending: new Map(), // serial commands waiting for the simulation to run
  poked: {}, // first-version constants changed here (kept across resets)
  drag: null,
  autoStandAt: null,
  lastStand: null,
  lastEvent: '',
  lastPing: null,
  noteTimer: 0,
};

let modules;
let sim;
let stage = null;
let scope;
let code;

// --------------------------------------------------------------------------- simulation

function applyWorld() {
  const w = state.world;
  sim.physics.supplyVoltage = w.supplyVoltage;
  sim.physics.setBatteryShift(w.batteryShift / 1000);
  sim.physics.wallX = Math.max(w.wallX, sim.physics.s.x + 0.12);
  sim.sensorNoise = w.noise;
  stage?.robot.setBatteryShift(w.batteryShift / 1000);
  stage?.setWall(sim.physics.wallX);
}

// Back to the README's starting position with fresh firmware, then a hand
// raises it after a moment.
function startOver(firmware = state.firmware) {
  const changed = firmware !== state.firmware || !sim;
  state.firmware = firmware;
  state.pending.clear();
  if (changed) state.poked = {};
  sim = new Simulation({
    modules,
    firmware,
    seed: (Math.random() * 2 ** 31) >>> 0,
    supplyVoltage: state.world.supplyVoltage,
    batteryShift: state.world.batteryShift / 1000,
    wallX: state.world.wallX,
  });
  applyWorld();
  afterBoot();
  serial.clear();
  serial.add(`— ${firmware === 'original' ? 'first version' : 'improved v2'} uploaded —`, 'sent');
  for (const line of sim.serialLines) onSerialLine(line);
  sim.onSerial(onSerialLine);
  state.autoStandAt = sim.time + 1.2;
  state.crashed = null;
  showCrash(null);
  stage?.snapFollow(0);
  if (changed) renderFirmwareUi();
  updateHud();
}

// Power-cycle the Arduino only: the robot stays where it is.
function resetArduino() {
  state.pending.clear();
  serial.add('— reset —', 'sent');
  sim.boot(state.firmware);
  afterBoot();
  state.crashed = null;
  showCrash(null);
}

function afterBoot() {
  state.lastEvent = '';
  state.lastPing = null;
  // The first version's constants live in the sketch: edits survive a reset.
  for (const [key, value] of Object.entries(state.poked)) {
    sim.board.poke(TUNING.find((t) => t.key === key).poke, value);
  }
}

function standUp() {
  if (!sim || state.crashed) return;
  release();
  state.autoStandAt = null;
  state.lastStand = { time: sim.time, from: sim.physics.s.th, warned: false };
  sim.standUp(0.7);
}

function push(impulse) {
  if (!sim || state.crashed) return;
  sim.poke(impulse);
  if (state.paused) setPaused(false);
}

function setPaused(paused) {
  state.paused = paused;
  const b = $('btn-pause');
  b.setAttribute('aria-pressed', String(paused));
  b.textContent = paused ? 'Resume' : 'Pause';
}

function sendPending() {
  for (const [cmd, value] of state.pending) {
    const line = `${cmd} ${value}`;
    sim.sendSerial(line);
    serial.add(`> ${line}`, 'sent');
  }
  state.pending.clear();
}

function onSerialLine(line) {
  if (/^# (balancing|motors off)/.test(line)) {
    state.lastEvent = line.slice(2);
    serial.add(line, 'event');
    return;
  }
  const ping = line.match(/^Ping: (\d+)cm/);
  if (ping) state.lastPing = Number(ping[1]);
  if (/overflow/i.test(line)) {
    serial.add(line, 'event');
    return;
  }
  serial.add(line);
}

function showCrash(message) {
  const el = $('stage-message');
  if (!message) {
    if (el.dataset.kind === 'crash') el.hidden = true;
    return;
  }
  el.dataset.kind = 'crash';
  el.hidden = false;
  el.innerHTML = `<div><strong>The simulation stopped.</strong><br>${escapeHtml(message)}<br><br>
    <button type="button" class="primary" id="btn-crash-reset">Start over</button></div>`;
  $('btn-crash-reset').addEventListener('click', () => startOver());
}

// --------------------------------------------------------------------------- serial monitor

const serial = {
  el: $('serial-log'),
  lines: [],
  dirty: true,
  // Lines that differ only in their numbers (telemetry, pings) update in place.
  add(text, cls = '') {
    const shape = text.replace(/-?\d+(\.\d+)?/g, '#');
    const last = this.lines[this.lines.length - 1];
    if (last && last.cls === cls && cls !== 'sent' && last.shape === shape) {
      last.text = text;
      last.count++;
    } else {
      this.lines.push({ text, shape, cls, count: 1 });
      if (this.lines.length > 300) this.lines.splice(0, this.lines.length - 300);
    }
    this.dirty = true;
  },
  clear() {
    this.lines = [];
    this.dirty = true;
  },
  render() {
    if (!this.dirty || this.el.closest('[hidden]')) return;
    const el = this.el;
    const atBottom = el.scrollHeight - el.scrollTop - el.clientHeight < 40;
    el.innerHTML = this.lines
      .map((l) => {
        const count = l.count > 1 ? `<span class="count">×${l.count.toLocaleString('en-US')}</span>` : '';
        return `<span${l.cls ? ` class="${l.cls}"` : ''}>${escapeHtml(l.text)}</span>${count}`;
      })
      .join('\n');
    if (atBottom) el.scrollTop = el.scrollHeight;
    this.dirty = false;
  },
};

$('serial-form').addEventListener('submit', (e) => {
  e.preventDefault();
  const input = $('serial-input');
  const line = input.value.trim();
  if (!line || state.firmware !== 'improved') return;
  sendLine(line);
  input.value = '';
});

function sendLine(line) {
  if (state.paused) setPaused(false);
  sim.sendSerial(line);
  serial.add(`> ${line}`, 'sent');
  serial.dirty = true;
}

const CHIPS = ['?', 'kp 24', 'kd 1.5', 'sp', 'log 0', 'log 1', 'motor 60'];
$('serial-chips').innerHTML = CHIPS.map((c) => `<button type="button" data-line="${c}">${c}</button>`).join('');
$('serial-chips').addEventListener('click', (e) => {
  const line = e.target.closest('button')?.dataset.line;
  if (line && state.firmware === 'improved') sendLine(line);
});

// --------------------------------------------------------------------------- panel

function slider({ id, name, unit, min, max, step, value, help }) {
  return `<div class="slider" data-id="${id}">
    <label for="in-${id}"><span class="name">${name}<small>${unit}</small></span><output id="out-${id}"></output></label>
    <input id="in-${id}" type="range" min="${min}" max="${max}" step="${step}" value="${value}" />
    <p>${help}</p>
  </div>`;
}

const format = (t, v) => Number(v).toFixed(t.digits);

function currentTuning() {
  const p = sim.probe();
  return Object.fromEntries(TUNING.map((t) => [t.key, p[t.probe]]));
}

function renderFirmwareUi() {
  const fw = FIRMWARE[state.firmware];
  for (const b of document.querySelectorAll('.fw-switch button')) {
    b.setAttribute('aria-checked', String(b.dataset.fw === state.firmware));
  }
  if (location.hash !== `#${state.firmware}`) {
    try {
      history.replaceState(null, '', `#${state.firmware}`);
    } catch {
      // sandboxed frames may refuse; the link just won't remember the firmware
    }
  }

  $('tune-note').textContent = fw.tuneNote;
  const shown = TUNING.filter((t) => fw.keys.includes(t.key));
  $('tune-sliders').innerHTML = shown
    .map((t) => slider({ ...t, id: t.key, value: fw.defaults[t.key]?.value ?? t.min }))
    .join('');
  for (const t of shown) {
    const input = $(`in-${t.key}`);
    input.addEventListener('input', () => setTuning(t, Number(input.value)));
  }
  syncTuning(true);

  const improved = state.firmware === 'improved';
  $('serial-note').innerHTML = improved
    ? 'Serial Monitor at 115200 baud. Send <code>?</code> for the commands and current settings.'
    : 'Serial Monitor at 115200 baud. The first version prints a ping reading every loop and reads nothing back.';
  $('serial-input').disabled = !improved;
  $('serial-form').querySelector('button').disabled = !improved;
  $('serial-chips').hidden = !improved;

  const marks = fw.marks(fw.source);
  code = renderCode($('code'), fw.source, marks);
  codeScrolled = false;
  $('code-note').textContent = fw.codeNote;
  const bugLine = Object.keys(marks).find((n) => marks[n].kind === 'bug');
  if (bugLine) {
    const jump = document.createElement('button');
    jump.type = 'button';
    jump.textContent = 'Show the bug';
    jump.addEventListener('click', () => code.scrollTo(Number(bugLine), { page: true }));
    $('code-note').append(' ', jump);
  }
  serial.dirty = true;
}

function setTuning(t, value) {
  $(`out-${t.key}`).textContent = format(t, value);
  if (state.firmware === 'improved') {
    state.pending.set(t.cmd, Number(value.toFixed(4)));
  } else {
    state.poked[t.key] = value;
    sim.board.poke(t.poke, value);
  }
}

// Sliders follow the sketch's own values (serial commands typed by hand, resets).
function syncTuning(force = false) {
  const fw = FIRMWARE[state.firmware];
  const live = currentTuning();
  for (const t of TUNING) {
    if (!fw.keys.includes(t.key)) continue;
    const input = $(`in-${t.key}`);
    if (!input) continue;
    const pending = state.pending.has(t.cmd);
    const value = pending ? state.pending.get(t.cmd) : live[t.key];
    if (force || (!pending && document.activeElement !== input)) {
      input.value = value;
      $(`out-${t.key}`).textContent = format(t, value);
    }
    const original = fw.defaults[t.key]?.value;
    const differs = original !== undefined && Math.abs(value - original) > t.step / 2;
    code?.setTag(fw.defaults[t.key]?.line, differs ? `now ${format(t, value)}` : '');
  }
}

$('btn-defaults').addEventListener('click', () => {
  const fw = FIRMWARE[state.firmware];
  for (const t of TUNING) {
    if (!fw.keys.includes(t.key) || !fw.defaults[t.key]) continue;
    setTuning(t, fw.defaults[t.key].value);
    $(`in-${t.key}`).value = fw.defaults[t.key].value;
  }
  if (state.firmware === 'original') state.poked = {};
});

function tuningAsCode() {
  const fw = FIRMWARE[state.firmware];
  const live = currentTuning();
  for (const t of TUNING) if (state.pending.has(t.cmd)) live[t.key] = state.pending.get(t.cmd);
  const digits = { setpoint: 2, Kp: 2, Ki: 2, Kd: 3, deadband: 0, Kspeed: 4, Ktrim: 4 };
  const lines = fw.keys.map((key) => {
    const value = state.firmware === 'improved' ? live[key].toFixed(digits[key]) : String(Number(live[key].toFixed(3)));
    return `${fw.type} ${key} = ${value};`;
  });
  if (state.firmware === 'improved') {
    const trim = sim.probe().trim;
    lines.push(`// learned trim ${trim.toFixed(2)} deg: setpoint + trim = ${(live.setpoint + trim).toFixed(2)}`);
  }
  return lines.join('\n');
}

$('btn-copy-tuning').addEventListener('click', async () => {
  const text = tuningAsCode();
  const button = $('btn-copy-tuning');
  try {
    await navigator.clipboard.writeText(text);
    button.textContent = 'Copied';
  } catch {
    // Clipboard blocked (sandboxed frame): show it to copy by hand.
    $('tune-note').innerHTML = `Copy these lines into the sketch:<pre class="copy-box">${escapeHtml(text)}</pre>`;
    button.textContent = 'Shown above';
  }
  setTimeout(() => {
    button.textContent = 'Copy as Arduino code';
  }, 1600);
});

$('world-sliders').innerHTML = WORLD.map((w) => slider({ ...w, id: w.key })).join('');
for (const w of WORLD) {
  const input = $(`in-${w.key}`);
  const out = $(`out-${w.key}`);
  out.textContent = Number(w.value).toFixed(w.digits);
  input.addEventListener('input', () => {
    state.world[w.key] = Number(input.value);
    out.textContent = Number(input.value).toFixed(w.digits);
    if (sim) applyWorld();
  });
}

$('btn-reboot').addEventListener('click', () => resetArduino());
$('btn-start-over').addEventListener('click', () => startOver());

for (const b of document.querySelectorAll('.speed button')) {
  b.addEventListener('click', () => {
    state.speed = Number(b.dataset.speed);
    for (const o of document.querySelectorAll('.speed button')) o.setAttribute('aria-checked', String(o === b));
  });
}

let codeScrolled = false;

for (const b of document.querySelectorAll('.tabs button')) {
  b.addEventListener('click', () => {
    for (const o of document.querySelectorAll('.tabs button')) o.setAttribute('aria-selected', String(o === b));
    for (const panel of document.querySelectorAll('.tab')) panel.hidden = panel.dataset.tab !== b.dataset.tab;
    serial.dirty = true;
    // First look at the code: start at the tuning block rather than the header comment.
    if (b.dataset.tab === 'code' && !codeScrolled) {
      codeScrolled = true;
      const first = Object.values(FIRMWARE[state.firmware].defaults)[0];
      if (first) code.scrollTo(first.line);
    }
  });
}

for (const b of document.querySelectorAll('.fw-switch button')) {
  b.addEventListener('click', () => {
    if (modules && b.dataset.fw !== state.firmware) startOver(b.dataset.fw);
  });
}

addEventListener('hashchange', () => {
  const fw = location.hash.slice(1);
  if (modules && FIRMWARE[fw] && fw !== state.firmware) startOver(fw);
});

$('btn-stand').addEventListener('click', standUp);
$('btn-push-back').addEventListener('click', () => push(-PUSH));
$('btn-push-fwd').addEventListener('click', () => push(PUSH));
$('btn-pause').addEventListener('click', () => setPaused(!state.paused));

addEventListener('keydown', (e) => {
  if (e.metaKey || e.ctrlKey || e.altKey || e.target.closest?.('input, textarea, select, button')) return;
  if (e.key === 'ArrowLeft') push(-PUSH);
  else if (e.key === 'ArrowRight') push(PUSH);
  else if (e.key === ' ') standUp();
  else if (e.key === 'p' || e.key === 'P') setPaused(!state.paused);
  else return;
  e.preventDefault();
});

// --------------------------------------------------------------------------- HUD

function statusOf(p) {
  if (!p.ready) return ['idle', 'Arduino starting…'];
  if (sim.hand) return ['idle', 'Standing it up…'];
  const powered = sim.drive !== 0;
  if (sim.fallen) {
    if (powered) return ['driving', 'Fallen over, wheels still driving'];
    return ['off', state.lastEvent.startsWith('motors off') ? 'Fallen over: motors off' : 'Lying down: stand it up'];
  }
  if (p.active) return Math.abs(sim.tilt) < 10 ? ['balancing', 'Balancing'] : ['driving', 'Catching itself'];
  if (state.lastEvent.startsWith('motors off')) return ['off', `Motors off: ${state.lastEvent.slice(12)}`];
  return ['off', 'Motors off'];
}

function motorText() {
  const d = sim.physics.drives[0];
  if (d.drive === null || d.duty === 0) return 'off';
  if (d.drive === 0) return 'brake';
  return `${d.drive > 0 ? '▶' : '◀'} ${Math.round(d.duty * 255)}`;
}

function updateHud() {
  const p = sim.probe();
  const [kind, text] = statusOf(p);
  $('status').dataset.state = kind;
  $('status-text').textContent = state.paused ? `${text} (paused)` : text;
  $('r-tilt').textContent = `${signed(sim.tilt, 1)}°`;
  $('r-angle').textContent = p.ready ? p.angle.toFixed(1) : '–';
  $('r-motor').textContent = motorText();
  const period = sim.controlPeriod();
  $('r-loop').textContent = period ? `${period.mean.toFixed(1)} ms ±${period.spread.toFixed(1)}` : '–';
  const cm = state.firmware === 'improved' ? p.distance : state.lastPing;
  $('r-sonar').textContent = cm === null || cm === undefined ? '–' : cm > 0 ? `${Math.round(cm)} cm` : 'nothing';
  $('r-travel').textContent = `${signed(sim.physics.s.x, 2)} m`;

  const writes = state.firmware === 'original' ? sim.inputPinWrites() : 0;
  const notice = $('pin-bug');
  notice.hidden = writes === 0;
  if (writes) {
    notice.innerHTML = `<code>pinMode(IN1, LOW)</code> in <code>setup()</code> turned the L298N direction pins back into inputs, so ${writes.toLocaleString('en-US')} <code>digitalWrite()</code> calls so far only switched pull-up resistors. v2 fixes it.`;
  }

  // The first version can't start from its back: say why, once.
  const s = state.lastStand;
  if (s && !s.warned && state.firmware === 'original' && sim.fallen && sim.time - s.time < 4 && s.from < 0) {
    s.warned = true;
    showNote('The first version winds up its integral term while lying on its back, so it only starts from its front, the README’s starting position. Try Start over, or v2.', 10000);
  }
}

// A short-lived explanation in the HUD.
function showNote(text, ms) {
  const el = $('hud-note');
  el.textContent = text;
  el.hidden = false;
  clearTimeout(state.noteTimer);
  state.noteTimer = setTimeout(() => {
    el.hidden = true;
  }, ms);
}

$('hint').textContent = matchMedia('(pointer: coarse)').matches
  ? 'Drag the robot to push it.'
  : 'Drag the robot to push it. ← → push it, Space stands it up.';

// --------------------------------------------------------------------------- dragging

const raycaster = new THREE.Raycaster();
const pointer = new THREE.Vector2();
const dragPlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
const hitPoint = new THREE.Vector3();

function aim(e) {
  const r = stage.renderer.domElement.getBoundingClientRect();
  pointer.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  raycaster.setFromCamera(pointer, stage.camera);
}

function hitRobot(e) {
  aim(e);
  stage.robot.group.updateWorldMatrix(true, true);
  return raycaster.intersectObjects(stage.robot.pickables, false)[0] || null;
}

function moveDrag(e) {
  aim(e);
  if (!raycaster.ray.intersectPlane(dragPlane, hitPoint)) return;
  state.drag.target = [hitPoint.x, Math.max(0.004, hitPoint.y)];
  sim.grab(state.drag.u, state.drag.v, state.drag.target);
}

function release() {
  if (!state.drag) return;
  sim.release();
  state.drag = null;
  if (stage) {
    stage.controls.enabled = true;
    stage.showBand(null);
    stage.renderer.domElement.style.cursor = '';
  }
}

function setupDragging() {
  const canvas = stage.renderer.domElement;
  // Capture phase on the wrapper: decide before OrbitControls sees the press.
  canvas.parentElement.addEventListener(
    'pointerdown',
    (e) => {
      if (e.target !== canvas || e.button !== 0 || !sim || state.crashed) return;
      const hit = hitRobot(e);
      if (!hit) return;
      const local = stage.robot.body.worldToLocal(hit.point.clone());
      state.drag = { id: e.pointerId, u: local.x, v: local.y, z: hit.point.z, target: null };
      dragPlane.constant = -hit.point.z;
      stage.controls.enabled = false;
      sim.hand = null;
      state.autoStandAt = null;
      canvas.setPointerCapture(e.pointerId);
      canvas.style.cursor = 'grabbing';
      moveDrag(e);
      if (state.paused) setPaused(false);
      e.preventDefault();
    },
    true,
  );
  canvas.addEventListener('pointermove', (e) => {
    if (state.drag && e.pointerId === state.drag.id) moveDrag(e);
    else if (e.pointerType === 'mouse' && !e.buttons) canvas.style.cursor = hitRobot(e) ? 'grab' : '';
  });
  for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    canvas.addEventListener(type, (e) => {
      if (state.drag && e.pointerId === state.drag.id) release();
    });
  }
}

// --------------------------------------------------------------------------- frame loop

const bandFrom = new THREE.Vector3();
const bandTo = new THREE.Vector3();
const beamOrigin = new THREE.Vector3();
const beamDir = new THREE.Vector3();

function updateScene(dt) {
  const ph = sim.physics;
  const { x, th } = ph.s;
  stage.robot.update(x, th);
  stage.follow(x, dt);
  if (state.drag?.target) {
    const [px, py] = ph.point(state.drag.u, state.drag.v);
    bandFrom.set(px, py, state.drag.z);
    bandTo.set(state.drag.target[0], state.drag.target[1], state.drag.z);
    stage.showBand(bandFrom, bandTo);
  }
  const cm = ph.sonarDistance();
  const [sx, sy] = ph.point(SONAR_AT[0], SONAR_AT[1]);
  beamOrigin.set(sx, sy, 0);
  beamDir.set(Math.cos(th), -Math.sin(th), 0);
  stage.showBeam(beamOrigin, beamDir, cm > 0 ? cm / 100 : 0);
}

let lastFrame = performance.now();
let lastHud = 0;

function frame(now) {
  const dt = Math.min(0.05, (now - lastFrame) / 1000);
  lastFrame = now;
  if (sim && !state.paused && !state.crashed) {
    try {
      sendPending();
      if (state.autoStandAt !== null && sim.time >= state.autoStandAt) standUp();
      sim.run(dt * state.speed);
    } catch (err) {
      state.crashed = err.message;
      showCrash(err.message);
      console.error(err);
    }
  }
  if (sim) {
    if (stage) updateScene(dt);
    scope.draw(sim.history, sim.time);
    if (now - lastHud > 100) {
      lastHud = now;
      updateHud();
      syncTuning();
      serial.render();
    }
  }
  stage?.render();
  requestAnimationFrame(frame);
}

// --------------------------------------------------------------------------- start

async function main() {
  scope = createScope($('scope'), $('legend'));
  try {
    stage = createStage($('stage'));
    setupDragging();
  } catch (err) {
    console.error(err);
    const el = $('stage-message');
    el.hidden = false;
    el.dataset.kind = 'webgl';
    el.innerHTML =
      '<div><strong>The 3D view needs WebGL, which this browser could not start.</strong><br>The simulation still runs: use the buttons, the scope and the serial monitor.</div>';
  }
  try {
    modules = await loadFirmware();
  } catch (err) {
    console.error(err);
    $('status-text').textContent = 'Could not load the firmware';
    const el = $('stage-message');
    el.hidden = false;
    el.innerHTML = `<div><strong>Could not load the compiled sketch.</strong><br>${escapeHtml(String(err.message || err))}</div>`;
    return;
  }
  const fromHash = location.hash.slice(1);
  startOver(FIRMWARE[fromHash] ? fromHash : 'improved');
  requestAnimationFrame(frame);
}

main();

// For poking at it from the console.
globalThis.robotSim = { get sim() { return sim; }, get stage() { return stage; }, state, standUp, push, startOver };
