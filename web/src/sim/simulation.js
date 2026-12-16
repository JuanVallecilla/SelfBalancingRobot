// Firmware-in-the-loop simulation: the real sketch (WebAssembly) on a virtual
// Arduino, wired to a physics model through a simulated MPU-6050 (DMP),
// L298N motor driver and HC-SR04.
import { PIN_MODE, PROBE, VirtualBoard } from './firmware.js';
import { Physics } from './physics.js';
import { bodyMassProperties } from './robot.js';

const DEG = Math.PI / 180;
const PHYSICS_STEP_US = 100;
const DMP_PERIOD_US = 10000;
const RECORD_PERIOD_US = 5000;

// L298N wiring, as in the sketch: [EN, IN-a, IN-b] per motor. Forward() in the
// first version (IN-a low, IN-b high) rolls the robot toward +x.
const MOTOR_PINS = [
  [10, 7, 8],
  [9, 6, 5],
];

// The real robot balanced with the sketch reading 181 (its setpoint), so the
// simulated MPU-6050 is mounted to read 181.0 at the default balance point.
const DEFAULT_BALANCE = Math.atan2(-bodyMassProperties(0).com[0], bodyMassProperties(0).com[1]);
const MOUNT_OFFSET = 1.0 * DEG - DEFAULT_BALANCE;

// Small deterministic random generator so tests are repeatable.
function mulberry32(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export class Simulation {
  constructor({ modules, firmware = 'improved', seed = 1, ...physicsOptions }) {
    this.modules = modules; // { original: WebAssembly.Module, improved: WebAssembly.Module }
    this.physics = new Physics(physicsOptions);
    this.random = mulberry32(seed);
    this.sensorNoise = 0.02; // degrees RMS on the DMP pitch
    this.accelTau = 5; // seconds: how slowly the DMP trusts its accelerometer
    this.intWired = true;
    this.listeners = { serial: [] };
    this.history = []; // { t, tilt, measured, command, target, x }
    this.historyLimit = 4000;
    this.physUs = 0;
    this.hand = null;
    this.boot(firmware);
  }

  // Power-cycles the Arduino with the given firmware ("original" or "improved").
  // The robot itself stays where it is.
  boot(firmware = this.firmware) {
    this.firmware = firmware;
    this.bootUs = this.physUs;
    this.nextDmpUs = Math.floor(this.random() * DMP_PERIOD_US);
    this.dmpQueue = [];
    this.nextRecordUs = this.physUs;
    this.sensor = { lowPass: this.physics.s.th, accelError: 0 };
    this.lastStep = null;
    this.stepTimes = [];
    this.serialLines = [];
    this.serialPartial = '';
    this.physics.drives = [{ drive: null, duty: 0 }, { drive: null, duty: 0 }];
    this.board = new VirtualBoard(this.modules[firmware], {
      advance: (nowUs) => this.advance(nowUs),
      dmpTake: () => this.dmpQueue.shift() || null,
      sonarCm: () => this.sonarReading(),
      serial: (text) => this.receiveSerial(text),
    });
    this.board.setIntWired(this.intWired);
    this.loopStartUs = 0;
    this.board.setup();
  }

  // Board clock moved to nowUs: run the physics up to the same moment.
  advance(nowUs) {
    if (nowUs - this.loopStartUs > 3e6) {
      throw new Error('The sketch ran for 3 s without returning from loop()');
    }
    const target = this.bootUs + nowUs;
    while (this.physUs + PHYSICS_STEP_US <= target) {
      this.readMotorPins();
      this.updateHand();
      this.physics.step(PHYSICS_STEP_US * 1e-6);
      this.physUs += PHYSICS_STEP_US;
      this.updateSensorFilter(PHYSICS_STEP_US * 1e-6);
      this.trackControlSteps();
      const boardUs = this.physUs - this.bootUs;
      if (boardUs >= this.nextDmpUs) {
        this.dmpQueue.push(this.dmpSample());
        if (this.dmpQueue.length > 8) this.dmpQueue.shift();
        this.nextDmpUs += DMP_PERIOD_US;
      }
      if (this.physUs >= this.nextRecordUs) {
        this.record();
        this.nextRecordUs += RECORD_PERIOD_US;
      }
    }
  }

  readMotorPins() {
    const pins = this.board.pins();
    const level = (p) => pins[p * 4 + 1]; // an INPUT pin with its pull-up on still reads high at the L298N
    for (let m = 0; m < 2; m++) {
      const [en, a, b] = MOTOR_PINS[m];
      const pwm = pins[en * 4 + 2];
      const duty = pwm ? pwm / 255 : level(en) ? 1 : 0;
      const ia = level(a);
      const ib = level(b);
      this.physics.drives[m].duty = duty;
      this.physics.drives[m].drive = ia === ib ? 0 : ib ? 1 : -1;
    }
  }

  // Number of digitalWrite() calls that hit an L298N input pin still set as INPUT.
  inputPinWrites() {
    const pins = this.board.pins();
    let n = 0;
    for (const p of [5, 6, 7, 8]) if (pins[p * 4] !== PIN_MODE.OUTPUT) n += pins[p * 4 + 3];
    return n;
  }

  // Signed motor drive the pins are asking for, -255..255 (positive = toward +x).
  get drive() {
    const d = this.physics.drives[0];
    return d.drive ? d.drive * d.duty * 255 : 0;
  }

  // DMP fusion: a short low-pass (42 Hz DLPF) and a slow pull toward the
  // accelerometer's tilt, which linear acceleration throws off.
  updateSensorFilter(dt) {
    const s = this.physics.s;
    this.sensor.lowPass += (s.th - this.sensor.lowPass) * Math.min(1, dt / 0.004);
    const [fx, fy] = this.physics.imuSpecificForce();
    const c = Math.cos(s.th);
    const sn = Math.sin(s.th);
    // Sensor x points backward, z up: same atan2 the DMP library uses for pitch.
    const accelPitch = Math.atan2(-(fx * c - fy * sn), fx * sn + fy * c);
    this.sensor.accelError += (accelPitch - s.th - this.sensor.accelError) * (dt / this.accelTau);
  }

  gaussian() {
    const u = 1 - this.random();
    const v = this.random();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }

  // Orientation sample as the DMP would report it: quaternion, gyro (deg/s), accel (g).
  dmpSample() {
    const s = this.physics.s;
    const pitch = this.sensor.lowPass + this.sensor.accelError + MOUNT_OFFSET + this.gaussian() * this.sensorNoise * DEG;
    this.lastMeasured = pitch;
    const [fx, fy] = this.physics.imuSpecificForce();
    const c = Math.cos(s.th);
    const sn = Math.sin(s.th);
    return [
      Math.cos(pitch / 2), 0, -Math.sin(pitch / 2), 0,
      0, -s.w / DEG, 0,
      -(fx * c - fy * sn) / 9.81, 0, (fx * sn + fy * c) / 9.81,
    ];
  }

  sonarReading() {
    const cm = this.physics.sonarDistance();
    return cm < 0 ? -1 : cm + this.gaussian() * 0.3;
  }

  receiveSerial(text) {
    const lines = (this.serialPartial + text).split('\n');
    this.serialPartial = lines.pop();
    for (const line of lines) {
      const clean = line.replace(/\r$/, '');
      this.serialLines.push(clean);
      for (const fn of this.listeners.serial) fn(clean);
    }
    if (this.serialLines.length > 500) this.serialLines.splice(0, this.serialLines.length - 500);
  }

  onSerial(fn) {
    this.listeners.serial.push(fn);
    return () => {
      this.listeners.serial = this.listeners.serial.filter((f) => f !== fn);
    };
  }

  // Type a line into the serial monitor.
  sendSerial(line) {
    return this.board.serialWrite(line.endsWith('\n') ? line : `${line}\n`);
  }

  // Notes when the sketch's controller last ran (its step counter, or PID_v1's
  // last compute time, changed), to measure how regularly it runs.
  trackControlSteps() {
    const step = this.board.step();
    if (step === this.lastStep) return;
    if (this.lastStep !== null) this.stepTimes.push(this.physUs);
    if (this.stepTimes.length > 60) this.stepTimes.shift();
    this.lastStep = step;
  }

  record() {
    const p = this.board.probe();
    // No target until the sketch has run its controller once.
    const target = p[PROBE.READY] && Math.abs(p[PROBE.TARGET] - p[PROBE.SETPOINT]) < 90 ? p[PROBE.TARGET] : NaN;
    this.history.push({
      t: this.physUs * 1e-6,
      tilt: (this.physics.s.th - this.physics.balanceAngle) / DEG,
      angle: p[PROBE.ANGLE],
      target,
      setpoint: p[PROBE.SETPOINT],
      command: p[PROBE.COMMAND],
      drive: this.drive,
      x: this.physics.s.x,
    });
    if (this.history.length > this.historyLimit) this.history.splice(0, this.history.length - this.historyLimit);
  }

  // Run the sketch for `seconds` of simulated time.
  run(seconds) {
    const end = this.board.nowUs + seconds * 1e6;
    while (this.board.nowUs < end) {
      this.loopStartUs = this.board.nowUs;
      this.board.loop();
    }
    this.board.flushSerial();
  }

  get time() {
    return this.physUs * 1e-6;
  }

  // Firmware state as the sketch sees it.
  probe() {
    const p = this.board.probe();
    return {
      angle: p[PROBE.ANGLE],
      target: p[PROBE.TARGET],
      command: p[PROBE.COMMAND],
      setpoint: p[PROBE.SETPOINT],
      active: p[PROBE.ACTIVE] > 0.5,
      trim: p[PROBE.TRIM],
      kp: p[PROBE.KP],
      ki: p[PROBE.KI],
      kd: p[PROBE.KD],
      deadband: p[PROBE.DEADBAND],
      kspeed: p[PROBE.KSPEED],
      ktrim: p[PROBE.KTRIM],
      integral: p[PROBE.INTEGRAL],
      distance: p[PROBE.DISTANCE],
      ready: p[PROBE.READY] > 0.5,
    };
  }

  // Controller update period over the last 60 updates: mean and spread, in ms.
  // null while the controller isn't running.
  controlPeriod() {
    const t = this.stepTimes;
    if (t.length < 3 || this.physUs - t[t.length - 1] > 250000) return null;
    const gaps = [];
    for (let i = 1; i < t.length; i++) gaps.push((t[i] - t[i - 1]) / 1000);
    const mean = gaps.reduce((a, b) => a + b, 0) / gaps.length;
    const spread = Math.sqrt(gaps.reduce((a, b) => a + (b - mean) ** 2, 0) / gaps.length);
    return { mean, spread };
  }

  // A hand tips the robot up onto its balance point and lets go, like
  // "slightly raise the robot" in the README.
  standUp(duration = 0.7) {
    const from = this.physics.s.th;
    const to = this.physics.balanceAngle;
    this.hand = { start: this.time, duration, from, to, x: this.physics.s.x };
  }

  updateHand() {
    const h = this.hand;
    if (!h) {
      this.physics.hand = null;
      return;
    }
    const k = Math.min(1, (this.time - h.start) / h.duration);
    const ease = k * k * (3 - 2 * k);
    this.physics.hand = { th: h.from + (h.to - h.from) * ease, x: h.x };
    if (k >= 1) this.hand = null;
  }

  // Shove the top of the mast with an impulse (N s, positive toward +x) over 50 ms.
  poke(impulse) {
    this.physics.shove = { u: 0.012, v: 0.17, fx: impulse / 0.05, until: this.physics.t + 0.05 };
  }

  // Drag: a spring from a body point (u, v) toward a world point.
  grab(u, v, target) {
    this.physics.push = { u, v, target };
  }

  release() {
    this.physics.push = null;
  }

  get tilt() {
    return (this.physics.s.th - this.physics.balanceAngle) / DEG;
  }

  get fallen() {
    return Math.abs(this.tilt) > 35;
  }
}
