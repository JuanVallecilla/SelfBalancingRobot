// Runs a robot sketch compiled to WebAssembly (see web/firmware/) on the
// virtual Arduino. The host supplies four hooks: advance (the board's clock
// moved, catch the physics up), dmpTake (next MPU-6050 sample, if one is due),
// sonarCm (what an ultrasonic ping would hit) and serial (bytes the sketch printed).

// Layout of sim_probe(), shared with web/firmware/src/harness.cpp
export const PROBE = {
  ANGLE: 0,
  TARGET: 1,
  COMMAND: 2,
  SETPOINT: 3,
  ACTIVE: 4,
  TRIM: 5,
  KP: 6,
  KI: 7,
  KD: 8,
  DEADBAND: 9,
  KSPEED: 10,
  KTRIM: 11,
  INTEGRAL: 12,
  DISTANCE: 13,
  READY: 14,
  STEP: 15,
};
const PROBE_SIZE = 16;

// Arduino pin modes and the table layout from core.cpp: mode, level, pwm, inputWrites
export const PIN_MODE = { INPUT: 0, OUTPUT: 1, INPUT_PULLUP: 2 };

const decoder = new TextDecoder();
const encoder = new TextEncoder();

export class VirtualBoard {
  constructor(module, hooks) {
    this.hooks = hooks;
    const sample = (ptr) => new Float32Array(this.memory.buffer, ptr, 10);
    const env = {
      advance: (nowUs) => hooks.advance(nowUs),
      dmpTake: (ptr) => {
        const s = hooks.dmpTake();
        if (!s) return 0;
        sample(ptr).set(s);
        return 1;
      },
      sonarCm: () => hooks.sonarCm(),
      serialTx: (ptr, length) => {
        hooks.serial(decoder.decode(new Uint8Array(this.memory.buffer, ptr, length).slice()));
      },
    };
    this.instance = new WebAssembly.Instance(module, { env });
    this.x = this.instance.exports;
    this.memory = this.x.memory;
    this.x._initialize();
    this.pinsPtr = this.x.sim_pins();
  }

  setup() {
    this.x.sim_setup();
    this.x.sim_flush_serial();
  }

  loop() {
    this.x.sim_loop();
  }

  flushSerial() {
    this.x.sim_flush_serial();
  }

  get nowUs() {
    return this.x.sim_now();
  }

  // Uint8Array view of the pin table (4 bytes per pin). Re-create after memory growth.
  pins() {
    if (!this._pins || this._pins.buffer !== this.memory.buffer) {
      this._pins = new Uint8Array(this.memory.buffer, this.pinsPtr, 70 * 4);
    }
    return this._pins;
  }

  // The sketch's control variables (see PROBE), freshly read.
  probe() {
    return Array.from(this.probeView());
  }

  // Cheap check of the controller's step counter, read every physics step.
  step() {
    return this.probeView()[PROBE.STEP];
  }

  probeView() {
    const ptr = this.x.sim_probe();
    if (!this._probe || this._probe.buffer !== this.memory.buffer || this._probe.byteOffset !== ptr) {
      this._probe = new Float32Array(this.memory.buffer, ptr, PROBE_SIZE);
    }
    return this._probe;
  }

  poke(id, value) {
    this.x.sim_poke(id, value);
  }

  setIntWired(wired) {
    this.x.sim_set_int_wired(wired ? 1 : 0);
  }

  // Type into the serial port. Returns how many bytes fit in the 64-byte buffer.
  serialWrite(text) {
    const bytes = encoder.encode(text);
    const staging = new Uint8Array(this.memory.buffer, this.x.sim_rx_staging(), 256);
    staging.set(bytes.subarray(0, 256));
    return this.x.sim_rx_push(Math.min(bytes.length, 256));
  }
}

export async function compileFirmware(source) {
  if (source instanceof Response || (typeof source?.then === 'function')) {
    return WebAssembly.compileStreaming(source);
  }
  return WebAssembly.compile(source);
}
