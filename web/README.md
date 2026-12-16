# Self-balancing robot simulator

A 3D browser simulation of the robot in this repository. It doesn't re-implement the
controller in JavaScript: it runs the robot's own Arduino sketch, compiled to WebAssembly,
on a virtual Arduino Mega wired to a physics model of the robot, its motors and its sensors.
Switch between the first version of the code (2022) and the improved v2 to compare them.

What you can do on the page:

- Push the robot with the buttons or the arrow keys, or drag any part of it with the mouse or
  a finger. Space stands it back up.
- Tune the gains with sliders. For v2 each slider sends the same serial command you would
  type on the real robot (`kp 20`), for the first version it changes the constant in memory.
  "Copy as Arduino code" gives you lines to paste into the sketch.
- Change the robot: motor battery voltage, the 9 V battery's position (moves the centre of
  mass), the distance to the wall the HC-SR04 sees, and sensor noise.
- Use the Serial Monitor, watch tilt, target and motor PWM on the scope, and read the sketch
  that is running with the first version's bugs marked.

## Running it

Needs Node 20 or newer.

```sh
npm install
npm run dev            # http://localhost:5173
npm test               # runs both sketches headless against the physics
npm run build          # static site in dist/, served from any folder
npm run build:single   # also dist/self-balancing-robot.html: everything in one file, opens from disk
```

To publish it, point any static host at `dist/` (all paths are relative). On Vercel: import
the repository, set the root directory to `web`, and the Vite preset does the rest.

## How it works

```
selfBalance.ino ──clang──▶ improved.wasm ─┐
                                          │  pins, Serial, I2C, micros()
                        virtual Mega ◀────┘
                        (firmware/src/core.cpp)
                              │  ▲
              L298N inputs,   │  │  DMP samples, echo times
              PWM duty        ▼  │
                         physics (src/sim) ──▶ three.js scene, scope, readouts
```

- **firmware/**: `build.mjs` compiles each sketch with clang for `wasm32` against a small
  Arduino core of its own (`include/`, `src/core.cpp`) instead of the AVR one. The sketch is
  compiled unchanged, with `double` as a 32-bit float like on the Mega. The virtual board
  keeps its own microsecond clock that only moves when the sketch does something that takes
  time on the real board: I2C transfers at the configured clock, the HC-SR04 echo wait in
  NewPing, Serial output at 115200 baud through the 64-byte buffer, `delay()`. So blocking
  calls stretch the loop just as they do on the Mega. It also emulates the MPU-6050's DMP
  (a 42-byte packet into the FIFO every 10 ms, the interrupt and the overflow flag) and keeps
  a table of pin modes and levels that the motor driver model reads.
- **src/sim/**: `physics.js` is a wheeled inverted pendulum (body pitch and wheel travel)
  stepped at 10 kHz, with the gear motors' back-EMF, friction and rotor inertia, the L298N's
  voltage drop, and contact with the floor and the wall. `robot.js` lists the parts with their
  estimated masses and positions; the physics and the 3D model are both built from it.
  `simulation.js` ties the board to the physics and models the DMP's angle (a short lag,
  slow drift when the robot accelerates, noise).
- **src/scene/**: the three.js room and the robot model, drawn from the README photos.
- **src/ui/**: the scope and the code view.

The compiled `.wasm` files are committed, so the site builds without clang. After changing a
sketch, run `npm run build:firmware` (needs `clang`, `lld` and a WASI libc; on Ubuntu:
`sudo apt install clang lld wasi-libc libclang-rt-18-dev-wasm32`). `npm test` fails if the
committed `.wasm` files are older than the sketches.

## Limits

- The masses, motor figures and friction are estimates from the parts list and photos, not
  measurements. Edit `src/sim/robot.js` to match your robot.
- It is a side view: both wheels always get the same drive, so there is no turning.
- The first version's L298N pins, left as inputs, are treated as clean logic levels. On the
  real robot they were driven only through the pull-up resistors, which the simulator can't
  show beyond counting those writes.
