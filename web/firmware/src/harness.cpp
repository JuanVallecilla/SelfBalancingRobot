// Compiles one sketch for the virtual board and exposes setup()/loop() plus a
// read-only "probe" of its control variables for the simulator's readouts.
//
// Build with -DSKETCH='"path/to/sketch.ino"' and -DFW_ORIGINAL or -DFW_IMPROVED.
#include "Arduino.h"
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "NewPing.h"
#include "Wire.h"

#define EXPORT(name) extern "C" __attribute__((export_name(#name)))

void cost(double us);

// On the AVR a double is a 32-bit float; compile the sketch (and PID_v1) the same way.
#define double float

#ifdef FW_ORIGINAL
#define private public  // let the probe read PID_v1's integral and last compute time
#include "PID_v1.h"
#undef private
#endif

#include SKETCH

#undef double

EXPORT(sim_setup) void sim_setup() { setup(); }

EXPORT(sim_loop) void sim_loop() {
  loop();
  cost(3);  // main()'s for(;;) and serialEventRun() between loop() calls
}

// Probe layout, shared with web/src/sim/firmware.js
enum {
  P_ANGLE,      // the sketch's pitch reading (degrees, about 180 upright)
  P_TARGET,     // angle the controller is steering to
  P_COMMAND,    // controller output, -255..255
  P_SETPOINT,
  P_ACTIVE,     // 1 while the sketch is trying to balance
  P_TRIM,
  P_KP,
  P_KI,
  P_KD,
  P_DEADBAND,
  P_KSPEED,
  P_KTRIM,
  P_INTEGRAL,
  P_DISTANCE,   // cm, -1 if the sketch doesn't keep it
  P_READY,      // DMP initialised
  P_STEP,       // advances once per controller update
  P_COUNT
};
static float probe[P_COUNT];

EXPORT(sim_probe) float *sim_probe() {
#ifdef FW_ORIGINAL
  probe[P_ANGLE] = input;
  probe[P_TARGET] = setpoint;
  probe[P_COMMAND] = output;
  probe[P_SETPOINT] = setpoint;
  probe[P_ACTIVE] = (input > 150 && input < 195) ? 1 : 0;
  probe[P_TRIM] = 0;
  probe[P_KP] = pid.GetKp();
  probe[P_KI] = pid.GetKi();
  probe[P_KD] = pid.GetKd();
  probe[P_DEADBAND] = 0;
  probe[P_KSPEED] = 0;
  probe[P_KTRIM] = 0;
  probe[P_INTEGRAL] = pid.outputSum;
  probe[P_DISTANCE] = -1;
  probe[P_READY] = dmpReady;
  probe[P_STEP] = (float)pid.lastTime;
#else
  probe[P_ANGLE] = pitch;
  probe[P_TARGET] = target;
  probe[P_COMMAND] = command;
  probe[P_SETPOINT] = setpoint;
  probe[P_ACTIVE] = balancing;
  probe[P_TRIM] = trim;
  probe[P_KP] = Kp;
  probe[P_KI] = Ki;
  probe[P_KD] = Kd;
  probe[P_DEADBAND] = deadband;
  probe[P_KSPEED] = Kspeed;
  probe[P_KTRIM] = Ktrim;
  probe[P_INTEGRAL] = integral;
  probe[P_DISTANCE] = distanceCm;
  probe[P_READY] = dmpReady;
  probe[P_STEP] = (float)steps;
#endif
  return probe;
}

// The first version has no serial commands, so the simulator changes its
// constants directly, as if they had been edited and re-uploaded.
EXPORT(sim_poke) void sim_poke(int id, float value) {
#ifdef FW_ORIGINAL
  if (id == P_SETPOINT) setpoint = value;
  if (id == P_KP) Kp = value;
  if (id == P_KI) Ki = value;
  if (id == P_KD) Kd = value;
  pid.SetTunings(Kp, Ki, Kd);
#else
  (void)id;
  (void)value;
#endif
}
