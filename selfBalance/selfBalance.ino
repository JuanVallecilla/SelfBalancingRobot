/*
  Self-balancing robot
  Arduino Mega 2560 + MPU-6050 (DMP) + L298N + two 6 V 280 RPM gear motors + HC-SR04

  Every time the MPU-6050's DMP finishes an orientation sample (100 times a second)
  the sketch runs one control step:

    1. pitch    <- DMP quaternion, about 180 when upright (same scale as the first version)
    2. target   <- setpoint + learned trim + speed term   (slow outer loop: stops it wandering)
    3. command  <- PID(target - pitch)                     (same maths and units as PID_v1)
    4. motors   <- command lifted past the deadband        (gear motors ignore small PWM values)

  The motors cut out when the robot falls over and come back on when you stand it up.

  Live tuning: open the Serial Monitor at 115200 baud (line ending "Newline") and send
  "?" for the commands. Nothing is stored on the board: when you like the numbers, send
  "?" and paste the printed block over the defaults below.

  The browser simulator in /web compiles this exact file to WebAssembly and runs it
  against a physics model of the robot, so changes can be tried there first.

  Libraries: I2Cdev + MPU6050 (https://github.com/jrowberg/i2cdevlib, or "MPU6050" by
  Electronic Cats in the Library Manager) and NewPing.
*/

#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include <NewPing.h>

// ---------------------------------------------------------------------------
// Tuning defaults (change them live over Serial, see printHelp())
// ---------------------------------------------------------------------------
float setpoint = 181.0;  // pitch reading when the robot is balanced: hold it there and send "sp"
float Kp = 18.0;         // PWM per degree of tilt
float Ki = 140.0;        // PWM per degree, per second
float Kd = 1.2;          // PWM per degree/second
float deadband = 30;     // smallest PWM that turns the wheels; added to every non-zero command
float Kspeed = 0.02;     // degrees of lean per PWM of average drive (damps rolling away)
float Ktrim = 0.03;      // how fast the true balance point is learned (degrees per PWM-second)

// Safety
const float FALL_ANGLE = 30;          // degrees from the setpoint: beyond this the motors cut out
const float ARM_ANGLE = 8;            // stand it up to within this many degrees to start again
const float STUCK_ANGLE = 15;         // leaning this far...
const unsigned long STUCK_MS = 1000;  // ...for this long (resting against something) also cuts out
const float MAX_TRIM = 5;             // limit on the learned balance-point correction, degrees

// ---------------------------------------------------------------------------
// Wiring (unchanged from the first version)
// ---------------------------------------------------------------------------
const uint8_t PIN_ENA = 10;  // L298N ENA (PWM)
const uint8_t PIN_IN1 = 7;
const uint8_t PIN_IN2 = 8;
const uint8_t PIN_ENB = 9;   // L298N ENB (PWM)
const uint8_t PIN_IN3 = 6;
const uint8_t PIN_IN4 = 5;
const uint8_t PIN_TRIG = 12; // HC-SR04
const uint8_t PIN_ECHO = 13;

// MPU-6050 calibration offsets (from the 42bots auto-calibration sketch)
const int16_t GYRO_OFFSET[3] = {126, 1, 12};
const int16_t ACCEL_OFFSET[3] = {-1488, -723, 1100};

const float DMP_PERIOD = 0.01;         // the DMP delivers a sample every 10 ms (100 Hz)
const uint16_t MAX_FIFO_BACKLOG = 168; // more than 4 samples waiting: drop them and resync
const float SPEED_TAU = 0.3;           // seconds of smoothing on the drive command

MPU6050 mpu;
NewPing sonar(PIN_TRIG, PIN_ECHO, 80);  // 80 cm max keeps each ping under ~5 ms

bool dmpReady = false;
uint16_t packetSize = 42;
uint8_t fifoBuffer[64];
bool imuResynced = true;  // the next sample follows a gap, so skip one derivative

// Controller state
float pitch = 0;       // latest pitch reading, degrees (+180)
float target = 0;      // angle the PID is steering to
float command = 0;     // PID output, -255..255 (before the deadband)
float integral = 0;
float lastPitch = 0;
float speed = 0;       // smoothed command: roughly proportional to wheel speed
float trim = 0;        // learned correction to the setpoint
bool balancing = false;
unsigned long uprightMs = 0;  // last time the robot was within STUCK_ANGLE
unsigned long steps = 0;      // control steps since power-on

// Extras
unsigned int distanceCm = 0;  // HC-SR04 reading, 0 = nothing within 80 cm
bool telemetry = true;
int testPwm = 0;              // "motor" command: spin the wheels while not balancing
unsigned long testUntil = 0;
char cmdBuf[32];
uint8_t cmdLen = 0;

// ---------------------------------------------------------------------------
// Motors
// ---------------------------------------------------------------------------

// dir > 0 drives like the first version's Reverse() (IN1/IN3 high),
// dir < 0 like Forward() (IN2/IN4 high), 0 lets the wheels coast.
void setMotors(int dir, int pwm) {
  digitalWrite(PIN_IN1, dir > 0 ? HIGH : LOW);
  digitalWrite(PIN_IN2, dir < 0 ? HIGH : LOW);
  digitalWrite(PIN_IN3, dir > 0 ? HIGH : LOW);
  digitalWrite(PIN_IN4, dir < 0 ? HIGH : LOW);
  analogWrite(PIN_ENA, dir ? pwm : 0);
  analogWrite(PIN_ENB, dir ? pwm : 0);
}

void stopMotors() {
  setMotors(0, 0);
}

// Positive command turns the wheels the same way as the first version's positive PID output.
void driveMotors(float cmd) {
  int pwm = (int)(fabs(cmd) + 0.5);
  if (pwm == 0) {
    stopMotors();
    return;
  }
  pwm = min(pwm + (int)deadband, 255);
  setMotors(cmd > 0 ? 1 : -1, pwm);
}

// ---------------------------------------------------------------------------
// IMU
// ---------------------------------------------------------------------------

// Reads every sample waiting in the DMP FIFO and keeps the newest in `pitch`.
// Returns how many samples arrived (0 = nothing new yet).
uint8_t readImu() {
  uint16_t count = mpu.getFIFOCount();
  if (count < packetSize) return 0;
  if (count > MAX_FIFO_BACKLOG) {  // fell far behind or the FIFO overflowed: start clean
    mpu.resetFIFO();
    imuResynced = true;
    return 0;
  }
  uint8_t samples = 0;
  while (count >= packetSize) {
    mpu.getFIFOBytes(fifoBuffer, packetSize);
    count -= packetSize;
    samples++;
  }
  Quaternion q;
  VectorFloat gravity;
  float ypr[3];
  mpu.dmpGetQuaternion(&q, fifoBuffer);
  mpu.dmpGetGravity(&gravity, &q);
  mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
  pitch = ypr[1] * 180 / M_PI + 180;
  return samples;
}

// ---------------------------------------------------------------------------
// Control
// ---------------------------------------------------------------------------

void startBalancing() {
  balancing = true;
  integral = 0;  // no wind-up carried over from the fall
  speed = 0;
  command = 0;
  lastPitch = pitch;
  uprightMs = millis();
  Serial.println(F("# balancing"));
}

void fallOver(const __FlashStringHelper *why) {
  balancing = false;
  command = 0;
  stopMotors();
  Serial.print(F("# motors off: "));
  Serial.println(why);
}

void controlStep(float dt) {
  float tilt = pitch - setpoint;

  if (!balancing) {
    if (fabs(tilt) < ARM_ANGLE) {
      startBalancing();
    } else {
      target = setpoint + trim;
      if (testPwm && (long)(testUntil - millis()) > 0) {
        setMotors(testPwm > 0 ? 1 : -1, abs(testPwm));
      } else {
        testPwm = 0;
        stopMotors();
      }
      return;
    }
  }

  if (fabs(tilt) > FALL_ANGLE) {
    fallOver(F("fell over"));
    return;
  }
  if (fabs(tilt) < STUCK_ANGLE) {
    uprightMs = millis();
  } else if (millis() - uprightMs > STUCK_MS) {
    fallOver(F("stuck leaning"));
    return;
  }

  // Outer loop. A balanced robot holding still needs almost no drive, so a drive
  // command that stays one-sided means it is leaning off its true balance point:
  // lean the other way in proportion (damping) and slowly learn the offset (trim).
  speed += (command - speed) * dt / SPEED_TAU;
  trim = constrain(trim + Ktrim * speed * dt, -MAX_TRIM, MAX_TRIM);
  target = setpoint + trim + Kspeed * speed;

  // Inner loop: PID_v1 maths (P on error, I clamped to the output range,
  // D on the measurement), run in lock-step with the sensor.
  if (imuResynced) {
    lastPitch = pitch;
    imuResynced = false;
  }
  float error = target - pitch;
  integral = constrain(integral + Ki * error * dt, -255, 255);
  float rate = (pitch - lastPitch) / dt;
  lastPitch = pitch;
  command = constrain(Kp * error + integral - Kd * rate, -255, 255);
  driveMotors(command);
}

// ---------------------------------------------------------------------------
// Serial: telemetry and commands
// ---------------------------------------------------------------------------

// One line per 50 ms for the Serial Plotter: label:value pairs.
void printTelemetry() {
  if (Serial.availableForWrite() < 48) return;  // never block the control loop
  Serial.print(F("angle:"));
  Serial.print(pitch);
  Serial.print(F(" target:"));
  Serial.print(target);
  Serial.print(F(" pwm:"));
  Serial.print((int)command);
  Serial.print(F(" cm:"));
  Serial.println(distanceCm);
}

void printSettings() {
  Serial.println(F("// paste over the defaults in selfBalance.ino"));
  Serial.print(F("float setpoint = ")); Serial.print(setpoint, 2); Serial.println(';');
  Serial.print(F("float Kp = ")); Serial.print(Kp, 2); Serial.println(';');
  Serial.print(F("float Ki = ")); Serial.print(Ki, 2); Serial.println(';');
  Serial.print(F("float Kd = ")); Serial.print(Kd, 3); Serial.println(';');
  Serial.print(F("float deadband = ")); Serial.print(deadband, 0); Serial.println(';');
  Serial.print(F("float Kspeed = ")); Serial.print(Kspeed, 4); Serial.println(';');
  Serial.print(F("float Ktrim = ")); Serial.print(Ktrim, 4); Serial.println(';');
  Serial.print(F("// learned trim ")); Serial.print(trim, 2);
  Serial.print(F(" deg, setpoint + trim = ")); Serial.println(setpoint + trim, 2);
}

void printHelp() {
  Serial.println(F("# commands: kp <n>  ki <n>  kd <n>  sp [n]  db <n>  ks <n>  kt <n>  log 0|1  motor <pwm>  ?"));
  Serial.println(F("#   sp with no number: use the current angle (hold the robot at its balance point first)"));
  Serial.println(F("#   motor <pwm>: spin the wheels for 1 s while not balancing (find the deadband)"));
}

// Short confirmation so a command sent mid-balance never stalls the loop.
void printValue(const char *name, float value, int digits) {
  Serial.print(F("# "));
  Serial.print(name);
  Serial.print(' ');
  Serial.println(value, digits);
}

void runCommand(char *line) {
  char *name = strtok(line, " =");
  char *arg = strtok(NULL, " =");
  if (!name) return;
  bool hasArg = arg != NULL;
  float value = hasArg ? atof(arg) : 0;

  if (!strcmp(name, "kp") && hasArg) {
    Kp = max(value, 0.0f);
    printValue(name, Kp, 2);
  }
  else if (!strcmp(name, "ki") && hasArg) {
    Ki = max(value, 0.0f);
    printValue(name, Ki, 2);
  }
  else if (!strcmp(name, "kd") && hasArg) {
    Kd = max(value, 0.0f);
    printValue(name, Kd, 3);
  }
  else if (!strcmp(name, "sp")) {
    setpoint = hasArg ? value : pitch;
    trim = 0;
    printValue(name, setpoint, 2);
  }
  else if (!strcmp(name, "db") && hasArg) {
    deadband = constrain(value, 0, 200);
    printValue(name, deadband, 0);
  }
  else if (!strcmp(name, "ks") && hasArg) {
    Kspeed = value;
    printValue(name, Kspeed, 4);
  }
  else if (!strcmp(name, "kt") && hasArg) {
    Ktrim = value;
    if (Ktrim == 0) trim = 0;
    printValue(name, Ktrim, 4);
  }
  else if (!strcmp(name, "log")) telemetry = !hasArg || value != 0;
  else if (!strcmp(name, "motor") && hasArg) {
    if (balancing) {
      Serial.println(F("# lay the robot down first: motor only runs while not balancing"));
    } else {
      testPwm = constrain((int)value, -255, 255);
      testUntil = millis() + 1000;
    }
  }
  else if (!strcmp(name, "?") || !strcmp(name, "help")) {
    printSettings();
    printHelp();
  }
  else printHelp();
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen) {
        cmdBuf[cmdLen] = 0;
        runCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

// ---------------------------------------------------------------------------

void setup() {
  // Motor pins first so the wheels stay still while everything else starts up.
  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_ENB, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  stopMotors();

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
  Wire.begin();
  Wire.setClock(400000);
#elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
  Fastwire::setup(400, true);
#endif

  Serial.begin(115200);
  Serial.println(F("# self-balancing robot"));

  mpu.initialize();
  if (!mpu.testConnection()) Serial.println(F("# MPU6050 not responding: check SDA/SCL wiring"));

  uint8_t status = mpu.dmpInitialize();
  mpu.setXGyroOffset(GYRO_OFFSET[0]);
  mpu.setYGyroOffset(GYRO_OFFSET[1]);
  mpu.setZGyroOffset(GYRO_OFFSET[2]);
  mpu.setXAccelOffset(ACCEL_OFFSET[0]);
  mpu.setYAccelOffset(ACCEL_OFFSET[1]);
  mpu.setZAccelOffset(ACCEL_OFFSET[2]);

  if (status != 0) {
    // 1 = initial memory load failed, 2 = DMP configuration updates failed
    Serial.print(F("# DMP init failed (code "));
    Serial.print(status);
    Serial.println(F("): motors stay off"));
    return;
  }
  mpu.setDMPEnabled(true);
  packetSize = mpu.dmpGetFIFOPacketSize();
  mpu.resetFIFO();
  dmpReady = true;

  printSettings();
  printHelp();
  Serial.println(F("# stand the robot up to start"));
}

void loop() {
  readSerial();
  if (!dmpReady) return;

  uint8_t samples = readImu();
  if (!samples) return;

  controlStep(samples * DMP_PERIOD);
  steps++;

  // Slow jobs run right after a control step, inside the 10 ms before the next sample.
  if (steps % 10 == 0) distanceCm = sonar.ping_cm();
  else if (telemetry && steps % 5 == 2) printTelemetry();
}
