// Virtual Arduino Mega 2560: clock, pins, serial port, I2C, MPU-6050 and HC-SR04.
//
// The board keeps a virtual clock in microseconds. Anything that takes time on
// the real hardware calls cost(), which moves the clock forward and lets the
// JavaScript physics model catch up (env.advance). Sensor data flows the other
// way: the physics queues a DMP sample every 10 ms (env.dmpTake) and answers
// ultrasonic pings (env.sonarCm). Motor outputs are read by JavaScript straight
// from the pin table (sim_pins).
#include "Arduino.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "NewPing.h"
#include "Wire.h"

#define IMPORT(name) __attribute__((import_module("env"), import_name(#name)))
#define EXPORT(name) extern "C" __attribute__((export_name(#name)))

extern "C" {
IMPORT(advance) void js_advance(double nowUs);
IMPORT(dmpTake) int js_dmp_take(float *sample);  // qw qx qy qz, gyro xyz (deg/s), accel xyz (g)
IMPORT(sonarCm) double js_sonar_cm();             // distance along the beam, < 0 = nothing in range
IMPORT(serialTx) void js_serial_tx(const char *bytes, int length);
}

// Pure virtual calls never happen here; defining this avoids pulling in libc++abi.
extern "C" void __cxa_pure_virtual() {}

// ---------------------------------------------------------------------------
// Clock and interrupts
// ---------------------------------------------------------------------------
static double nowUs = 0;
static void (*isr[6])(void);
static uint8_t isrPending = 0;
static bool interruptsEnabled = true;
static bool inIsr = false;
static bool intWired = true;  // MPU-6050 INT pin connected to Arduino pin 2

static void pullDmpSamples();

static void runPendingIsrs() {
  if (!interruptsEnabled || inIsr) return;
  inIsr = true;
  while (isrPending) {
    for (int i = 0; i < 6; i++) {
      if ((isrPending & (1 << i)) && isr[i]) {
        isrPending &= ~(1 << i);
        isr[i]();
      } else {
        isrPending &= ~(1 << i);
      }
    }
  }
  inIsr = false;
}

void cost(double us) {
  nowUs += us;
  js_advance(nowUs);
  pullDmpSamples();
  runPendingIsrs();
}

unsigned long millis() {
  cost(1);
  return (unsigned long)(nowUs / 1000.0);
}

unsigned long micros() {
  cost(1);
  return ((unsigned long)nowUs) & ~3UL;  // 4 us resolution at 16 MHz
}

void delay(unsigned long ms) {
  // In small steps so the physics and interrupts keep running.
  while (ms--) cost(1000);
}

void delayMicroseconds(unsigned int us) { cost(us); }

void interrupts() {
  interruptsEnabled = true;
  runPendingIsrs();
}

void noInterrupts() { interruptsEnabled = false; }

void attachInterrupt(uint8_t n, void (*fn)(void), int mode) {
  (void)mode;
  if (n < 6) isr[n] = fn;
  cost(4);
}

void detachInterrupt(uint8_t n) {
  if (n < 6) isr[n] = 0;
}

// ---------------------------------------------------------------------------
// Pins. JavaScript reads this table to drive the simulated L298N.
// ---------------------------------------------------------------------------
struct PinState {
  uint8_t mode;         // INPUT / OUTPUT / INPUT_PULLUP
  uint8_t level;        // output latch (on an INPUT pin: 1 = pull-up on)
  uint8_t pwm;          // analogWrite duty 1..254, 0 = plain digital
  uint8_t inputWrites;  // digitalWrite() calls on a pin left as INPUT (saturates)
};
static PinState pins[70];

static bool isPwmPin(uint8_t p) { return (p >= 2 && p <= 13) || (p >= 44 && p <= 46); }

void pinMode(uint8_t p, uint8_t mode) {
  cost(4);
  if (p >= 70) return;
  pins[p].mode = mode;
  if (mode == INPUT) pins[p].level = 0;
  if (mode == INPUT_PULLUP) pins[p].level = 1;
}

void digitalWrite(uint8_t p, uint8_t value) {
  cost(5);
  if (p >= 70) return;
  pins[p].pwm = 0;
  pins[p].level = value ? 1 : 0;
  if (pins[p].mode != OUTPUT && pins[p].inputWrites < 255) pins[p].inputWrites++;
}

int digitalRead(uint8_t p) {
  cost(4);
  return p < 70 ? pins[p].level : 0;
}

void analogWrite(uint8_t p, int value) {
  cost(9);
  if (p >= 70) return;
  pins[p].mode = OUTPUT;  // the AVR core does this too
  if (value <= 0 || (!isPwmPin(p) && value < 128)) {
    pins[p].pwm = 0;
    pins[p].level = 0;
  } else if (value >= 255 || !isPwmPin(p)) {
    pins[p].pwm = 0;
    pins[p].level = 1;
  } else {
    pins[p].pwm = (uint8_t)value;
  }
}

int analogRead(uint8_t p) {
  (void)p;
  cost(112);
  return 0;
}

// ---------------------------------------------------------------------------
// Serial: 64-byte transmit buffer drained at the baud rate, like HardwareSerial.
// ---------------------------------------------------------------------------
HardwareSerial Serial;
static double byteUs = 0;  // 0 until Serial.begin()
static double txBusyUntil = 0;
static char txOut[256];
static int txOutLength = 0;
static uint8_t rxRing[64];
static int rxHead = 0, rxCount = 0;
static char rxStaging[256];

static void flushTxToJs() {
  if (txOutLength) js_serial_tx(txOut, txOutLength);
  txOutLength = 0;
}

void HardwareSerial::begin(unsigned long baud) {
  byteUs = 10e6 / (double)baud;  // start + 8 data + stop bits
  cost(20);
}

void HardwareSerial::end() { byteUs = 0; }

size_t HardwareSerial::write(uint8_t c) {
  if (!byteUs) return 1;
  cost(4);
  double queued = (txBusyUntil - nowUs) / byteUs;  // bytes still waiting, incl. the one being sent
  if (queued > 64) cost((queued - 64) * byteUs);   // buffer full: block until there is room
  txBusyUntil = (txBusyUntil > nowUs ? txBusyUntil : nowUs) + byteUs;
  txOut[txOutLength++] = (char)c;
  if (c == '\n' || txOutLength == (int)sizeof(txOut)) flushTxToJs();
  return 1;
}

int HardwareSerial::availableForWrite() {
  if (!byteUs) return 0;
  double queued = (txBusyUntil - nowUs) / byteUs;
  int used = queued > 1 ? (int)ceil(queued) - 1 : 0;
  return used >= 63 ? 0 : 63 - used;
}

void HardwareSerial::flush() {
  if (txBusyUntil > nowUs) cost(txBusyUntil - nowUs);
}

int HardwareSerial::available() {
  cost(1);
  return rxCount;
}

int HardwareSerial::read() {
  cost(2);
  if (!rxCount) return -1;
  uint8_t c = rxRing[rxHead];
  rxHead = (rxHead + 1) % 64;
  rxCount--;
  return c;
}

int HardwareSerial::peek() { return rxCount ? rxRing[rxHead] : -1; }

// ---------------------------------------------------------------------------
// Print: same output format as the AVR core.
// ---------------------------------------------------------------------------
size_t Print::write(const uint8_t *buffer, size_t size) {
  size_t n = 0;
  while (size--) n += write(*buffer++);
  return n;
}

size_t Print::print(const __FlashStringHelper *s) { return write((const char *)s); }
size_t Print::print(const char s[]) { return write(s); }
size_t Print::print(char c) { return write((uint8_t)c); }
size_t Print::print(unsigned char n, int base) { return print((unsigned long)n, base); }
size_t Print::print(int n, int base) { return print((long)n, base); }
size_t Print::print(unsigned int n, int base) { return print((unsigned long)n, base); }

size_t Print::print(long n, int base) {
  if (base == 0) return write((uint8_t)n);
  if (base == 10 && n < 0) return print('-') + printNumber((unsigned long)(-n), 10);
  return printNumber((unsigned long)n, (uint8_t)base);
}

size_t Print::print(unsigned long n, int base) {
  if (base == 0) return write((uint8_t)n);
  return printNumber(n, (uint8_t)base);
}

size_t Print::print(double n, int digits) { return printFloat(n, (uint8_t)digits); }

size_t Print::println(void) { return write("\r\n"); }
size_t Print::println(const __FlashStringHelper *s) { return print(s) + println(); }
size_t Print::println(const char s[]) { return print(s) + println(); }
size_t Print::println(char c) { return print(c) + println(); }
size_t Print::println(unsigned char n, int base) { return print(n, base) + println(); }
size_t Print::println(int n, int base) { return print(n, base) + println(); }
size_t Print::println(unsigned int n, int base) { return print(n, base) + println(); }
size_t Print::println(long n, int base) { return print(n, base) + println(); }
size_t Print::println(unsigned long n, int base) { return print(n, base) + println(); }
size_t Print::println(double n, int digits) { return print(n, digits) + println(); }

size_t Print::printNumber(unsigned long n, uint8_t base) {
  char digits[sizeof(unsigned long) * 8 + 1];
  int i = 0;
  if (base < 2) base = 10;
  do {
    unsigned long d = n % base;
    digits[i++] = (char)(d < 10 ? '0' + d : 'A' + d - 10);
    n /= base;
  } while (n);
  size_t written = 0;
  while (i) written += write((uint8_t)digits[--i]);
  return written;
}

size_t Print::printFloat(double value, uint8_t digits) {
  // AVR doubles are 32-bit, so round and split in float like the board does.
  float number = (float)value;
  if (isnan(number)) return write("nan");
  if (isinf(number)) return write("inf");
  if (number > 4294967040.0f || number < -4294967040.0f) return write("ovf");
  size_t written = 0;
  if (number < 0) {
    written += print('-');
    number = -number;
  }
  float rounding = 0.5f;
  for (uint8_t i = 0; i < digits; i++) rounding /= 10.0f;
  number += rounding;
  unsigned long whole = (unsigned long)number;
  float rest = number - (float)whole;
  written += printNumber(whole, 10);
  if (digits > 0) written += print('.');
  while (digits-- > 0) {
    rest *= 10.0f;
    unsigned int d = (unsigned int)rest;
    written += printNumber(d, 10);
    rest -= d;
  }
  return written;
}

// ---------------------------------------------------------------------------
// I2C bus timing
// ---------------------------------------------------------------------------
volatile uint8_t TWBR = 72;  // 100 kHz, what Wire.begin() sets
TwoWire Wire;

void TwoWire::begin() {
  TWBR = 72;
  cost(10);
}

void TwoWire::setClock(uint32_t hz) {
  long twbr = ((16000000L / (long)hz) - 16) / 2;
  TWBR = (uint8_t)(twbr < 0 ? 0 : (twbr > 255 ? 255 : twbr));
  cost(2);
}

// SCL = F_CPU / (16 + 2 * TWBR). Each byte is 9 clocks; the Wire library adds
// a few microseconds of interrupt handling per byte and per transaction.
static void i2cTransfer(int bytesOnWire) {
  double hz = 16e6 / (16.0 + 2.0 * TWBR);
  cost(bytesOnWire * 9 * 1e6 / hz + 18 + 5 * bytesOnWire);
}

static void i2cRead(int length) {  // I2Cdev reads in chunks of the 32-byte Wire buffer
  while (length > 0) {
    int chunk = length > 32 ? 32 : length;
    i2cTransfer(3 + chunk);
    length -= chunk;
  }
}

static void i2cWrite(int length) { i2cTransfer(2 + length); }
static void i2cWriteBit() {  // read-modify-write of one register
  i2cRead(1);
  i2cWrite(1);
}

// ---------------------------------------------------------------------------
// MPU-6050 with DMP (MotionApps 2.0 packet layout)
// ---------------------------------------------------------------------------
static const int PACKET = 42;
static bool dmpEnabled = false;
static uint8_t fifo[1024];
static int fifoHead = 0, fifoCount = 0;
static uint8_t intStatus = 0;
static uint8_t lastFifoByte = 0;

static void put32(uint8_t *p, int32_t v) {
  p[0] = (uint8_t)(v >> 24);
  p[1] = (uint8_t)(v >> 16);
  p[2] = (uint8_t)(v >> 8);
  p[3] = (uint8_t)v;
}

static int32_t upper16(float value) {  // int16 reading stored in the top half of a 32-bit word
  long v = lroundf(value);
  if (v > 32767) v = 32767;
  if (v < -32768) v = -32768;
  return (int32_t)((uint32_t)(uint16_t)(int16_t)v << 16);
}

static void pushPacket(const float *s) {
  uint8_t p[PACKET] = {0};
  for (int i = 0; i < 4; i++) put32(p + 4 * i, (int32_t)lround((double)s[i] * 1073741824.0));  // Q30
  for (int i = 0; i < 3; i++) put32(p + 16 + 4 * i, upper16(s[4 + i] * 16.4f));  // +-2000 deg/s range
  for (int i = 0; i < 3; i++) put32(p + 28 + 4 * i, upper16(s[7 + i] * 8192.0f));  // DMP accel scale
  if (fifoCount + PACKET > 1024) {  // full: the oldest bytes are overwritten
    int drop = fifoCount + PACKET - 1024;
    fifoHead = (fifoHead + drop) % 1024;
    fifoCount -= drop;
    intStatus |= 1 << MPU6050_INTERRUPT_FIFO_OFLOW_BIT;
  }
  for (int i = 0; i < PACKET; i++) fifo[(fifoHead + fifoCount + i) % 1024] = p[i];
  fifoCount += PACKET;
  intStatus |= (1 << MPU6050_INTERRUPT_DMP_INT_BIT) | 1;
  if (intWired) isrPending |= 1;  // INT -> pin 2 -> external interrupt 0
}

static void pullDmpSamples() {
  float s[10];
  while (js_dmp_take(s)) {
    if (dmpEnabled) pushPacket(s);
  }
}

void MPU6050::initialize() {
  for (int i = 0; i < 4; i++) i2cWriteBit();  // clock source, gyro range, accel range, wake
}

uint8_t MPU6050::getDeviceID() {
  i2cRead(1);
  return 0x34;
}

bool MPU6050::testConnection() { return getDeviceID() == 0x34; }

uint8_t MPU6050::dmpInitialize() {
  // Reset, register setup and the 1929-byte DMP firmware upload with verify:
  // roughly 0.3 s on the real board.
  for (int i = 0; i < 30; i++) cost(10000);
  dmpEnabled = false;
  fifoCount = 0;
  return 0;
}

void MPU6050::setDMPEnabled(bool enabled) {
  i2cWriteBit();
  dmpEnabled = enabled;
}

void MPU6050::setXGyroOffset(int16_t) { i2cWrite(2); }
void MPU6050::setYGyroOffset(int16_t) { i2cWrite(2); }
void MPU6050::setZGyroOffset(int16_t) { i2cWrite(2); }
void MPU6050::setXAccelOffset(int16_t) { i2cWrite(2); }
void MPU6050::setYAccelOffset(int16_t) { i2cWrite(2); }
void MPU6050::setZAccelOffset(int16_t) { i2cWrite(2); }

uint8_t MPU6050::getIntStatus() {
  i2cRead(1);
  uint8_t s = intStatus;  // reading clears the status bits
  intStatus = 0;
  return s;
}

uint16_t MPU6050::getFIFOCount() {
  i2cRead(2);
  return (uint16_t)fifoCount;
}

void MPU6050::getFIFOBytes(uint8_t *data, uint8_t length) {
  i2cRead(length);
  for (int i = 0; i < length; i++) {
    if (fifoCount) {
      lastFifoByte = fifo[fifoHead];
      fifoHead = (fifoHead + 1) % 1024;
      fifoCount--;
    }
    data[i] = lastFifoByte;  // reading an empty FIFO repeats the last byte
  }
}

void MPU6050::resetFIFO() {
  i2cWriteBit();
  fifoHead = 0;
  fifoCount = 0;
}

uint8_t MPU6050::dmpGetCurrentFIFOPacket(uint8_t *data) {
  uint16_t count = getFIFOCount();
  if (count > 200) {
    resetFIFO();
    double giveUp = nowUs + 11000;
    while (!(count = getFIFOCount()) && nowUs < giveUp) {
    }
  }
  if (count < PACKET) return 0;
  uint8_t trash[32];
  while (count > PACKET) {
    int n = count - PACKET > 32 ? 32 : count - PACKET;
    getFIFOBytes(trash, (uint8_t)n);
    count -= n;
  }
  getFIFOBytes(data, PACKET);
  return 1;
}

static uint8_t defaultPacket[PACKET];
static const uint8_t *packetOrDefault(const uint8_t *packet) { return packet ? packet : defaultPacket; }

uint8_t MPU6050::dmpGetQuaternion(int32_t *data, const uint8_t *packet) {
  packet = packetOrDefault(packet);
  for (int i = 0; i < 4; i++) {
    const uint8_t *b = packet + 4 * i;
    data[i] = (int32_t)(((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3]);
  }
  return 0;
}

uint8_t MPU6050::dmpGetQuaternion(int16_t *data, const uint8_t *packet) {
  packet = packetOrDefault(packet);
  for (int i = 0; i < 4; i++) data[i] = (int16_t)((packet[4 * i] << 8) | packet[4 * i + 1]);
  return 0;
}

uint8_t MPU6050::dmpGetQuaternion(Quaternion *q, const uint8_t *packet) {
  int16_t qi[4];
  dmpGetQuaternion(qi, packet);
  q->w = (float)qi[0] / 16384.0f;
  q->x = (float)qi[1] / 16384.0f;
  q->y = (float)qi[2] / 16384.0f;
  q->z = (float)qi[3] / 16384.0f;
  cost(120);  // four float divisions on the AVR
  return 0;
}

uint8_t MPU6050::dmpGetGyro(int32_t *data, const uint8_t *packet) {
  packet = packetOrDefault(packet);
  for (int i = 0; i < 3; i++) {
    const uint8_t *b = packet + 16 + 4 * i;
    data[i] = (int32_t)(((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3]);
  }
  return 0;
}

uint8_t MPU6050::dmpGetGyro(int16_t *data, const uint8_t *packet) {
  packet = packetOrDefault(packet);
  for (int i = 0; i < 3; i++) data[i] = (int16_t)((packet[16 + 4 * i] << 8) | packet[17 + 4 * i]);
  return 0;
}

uint8_t MPU6050::dmpGetGyro(VectorInt16 *v, const uint8_t *packet) {
  int16_t g[3];
  dmpGetGyro(g, packet);
  v->x = g[0];
  v->y = g[1];
  v->z = g[2];
  return 0;
}

uint8_t MPU6050::dmpGetAccel(int16_t *data, const uint8_t *packet) {
  packet = packetOrDefault(packet);
  for (int i = 0; i < 3; i++) data[i] = (int16_t)((packet[28 + 4 * i] << 8) | packet[29 + 4 * i]);
  return 0;
}

uint8_t MPU6050::dmpGetAccel(VectorInt16 *v, const uint8_t *packet) {
  int16_t a[3];
  dmpGetAccel(a, packet);
  v->x = a[0];
  v->y = a[1];
  v->z = a[2];
  return 0;
}

uint8_t MPU6050::dmpGetGravity(VectorFloat *v, Quaternion *q) {
  v->x = 2 * (q->x * q->z - q->w * q->y);
  v->y = 2 * (q->w * q->x + q->y * q->z);
  v->z = q->w * q->w - q->x * q->x - q->y * q->y + q->z * q->z;
  cost(90);
  return 0;
}

uint8_t MPU6050::dmpGetYawPitchRoll(float *data, Quaternion *q, VectorFloat *gravity) {
  data[0] = atan2f(2 * q->x * q->y - 2 * q->w * q->z, 2 * q->w * q->w + 2 * q->x * q->x - 1);
  data[1] = atan2f(gravity->x, sqrtf(gravity->y * gravity->y + gravity->z * gravity->z));
  data[2] = atan2f(gravity->y, gravity->z);
  if (gravity->z < 0) data[1] = data[1] > 0 ? (float)PI - data[1] : -(float)PI - data[1];
  cost(500);  // three atan2 and a sqrt in software floating point
  return 0;
}

uint8_t MPU6050::dmpGetEuler(float *data, Quaternion *q) {
  data[0] = atan2f(2 * q->x * q->y - 2 * q->w * q->z, 2 * q->w * q->w + 2 * q->x * q->x - 1);
  data[1] = -asinf(2 * q->x * q->z + 2 * q->w * q->y);
  data[2] = atan2f(2 * q->y * q->z - 2 * q->w * q->x, 2 * q->w * q->w + 2 * q->z * q->z - 1);
  cost(500);
  return 0;
}

// ---------------------------------------------------------------------------
// HC-SR04 via NewPing
// ---------------------------------------------------------------------------
static double echoHighUntil = 0;  // the sensor holds ECHO high until this time

NewPing::NewPing(uint8_t trigger_pin, uint8_t echo_pin, unsigned int max_cm_distance) {
  (void)trigger_pin;
  (void)echo_pin;
  set_max_distance(max_cm_distance);
}

void NewPing::set_max_distance(unsigned int max_cm_distance) {
  unsigned int cm = max_cm_distance > MAX_SENSOR_DISTANCE ? MAX_SENSOR_DISTANCE : max_cm_distance;
  _maxEchoTime = (cm + 1) * US_ROUNDTRIP_CM;
}

unsigned int NewPing::ping(unsigned int max_cm_distance) {
  if (max_cm_distance > 0) set_max_distance(max_cm_distance);
  cost(18);                                  // 10 us trigger pulse plus setup
  if (nowUs < echoHighUntil) return NO_ECHO;  // previous echo still running: NewPing aborts
  double cm = js_sonar_cm();
  double echoUs = cm > 0 ? cm * 58.3 : 38000.0;  // no target: the module times out after ~38 ms
  cost(460);                                     // 40 kHz burst before ECHO goes high
  echoHighUntil = nowUs + echoUs;
  if (echoUs > _maxEchoTime) {
    cost(_maxEchoTime);
    return NO_ECHO;
  }
  cost(echoUs);
  return (unsigned int)(echoUs > 5 ? echoUs - 5 : 1);
}

unsigned int NewPing::convert_cm(unsigned int echoTime) {
  unsigned int cm = (echoTime + US_ROUNDTRIP_CM / 2) / US_ROUNDTRIP_CM;
  return cm ? cm : (echoTime ? 1 : 0);
}

unsigned int NewPing::convert_in(unsigned int echoTime) {
  unsigned int in = (echoTime + US_ROUNDTRIP_IN / 2) / US_ROUNDTRIP_IN;
  return in ? in : (echoTime ? 1 : 0);
}

unsigned long NewPing::ping_cm(unsigned int max_cm_distance) { return convert_cm(ping(max_cm_distance)); }
unsigned long NewPing::ping_in(unsigned int max_cm_distance) { return convert_in(ping(max_cm_distance)); }

unsigned long NewPing::ping_median(uint8_t it, unsigned int max_cm_distance) {
  unsigned int results[16];
  uint8_t n = 0;
  if (it > 16) it = 16;
  for (uint8_t i = 0; i < it; i++) {
    unsigned int t = ping(max_cm_distance);
    if (t) {
      uint8_t j = n++;
      while (j > 0 && results[j - 1] < t) {
        results[j] = results[j - 1];
        j--;
      }
      results[j] = t;
    }
    if (i + 1 < it) delay(29);
  }
  return n ? results[n >> 1] : NO_ECHO;
}

// ---------------------------------------------------------------------------
// Exports for the JavaScript side
// ---------------------------------------------------------------------------
EXPORT(sim_now) double sim_now() { return nowUs; }
EXPORT(sim_pins) PinState *sim_pins() { return pins; }
EXPORT(sim_rx_staging) char *sim_rx_staging() { return rxStaging; }
EXPORT(sim_set_int_wired) void sim_set_int_wired(int wired) { intWired = wired != 0; }
EXPORT(sim_flush_serial) void sim_flush_serial() { flushTxToJs(); }

// Bytes typed into the simulator's serial monitor (already copied to rxStaging).
// Like the real UART, anything beyond the 64-byte buffer is lost.
EXPORT(sim_rx_push) int sim_rx_push(int length) {
  int accepted = 0;
  for (int i = 0; i < length && i < (int)sizeof(rxStaging); i++) {
    if (rxCount >= 63) break;
    rxRing[(rxHead + rxCount) % 64] = (uint8_t)rxStaging[i];
    rxCount++;
    accepted++;
  }
  return accepted;
}
