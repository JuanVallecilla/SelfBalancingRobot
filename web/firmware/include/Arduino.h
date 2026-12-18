// Virtual Arduino Mega 2560 for the browser simulator.
//
// Just enough of the Arduino API for selfBalance.ino to compile to WebAssembly
// unchanged. Every call that takes time on the real board (pin writes, I2C,
// serial, ultrasonic pings, delays) advances a virtual clock, and the physics
// model in JavaScript catches up to that clock, so loop timing behaves like the
// real 16 MHz board. Pure arithmetic in the sketch is treated as free.
#pragma once

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef bool boolean;
typedef uint8_t byte;
typedef uint16_t word;

#define HIGH 0x1
#define LOW 0x0
#define INPUT 0x0
#define OUTPUT 0x1
#define INPUT_PULLUP 0x2
#define CHANGE 1
#define FALLING 2
#define RISING 3
#define LED_BUILTIN 13
#define DEC 10
#define HEX 16
#define OCT 8
#define BIN 2

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define PI 3.1415926535897932384626433832795
#define HALF_PI 1.5707963267948966192313216916398
#define TWO_PI 6.283185307179586476925286766559
#define DEG_TO_RAD 0.017453292519943295769236907684886
#define RAD_TO_DEG 57.295779513082320876798154814105

// Same macros as the AVR core, so the sketch's maths matches the board.
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define abs(x) ((x) > 0 ? (x) : -(x))
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
#define sq(x) ((x) * (x))
#define radians(deg) ((deg) * DEG_TO_RAD)
#define degrees(rad) ((rad) * RAD_TO_DEG)
#define lowByte(w) ((uint8_t)((w) & 0xff))
#define highByte(w) ((uint8_t)((w) >> 8))
#define bitRead(value, bit) (((value) >> (bit)) & 0x01)

class __FlashStringHelper;
#define F(string_literal) (reinterpret_cast<const __FlashStringHelper *>(string_literal))
#define PSTR(s) (s)
#define PROGMEM
#define pgm_read_byte(addr) (*(const uint8_t *)(addr))

unsigned long millis();
unsigned long micros();
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t value);
int digitalRead(uint8_t pin);
void analogWrite(uint8_t pin, int value);
int analogRead(uint8_t pin);
void attachInterrupt(uint8_t interruptNum, void (*isr)(void), int mode);
void detachInterrupt(uint8_t interruptNum);
void interrupts();
void noInterrupts();
#define digitalPinToInterrupt(p) \
  ((p) == 2 ? 0 : ((p) == 3 ? 1 : ((p) >= 18 && (p) <= 21 ? 23 - (p) : -1)))

// I2C clock divider register, written directly by some sketches ("TWBR = 24").
extern volatile uint8_t TWBR;

// ---------------------------------------------------------------------------
// Print / Stream / HardwareSerial (number formatting matches the AVR core)
// ---------------------------------------------------------------------------
class Print {
 public:
  virtual size_t write(uint8_t c) = 0;
  virtual size_t write(const uint8_t *buffer, size_t size);
  size_t write(const char *str) { return str ? write((const uint8_t *)str, strlen(str)) : 0; }
  virtual int availableForWrite() { return 0; }

  size_t print(const __FlashStringHelper *s);
  size_t print(const char s[]);
  size_t print(char c);
  size_t print(unsigned char n, int base = DEC);
  size_t print(int n, int base = DEC);
  size_t print(unsigned int n, int base = DEC);
  size_t print(long n, int base = DEC);
  size_t print(unsigned long n, int base = DEC);
  size_t print(double n, int digits = 2);

  size_t println(const __FlashStringHelper *s);
  size_t println(const char s[]);
  size_t println(char c);
  size_t println(unsigned char n, int base = DEC);
  size_t println(int n, int base = DEC);
  size_t println(unsigned int n, int base = DEC);
  size_t println(long n, int base = DEC);
  size_t println(unsigned long n, int base = DEC);
  size_t println(double n, int digits = 2);
  size_t println(void);

 private:
  size_t printNumber(unsigned long n, uint8_t base);
  size_t printFloat(double number, uint8_t digits);
};

class Stream : public Print {
 public:
  virtual int available() = 0;
  virtual int read() = 0;
  virtual int peek() = 0;
};

class HardwareSerial : public Stream {
 public:
  void begin(unsigned long baud);
  void begin(unsigned long baud, uint8_t config) { (void)config; begin(baud); }
  void end();
  int available() override;
  int read() override;
  int peek() override;
  int availableForWrite() override;
  void flush();
  size_t write(uint8_t c) override;
  using Print::write;
  operator bool() { return true; }
};

extern HardwareSerial Serial;
