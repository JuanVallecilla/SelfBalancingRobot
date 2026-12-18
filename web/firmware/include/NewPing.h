// Virtual Arduino: HC-SR04 through the NewPing API (blocking ping methods only).
// Timing follows NewPing 1.9: each ping blocks until the echo returns or the
// max-distance timeout passes, and a ping fired while the sensor is still
// finishing the previous echo returns 0 straight away.
#pragma once
#include "Arduino.h"

#define NO_ECHO 0
#define MAX_SENSOR_DISTANCE 500
#define US_ROUNDTRIP_CM 57
#define US_ROUNDTRIP_IN 146

class NewPing {
 public:
  NewPing(uint8_t trigger_pin, uint8_t echo_pin, unsigned int max_cm_distance = MAX_SENSOR_DISTANCE);
  unsigned int ping(unsigned int max_cm_distance = 0);
  unsigned long ping_cm(unsigned int max_cm_distance = 0);
  unsigned long ping_in(unsigned int max_cm_distance = 0);
  unsigned long ping_median(uint8_t it = 5, unsigned int max_cm_distance = 0);
  static unsigned int convert_cm(unsigned int echoTime);
  static unsigned int convert_in(unsigned int echoTime);

 private:
  void set_max_distance(unsigned int max_cm_distance);
  unsigned int _maxEchoTime;
};
