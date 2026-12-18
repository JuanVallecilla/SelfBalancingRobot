// Virtual Arduino: I2C bus. Only the clock speed matters to the simulator,
// because it sets how long each MPU-6050 register read takes.
#pragma once
#include "Arduino.h"

class TwoWire {
 public:
  void begin();
  void setClock(uint32_t hz);
};

extern TwoWire Wire;
