// Virtual Arduino: stand-in for jrowberg's I2Cdev. The simulated MPU-6050 is
// emulated at the library API level (see MPU6050_6Axis_MotionApps20.h).
#pragma once
#include "Arduino.h"
#include "Wire.h"

#define I2CDEV_ARDUINO_WIRE 1
#define I2CDEV_BUILTIN_NBWIRE 2
#define I2CDEV_BUILTIN_FASTWIRE 3
#define I2CDEV_I2CMASTER_LIBRARY 4
#define I2CDEV_IMPLEMENTATION I2CDEV_ARDUINO_WIRE
