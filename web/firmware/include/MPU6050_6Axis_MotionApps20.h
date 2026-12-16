// Virtual Arduino: MPU-6050 with its DMP, emulated at the i2cdevlib API level.
//
// Once the DMP is enabled, a 42-byte packet lands in a 1024-byte FIFO every
// 10 ms, built from the simulated robot's orientation (quaternion, gyro and
// accelerometer in the same fixed-point layout as MotionApps 2.0). The FIFO
// overflows and sets the interrupt-status bits like the chip does, and each
// call costs the time its I2C transfer takes at the configured bus speed.
// The packet decoding helpers below do the same maths as i2cdevlib.
#pragma once
#include "Arduino.h"
#include "helper_3dmath.h"

#define MPU6050_INTERRUPT_FIFO_OFLOW_BIT 4
#define MPU6050_INTERRUPT_DMP_INT_BIT 1

class MPU6050 {
 public:
  MPU6050(uint8_t address = 0x68) { (void)address; }

  void initialize();
  bool testConnection();
  uint8_t getDeviceID();

  uint8_t dmpInitialize();
  void setDMPEnabled(bool enabled);
  uint16_t dmpGetFIFOPacketSize() { return 42; }

  void setXGyroOffset(int16_t offset);
  void setYGyroOffset(int16_t offset);
  void setZGyroOffset(int16_t offset);
  void setXAccelOffset(int16_t offset);
  void setYAccelOffset(int16_t offset);
  void setZAccelOffset(int16_t offset);

  uint8_t getIntStatus();
  uint16_t getFIFOCount();
  void getFIFOBytes(uint8_t *data, uint8_t length);
  void resetFIFO();
  uint8_t dmpGetCurrentFIFOPacket(uint8_t *data);

  uint8_t dmpGetQuaternion(int32_t *data, const uint8_t *packet = 0);
  uint8_t dmpGetQuaternion(int16_t *data, const uint8_t *packet = 0);
  uint8_t dmpGetQuaternion(Quaternion *q, const uint8_t *packet = 0);
  uint8_t dmpGetGyro(int32_t *data, const uint8_t *packet = 0);
  uint8_t dmpGetGyro(int16_t *data, const uint8_t *packet = 0);
  uint8_t dmpGetGyro(VectorInt16 *v, const uint8_t *packet = 0);
  uint8_t dmpGetAccel(int16_t *data, const uint8_t *packet = 0);
  uint8_t dmpGetAccel(VectorInt16 *v, const uint8_t *packet = 0);
  uint8_t dmpGetGravity(VectorFloat *v, Quaternion *q);
  uint8_t dmpGetYawPitchRoll(float *data, Quaternion *q, VectorFloat *gravity);
  uint8_t dmpGetEuler(float *data, Quaternion *q);
};
