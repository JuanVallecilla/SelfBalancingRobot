// Virtual Arduino: the small vector/quaternion types the MPU-6050 DMP API uses.
#pragma once
#include "Arduino.h"

class Quaternion {
 public:
  float w, x, y, z;
  Quaternion() : w(1), x(0), y(0), z(0) {}
  Quaternion(float nw, float nx, float ny, float nz) : w(nw), x(nx), y(ny), z(nz) {}
  Quaternion getProduct(Quaternion q) {
    return Quaternion(w * q.w - x * q.x - y * q.y - z * q.z,
                      w * q.x + x * q.w + y * q.z - z * q.y,
                      w * q.y - x * q.z + y * q.w + z * q.x,
                      w * q.z + x * q.y - y * q.x + z * q.w);
  }
  Quaternion getConjugate() { return Quaternion(w, -x, -y, -z); }
  float getMagnitude() { return sqrt(w * w + x * x + y * y + z * z); }
  void normalize() {
    float m = getMagnitude();
    w /= m; x /= m; y /= m; z /= m;
  }
  Quaternion getNormalized() {
    Quaternion r(w, x, y, z);
    r.normalize();
    return r;
  }
};

class VectorInt16 {
 public:
  int16_t x, y, z;
  VectorInt16() : x(0), y(0), z(0) {}
  VectorInt16(int16_t nx, int16_t ny, int16_t nz) : x(nx), y(ny), z(nz) {}
};

class VectorFloat {
 public:
  float x, y, z;
  VectorFloat() : x(0), y(0), z(0) {}
  VectorFloat(float nx, float ny, float nz) : x(nx), y(ny), z(nz) {}
  float getMagnitude() { return sqrt(x * x + y * y + z * z); }
};
