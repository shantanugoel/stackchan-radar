// compass.h — IMU magnetometer compass (device-only). Provides a tilt-compensated
// heading and a figure-8 magnetometer calibration backed by M5Unified's offset
// store (persisted to NVS). Pure heading math lives in heading.h.
#pragma once
#include <cstdint>

class Compass {
 public:
  void begin();                                  // detect IMU, load saved offsets
  bool available() const { return available_; }  // IMU present
  bool magValid()  const;                        // magnetometer producing fresh data

  void   update();                               // read IMU, refresh heading
  double faceHeadingDeg() const { return faceHeading_; }  // 0..360 (offset/invert applied)
  // Figure-8 magnetometer calibration: rotate the device while this runs.
  void startCalibration(uint32_t durationMs, uint32_t nowMs);
  void service(uint32_t nowMs);                  // call each loop; finalizes + saves
  bool calibrating() const { return calibrating_; }
  int  secondsLeft(uint32_t nowMs) const;

 private:
  bool     available_  = false;
  bool     magValid_   = false;
  bool     calibrating_ = false;
  uint32_t calibEndMs_ = 0;
  uint32_t lastMagMs_  = 0;
  double   faceHeading_ = 0.0;
};
