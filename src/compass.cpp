// compass.cpp — M5Unified IMU-backed compass implementation.
#include "compass.h"
#include <M5Unified.h>
#include <cmath>
#include "config.h"
#include "heading.h"

void Compass::begin() {
  available_ = M5.Imu.isEnabled();
  if (available_) {
    M5.Imu.loadOffsetFromNVS();  // restore any saved magnetometer calibration
  }
}

void Compass::update() {
  if (!available_) return;
  auto mask = M5.Imu.update();
  if (!mask) return;
  if ((uint32_t)mask & (uint32_t)m5::IMU_Class::sensor_mask_mag) magValid_ = true;
  if (!magValid_) return;

  auto d = M5.Imu.getImuData();
  double h = heading::tiltCompensatedHeading(d.accel.x, d.accel.y, d.accel.z,
                                             d.mag.x, d.mag.y, d.mag.z);
#if HEADING_INVERT
  h = 360.0 - h;
#endif
  h += HEADING_OFFSET_DEG;
  h = std::fmod(std::fmod(h, 360.0) + 360.0, 360.0);
  faceHeading_ = h;
}

void Compass::startCalibration(uint32_t durationMs, uint32_t nowMs) {
  if (!available_) return;
  M5.Imu.setCalibration(0, 0, MAG_CALIB_STRENGTH);  // magnetometer only
  calibEndMs_ = nowMs + durationMs;
  calibrating_ = true;
}

void Compass::service(uint32_t nowMs) {
  if (!calibrating_) return;
  if ((int32_t)(nowMs - calibEndMs_) >= 0) {
    M5.Imu.saveOffsetToNVS();
    M5.Imu.setCalibration(0, 0, 0);  // stop adjusting; freeze the result
    calibrating_ = false;
  }
}

int Compass::secondsLeft(uint32_t nowMs) const {
  if (!calibrating_) return 0;
  int32_t ms = (int32_t)(calibEndMs_ - nowMs);
  return ms > 0 ? (ms + 999) / 1000 : 0;
}
