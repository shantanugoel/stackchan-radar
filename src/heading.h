// heading.h — pure, host-testable heading math for the IMU compass feature.
// No Arduino deps. The device-specific sensor reads live in compass.cpp.
#pragma once
#include <cmath>
#include "geo.h"

namespace heading {

// Tilt-compensated electronic compass (Freescale AN4248). Accelerometer gives
// gravity (roll/pitch); magnetometer gives the field. Units cancel in the
// ratios, so accel in g and mag in any consistent unit are both fine.
// Returns the heading in [0,360): with a level device and the field along +X
// this is 0 (North along +X). Real mounting offset/sign is corrected in
// compass.cpp via HEADING_OFFSET_DEG / HEADING_INVERT.
inline double tiltCompensatedHeading(double ax, double ay, double az,
                                     double mx, double my, double mz) {
  const double phi   = std::atan2(ay, az);                                // roll
  const double theta = std::atan2(-ax, ay * std::sin(phi) + az * std::cos(phi)); // pitch
  const double bfy = mz * std::sin(phi) - my * std::cos(phi);
  const double bfx = mx * std::cos(theta)
                   + my * std::sin(theta) * std::sin(phi)
                   + mz * std::sin(theta) * std::cos(phi);
  return geo::wrap360(geo::rad2deg(std::atan2(bfy, bfx)));
}

// Back out the body's forward heading (the heading the face points when pan is
// centred) from a live IMU face-heading and the current pan servo angle:
//   face_heading = body_heading + panSign*(panAngle - panCenter)
inline double bodyFromImu(double imuFaceHeadingDeg, double panAngleDeg,
                          double panCenterDeg, double panSign) {
  return geo::wrap360(imuFaceHeadingDeg - panSign * (panAngleDeg - panCenterDeg));
}

// Wrap-safe circular low-pass: move prev toward sample by alpha in (0,1].
inline double lowpass(double prevDeg, double sampleDeg, double alpha) {
  const double d = geo::wrap180(sampleDeg - prevDeg);
  return geo::wrap360(prevDeg + alpha * d);
}

}  // namespace heading
