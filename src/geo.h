// geo.h — pure, framework-agnostic geodesy + display math.
// No Arduino/ESP dependencies, so this compiles and is unit-tested on the host.
#pragma once
#include <cmath>
#include <algorithm>

namespace geo {

constexpr double kPi        = 3.14159265358979323846;
constexpr double kFtPerNm   = 6076.11549;   // feet per nautical mile
constexpr double kEarthNm   = 3440.065;     // mean Earth radius in nautical miles

inline double deg2rad(double d) { return d * kPi / 180.0; }
inline double rad2deg(double r) { return r * 180.0 / kPi; }

// Normalize an angle to [0, 360).
inline double wrap360(double deg) {
  double d = std::fmod(deg, 360.0);
  if (d < 0.0) d += 360.0;
  return d;
}

// Normalize an angle to (-180, 180]. Use for the smallest signed difference.
inline double wrap180(double deg) {
  double d = wrap360(deg);
  if (d > 180.0) d -= 360.0;
  return d;
}

// Smallest signed angular difference (to - from), in (-180, 180].
inline double angleDiff(double fromDeg, double toDeg) {
  return wrap180(toDeg - fromDeg);
}

inline double clampd(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

inline double lerp(double a, double b, double t) {
  return a + (b - a) * t;
}

// Great-circle distance in nautical miles (haversine).
inline double distanceNm(double lat1, double lon1, double lat2, double lon2) {
  const double p1 = deg2rad(lat1), p2 = deg2rad(lat2);
  const double dphi = deg2rad(lat2 - lat1);
  const double dlam = deg2rad(lon2 - lon1);
  const double a = std::sin(dphi / 2) * std::sin(dphi / 2) +
                   std::cos(p1) * std::cos(p2) *
                   std::sin(dlam / 2) * std::sin(dlam / 2);
  return 2.0 * kEarthNm * std::asin(std::min(1.0, std::sqrt(a)));
}

// Initial great-circle bearing from point 1 to point 2, in [0, 360).
inline double bearingDeg(double lat1, double lon1, double lat2, double lon2) {
  const double p1 = deg2rad(lat1), p2 = deg2rad(lat2);
  const double dl = deg2rad(lon2 - lon1);
  const double y = std::sin(dl) * std::cos(p2);
  const double x = std::cos(p1) * std::sin(p2) -
                   std::sin(p1) * std::cos(p2) * std::cos(dl);
  return wrap360(rad2deg(std::atan2(y, x)));
}

// Elevation angle (degrees above horizon) of an object at relative altitude
// relAltFt and ground distance groundNm. Clamped to [0, 90].
inline double elevationDeg(double relAltFt, double groundNm) {
  const double horizFt = std::max(groundNm, 1e-4) * kFtPerNm;
  double e = rad2deg(std::atan2(relAltFt, horizFt));
  return clampd(e, 0.0, 90.0);
}

// Map a polar contact (compass bearing, fraction 0..1 of full range) to screen
// pixels on a North-up radar centered at (cx, cy) with radius rPx.
// North (0deg) -> up, East (90deg) -> right. Returns whether it is on-scope.
struct ScreenPt { double x; double y; };
inline ScreenPt polarToScreen(double bearingDeg_, double rangeFrac,
                              double cx, double cy, double rPx) {
  const double a = deg2rad(bearingDeg_);
  const double r = clampd(rangeFrac, 0.0, 1.0) * rPx;
  return ScreenPt{ cx + r * std::sin(a), cy - r * std::cos(a) };
}

}  // namespace geo
