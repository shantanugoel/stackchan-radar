// pointing.h — pure head-pointing math and target selection.
// Frame-agnostic and host-testable. Converts a target's bearing/altitude/range
// into servo angles, reports pan reachability, and selects a track target with
// hysteresis. The physical servo write (and final safety clamp) lives in
// servo_ctl; this file never touches hardware.
#pragma once
#include <cstring>
#include "geo.h"

namespace pointing {

// All angles in degrees. Defaults suit a standard 180-degree positional servo.
struct PointingConfig {
  double homeHeadingDeg   = 0.0;    // compass heading the face looks at when pan is centered
  double panCenterDeg     = 90.0;   // X servo angle that points straight ahead
  double panMinDeg        = 0.0;    // X servo lower mechanical limit
  double panMaxDeg        = 180.0;  // X servo upper mechanical limit
  double panSign          = 1.0;    // +1, or -1 if the servo turns the opposite way
  double homeElevFt       = 0.0;    // observer altitude (ft MSL) for relative elevation
  double tiltHorizonDeg   = 60.0;   // Y servo angle when looking at the horizon (elev 0)
  double tiltUpDeg        = 20.0;   // Y servo angle when looking up at elevFullScale
  double elevFullScaleDeg = 45.0;   // elevation that maps to tiltUpDeg
  double tiltMinDeg       = 5.0;    // Y servo hard safety minimum (never go below)
  double tiltMaxDeg       = 85.0;   // Y servo hard safety maximum (never go above)
};

struct PointingSolution {
  bool   reachable    = false;  // can the pan servo actually point here?
  double panDeg       = 90.0;   // commanded X servo angle (clamped to limits)
  double tiltDeg      = 60.0;   // commanded Y servo angle (clamped to [tiltMin,tiltMax])
  double panOffsetDeg = 0.0;    // signed bearing offset from face-center (for HUD)
  double elevDeg      = 0.0;    // computed elevation above horizon
};

// Convert a target bearing / relative geometry into servo angles.
inline PointingSolution solve(double targetBearingDeg, double altFt,
                              double groundNm, const PointingConfig& c) {
  PointingSolution s;
  s.panOffsetDeg = geo::angleDiff(c.homeHeadingDeg, targetBearingDeg);

  const double panRaw = c.panCenterDeg + c.panSign * s.panOffsetDeg;
  s.reachable = (panRaw >= c.panMinDeg) && (panRaw <= c.panMaxDeg);
  s.panDeg    = geo::clampd(panRaw, c.panMinDeg, c.panMaxDeg);

  const double relAlt = altFt - c.homeElevFt;
  s.elevDeg = geo::elevationDeg(relAlt, groundNm);

  const double t = geo::clampd(s.elevDeg / std::max(1e-6, c.elevFullScaleDeg), 0.0, 1.0);
  const double tiltRaw = geo::lerp(c.tiltHorizonDeg, c.tiltUpDeg, t);
  // Hard safety clamp — also enforced again in servo_ctl as defense in depth.
  s.tiltDeg = geo::clampd(tiltRaw, c.tiltMinDeg, c.tiltMaxDeg);
  return s;
}

// One candidate for head-tracking selection.
struct Candidate {
  const char* hex;       // stable id (must be non-null/non-empty to be tracked)
  double      distNm;    // distance from home
  bool        valid;     // passed all data-quality filters
  bool        reachable; // pan servo can physically point at it
};

inline bool sameHex(const char* a, const char* b) {
  if (!a || !b) return false;
  return std::strcmp(a, b) == 0;
}

// Select the index of the aircraft to track, considering only valid AND
// reachable candidates. Keeps the current target (sticky) until it drops out or
// another candidate is closer by at least switchMarginNm. Returns -1 if none.
inline int selectTarget(const Candidate* cands, int n,
                        const char* currentHex, double switchMarginNm) {
  int    nearestIdx  = -1;
  double nearestDist = 1e18;
  int    currentIdx  = -1;

  for (int i = 0; i < n; ++i) {
    const Candidate& c = cands[i];
    if (!c.valid || !c.reachable || !c.hex || c.hex[0] == '\0') continue;
    if (c.distNm < nearestDist) { nearestDist = c.distNm; nearestIdx = i; }
    if (currentHex && currentHex[0] && sameHex(c.hex, currentHex)) currentIdx = i;
  }

  if (nearestIdx < 0) return -1;          // nothing trackable
  if (currentIdx < 0) return nearestIdx;  // current target gone -> nearest

  // Current target still trackable: switch only if a rival beats it by margin.
  if (nearestIdx != currentIdx &&
      nearestDist + switchMarginNm < cands[currentIdx].distNm) {
    return nearestIdx;
  }
  return currentIdx;
}

// Rate-limited, deadbanded step from current toward target servo angle.
// Returns the new commanded angle. Prevents twitch (deadband) and violent slams
// (maxStep per call). Operates in monotonic servo-angle space (no wrap).
inline double stepToward(double current, double target,
                        double maxStepDeg, double deadbandDeg) {
  const double diff = target - current;
  if (std::fabs(diff) <= deadbandDeg) return current;     // ignore tiny moves
  if (std::fabs(diff) <= maxStepDeg)  return target;      // close enough to snap
  return current + (diff > 0 ? maxStepDeg : -maxStepDeg);  // rate-limit
}

}  // namespace pointing
