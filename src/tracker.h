// tracker.h — stateful head-tracking controller. Pure C++ (host-testable): it
// reads the AircraftStore and produces commanded servo angles + status, but never
// touches hardware. main.cpp feeds the result to servo_ctl (which re-clamps).
#pragma once
#include <cstring>
#include "aircraft.h"
#include "pointing.h"

class Tracker {
 public:
  struct Config {
    pointing::PointingConfig point;       // geometry + servo limits
    double maxTrackNm      = 60.0;        // ignore targets beyond this
    double minAltFt        = 500.0;       // ignore ground clutter / very low
    double maxSeenSec      = 30.0;        // ignore stale positions
    double switchMarginNm  = 3.0;         // hysteresis: rival must beat current by this
    uint32_t minDwellMs    = 30000;       // minimum hold time before switching targets
    double maxStepDeg      = 4.0;         // servo rate limit per update
    double deadbandDeg     = 0.7;         // ignore sub-degree jitter
    double neutralPanDeg   = 90.0;        // resting pan when idle
    double neutralTiltDeg  = 60.0;        // resting tilt when idle (horizon-ish)
  };

  struct Status {
    bool   hasTarget = false;
    bool   targetChanged = false; // true only on the frame a new target is selected
    char   targetHex[8] = {0};
    char   targetFlight[10] = {0};
    double panDeg = 90.0, tiltDeg = 60.0;        // commanded (after rate-limit step)
    double targetPanDeg = 90.0, targetTiltDeg = 60.0;  // desired (pre-step)
    double bearingDeg = 0, elevDeg = 0, distNm = 0;
    bool   reachable = false;
    int    validCount = 0;     // candidates that pass data filters
    int    trackableCount = 0; // valid AND reachable
  };

  void begin(const Config& c) {
    cfg_ = c;
    pan_  = c.neutralPanDeg;
    tilt_ = c.neutralTiltDeg;
    currentHex_[0] = '\0';
    currentSinceMs_ = 0;
  }

  double panDeg() const { return pan_; }
  double tiltDeg() const { return tilt_; }
  const char* currentHex() const { return currentHex_; }

  // Update the body heading reference at runtime (used by IMU auto-heading).
  void setHomeHeading(double deg) { cfg_.point.homeHeadingDeg = geo::wrap360(deg); }
  double homeHeading() const { return cfg_.point.homeHeadingDeg; }

  // Advance one control cycle. `enabled` is the tracking toggle. `nowMs` lets us
  // age positions by real elapsed time since the last fetch.
  Status update(AircraftStore& store, bool enabled, uint32_t nowMs) {
    Status st;

    if (!enabled) {
      currentHex_[0] = '\0';
      currentSinceMs_ = 0;
      stepToNeutral();
      st.panDeg = pan_; st.tiltDeg = tilt_;
      st.targetPanDeg = cfg_.neutralPanDeg; st.targetTiltDeg = cfg_.neutralTiltDeg;
      return st;
    }

    pointing::Candidate cands[RADAR_MAX_AIRCRAFT];
    int storeIdx[RADAR_MAX_AIRCRAFT];
    int n = 0;
    for (int i = 0; i < store.capacity(); ++i) {
      const Aircraft* a = store.at(i);
      if (!a || !a->used) continue;
      // Effective age = age at fetch time + time elapsed locally since the fetch.
      const double effSeen = a->seenPos + (double)(uint32_t)(nowMs - a->updatedMs) / 1000.0;
      const bool valid = a->hasPos && a->hasAlt && !a->onGround &&
                         effSeen <= cfg_.maxSeenSec &&
                         a->distNm  <= cfg_.maxTrackNm &&
                         (a->altFt - cfg_.point.homeElevFt) >= cfg_.minAltFt;
      pointing::PointingSolution sol =
          pointing::solve(a->bearingDeg, a->altFt, a->distNm, cfg_.point);
      const bool reachable = valid && sol.reachable;
      if (valid) st.validCount++;
      if (reachable) st.trackableCount++;
      cands[n] = pointing::Candidate{ a->hex, a->distNm, valid, reachable };
      storeIdx[n] = i;
      ++n;
    }

    int sel = selectTarget(cands, n, nowMs);
    if (sel < 0) {                 // nothing trackable -> ease to neutral
      currentHex_[0] = '\0';
      currentSinceMs_ = 0;
      stepToNeutral();
      st.panDeg = pan_; st.tiltDeg = tilt_;
      st.targetPanDeg = cfg_.neutralPanDeg; st.targetTiltDeg = cfg_.neutralTiltDeg;
      return st;
    }

    const Aircraft* tgt = store.at(storeIdx[sel]);
    pointing::PointingSolution sol =
        pointing::solve(tgt->bearingDeg, tgt->altFt, tgt->distNm, cfg_.point);

    const bool changed = !pointing::sameHex(currentHex_, tgt->hex);
    std::strncpy(currentHex_, tgt->hex, sizeof(currentHex_) - 1);
    currentHex_[sizeof(currentHex_) - 1] = '\0';
    if (changed || currentSinceMs_ == 0) currentSinceMs_ = nowMs;

    pan_  = pointing::stepToward(pan_,  sol.panDeg,  cfg_.maxStepDeg, cfg_.deadbandDeg);
    tilt_ = pointing::stepToward(tilt_, sol.tiltDeg, cfg_.maxStepDeg, cfg_.deadbandDeg);

    st.hasTarget = true;
    st.targetChanged = changed;
    std::strncpy(st.targetHex, tgt->hex, sizeof(st.targetHex) - 1);
    std::strncpy(st.targetFlight, tgt->flight, sizeof(st.targetFlight) - 1);
    st.panDeg = pan_; st.tiltDeg = tilt_;
    st.targetPanDeg = sol.panDeg; st.targetTiltDeg = sol.tiltDeg;
    st.bearingDeg = tgt->bearingDeg; st.elevDeg = sol.elevDeg; st.distNm = tgt->distNm;
    st.reachable = sol.reachable;
    return st;
  }

 private:
  int selectTarget(const pointing::Candidate* cands, int n, uint32_t nowMs) const {
    int    nearestReachableIdx  = -1;
    double nearestReachableDist = 1e18;
    int    currentIdx           = -1;

    for (int i = 0; i < n; ++i) {
      const pointing::Candidate& c = cands[i];
      if (!c.valid || !c.hex || c.hex[0] == '\0') continue;
      if (currentHex_[0] && pointing::sameHex(c.hex, currentHex_)) currentIdx = i;
      if (c.reachable && c.distNm < nearestReachableDist) {
        nearestReachableDist = c.distNm;
        nearestReachableIdx = i;
      }
    }

    const bool dwellActive =
        cfg_.minDwellMs > 0 && currentSinceMs_ != 0 &&
        (uint32_t)(nowMs - currentSinceMs_) < cfg_.minDwellMs;
    // Dwell is about identity stability. Keep the current contact while it is
    // still valid, even if heading/reachability wobbles briefly near a pan edge.
    if (currentIdx >= 0 && dwellActive) return currentIdx;

    if (nearestReachableIdx < 0) return -1;                  // nothing trackable
    if (currentIdx < 0) return nearestReachableIdx;          // current target gone
    if (!cands[currentIdx].reachable) return nearestReachableIdx;

    if (nearestReachableIdx != currentIdx &&
        nearestReachableDist + cfg_.switchMarginNm < cands[currentIdx].distNm) {
      return nearestReachableIdx;
    }
    return currentIdx;
  }

  void stepToNeutral() {
    pan_  = pointing::stepToward(pan_,  cfg_.neutralPanDeg,  cfg_.maxStepDeg, cfg_.deadbandDeg);
    tilt_ = pointing::stepToward(tilt_, cfg_.neutralTiltDeg, cfg_.maxStepDeg, cfg_.deadbandDeg);
    // Snap fully home once inside the deadband so the head can't idle slightly
    // off-centre forever (deadband would otherwise stall the last fraction).
    if (std::fabs(pan_  - cfg_.neutralPanDeg)  <= cfg_.deadbandDeg) pan_  = cfg_.neutralPanDeg;
    if (std::fabs(tilt_ - cfg_.neutralTiltDeg) <= cfg_.deadbandDeg) tilt_ = cfg_.neutralTiltDeg;
  }

  Config cfg_;
  double pan_  = 90.0;
  double tilt_ = 60.0;
  char   currentHex_[8] = {0};
  uint32_t currentSinceMs_ = 0;
};
