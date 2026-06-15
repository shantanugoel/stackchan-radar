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
    double maxStepDeg      = 4.0;         // servo rate limit per update
    double deadbandDeg     = 0.7;         // ignore sub-degree jitter
    double neutralPanDeg   = 90.0;        // resting pan when idle
    double neutralTiltDeg  = 60.0;        // resting tilt when idle (horizon-ish)
  };

  struct Status {
    bool   hasTarget = false;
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

    int sel = pointing::selectTarget(cands, n, currentHex_, cfg_.switchMarginNm);
    if (sel < 0) {                 // nothing trackable -> ease to neutral
      currentHex_[0] = '\0';
      stepToNeutral();
      st.panDeg = pan_; st.tiltDeg = tilt_;
      st.targetPanDeg = cfg_.neutralPanDeg; st.targetTiltDeg = cfg_.neutralTiltDeg;
      return st;
    }

    const Aircraft* tgt = store.at(storeIdx[sel]);
    pointing::PointingSolution sol =
        pointing::solve(tgt->bearingDeg, tgt->altFt, tgt->distNm, cfg_.point);

    std::strncpy(currentHex_, tgt->hex, sizeof(currentHex_) - 1);
    currentHex_[sizeof(currentHex_) - 1] = '\0';

    pan_  = pointing::stepToward(pan_,  sol.panDeg,  cfg_.maxStepDeg, cfg_.deadbandDeg);
    tilt_ = pointing::stepToward(tilt_, sol.tiltDeg, cfg_.maxStepDeg, cfg_.deadbandDeg);

    st.hasTarget = true;
    std::strncpy(st.targetHex, tgt->hex, sizeof(st.targetHex) - 1);
    std::strncpy(st.targetFlight, tgt->flight, sizeof(st.targetFlight) - 1);
    st.panDeg = pan_; st.tiltDeg = tilt_;
    st.targetPanDeg = sol.panDeg; st.targetTiltDeg = sol.tiltDeg;
    st.bearingDeg = tgt->bearingDeg; st.elevDeg = sol.elevDeg; st.distNm = tgt->distNm;
    st.reachable = sol.reachable;
    return st;
  }

 private:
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
};
