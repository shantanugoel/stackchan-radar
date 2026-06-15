// test_tracker.cpp — host integration test for the Tracker state machine.
#include "test_util.h"
#include "tracker.h"

static Aircraft* put(AircraftStore& s, const char* hex, double brg, double dist,
                     double alt, double seen = 0, uint32_t updated = 1) {
  Aircraft* a = s.admit(hex, dist);
  a->used = true; a->updatedMs = updated; a->hasPos = true; a->hasAlt = true;
  a->onGround = false; a->bearingDeg = brg; a->distNm = dist; a->altFt = alt;
  a->seenPos = seen;
  return a;
}

static Tracker::Config snapCfg() {
  Tracker::Config c;
  c.point.homeHeadingDeg = 0; c.point.panCenterDeg = 90;
  c.point.panMinDeg = 0; c.point.panMaxDeg = 180;
  c.maxTrackNm = 60; c.minAltFt = 500; c.maxSeenSec = 30; c.switchMarginNm = 3;
  c.minDwellMs = 0;
  c.maxStepDeg = 1000; c.deadbandDeg = 0;   // snap instantly for deterministic checks
  c.neutralPanDeg = 90; c.neutralTiltDeg = 60;
  return c;
}

static const uint32_t NOW = 1000;

int main() {
  // Nearest reachable selection
  {
    AircraftStore s; Tracker tk; tk.begin(snapCfg());
    put(s, "aaa", 45, 10, 30000);
    put(s, "bbb", 90,  5, 30000);   // nearer
    auto st = tk.update(s, true, NOW);
    CHECK(st.hasTarget);
    CHECK(std::strcmp(st.targetHex, "bbb") == 0);
    CHECK_NEAR(st.panDeg, 180, 1e-6);            // bearing 90 -> pan 180
    CHECK(st.trackableCount == 2);
  }
  // Hysteresis: keep current within margin, switch when beaten by margin
  {
    AircraftStore s; Tracker tk; tk.begin(snapCfg());
    put(s, "bbb", 90, 5, 30000);
    tk.update(s, true, NOW);                     // lock bbb
    CHECK(std::strcmp(tk.currentHex(), "bbb") == 0);
    put(s, "ccc", 45, 4, 30000);                 // 4+3=7 !< 5 -> keep bbb
    auto st = tk.update(s, true, NOW);
    CHECK(std::strcmp(st.targetHex, "bbb") == 0);
    Aircraft* c = nullptr;
    for (int i=0;i<s.capacity();++i) if (s.at(i)->used && !std::strcmp(s.at(i)->hex,"ccc")) c=s.at(i);
    c->distNm = 1;                               // 1+3=4 < 5 -> switch to ccc
    st = tk.update(s, true, NOW);
    CHECK(std::strcmp(st.targetHex, "ccc") == 0);
  }
  // Dwell: keep a reachable current target for the configured minimum hold time.
  {
    auto cfg = snapCfg();
    cfg.minDwellMs = 30000;
    cfg.maxSeenSec = 120;
    AircraftStore s; Tracker tk; tk.begin(cfg);
    put(s, "bbb", 90, 5, 30000, 0, NOW);
    auto st = tk.update(s, true, NOW);             // lock bbb
    CHECK(st.targetChanged);
    put(s, "ccc", 45, 1, 30000, 0, NOW);           // much closer, but dwell active
    st = tk.update(s, true, NOW + 10000);
    CHECK(std::strcmp(st.targetHex, "bbb") == 0);
    CHECK(!st.targetChanged);
    st = tk.update(s, true, NOW + 31000);           // dwell expired -> margin can switch
    CHECK(std::strcmp(st.targetHex, "ccc") == 0);
    CHECK(st.targetChanged);
  }
  // Dwell applies to identity, not just reachability: don't switch immediately
  // if the current contact wobbles outside the pan limit.
  {
    auto cfg = snapCfg();
    cfg.minDwellMs = 30000;
    cfg.maxSeenSec = 120;
    AircraftStore s; Tracker tk; tk.begin(cfg);
    Aircraft* b = put(s, "bbb", 90, 5, 30000, 0, NOW);
    auto st = tk.update(s, true, NOW);             // lock bbb
    CHECK(st.targetChanged);
    b->bearingDeg = 200;                            // now valid but unreachable
    put(s, "ccc", 45, 1, 30000, 0, NOW);           // reachable and much closer
    st = tk.update(s, true, NOW + 10000);
    CHECK(std::strcmp(st.targetHex, "bbb") == 0);
    CHECK(!st.targetChanged);
    CHECK(!st.reachable);
    st = tk.update(s, true, NOW + 31000);
    CHECK(std::strcmp(st.targetHex, "ccc") == 0);
    CHECK(st.targetChanged);
  }
  // Disabled -> eases to neutral, no target
  {
    AircraftStore s; Tracker tk; tk.begin(snapCfg());
    put(s, "bbb", 90, 5, 30000);
    tk.update(s, true, NOW);
    auto st = tk.update(s, false, NOW);
    CHECK(!st.hasTarget);
    CHECK_NEAR(st.panDeg, 90, 1e-6);
    CHECK_NEAR(st.tiltDeg, 60, 1e-6);
    CHECK(tk.currentHex()[0] == '\0');
  }
  // Filters: stale, on-ground, too-low, and unreachable are excluded
  {
    AircraftStore s; Tracker tk; tk.begin(snapCfg());
    put(s, "fff111", 45, 5, 30000, /*seen*/ 120);     // stale at fetch time
    Aircraft* g = put(s, "fff222", 45, 5, 0); g->onGround = true; g->altFt = 0;  // ground
    put(s, "fff333", 45, 5, 100);                       // below minAlt
    put(s, "fff444", 180, 5, 30000);                    // behind -> pan 270 unreachable
    auto st = tk.update(s, true, NOW);
    CHECK(!st.hasTarget);          // none trackable
    CHECK(st.trackableCount == 0);
  }
  // Time-aware freshness: a fresh-enough contact ages out as local time passes.
  {
    AircraftStore s; Tracker tk; tk.begin(snapCfg());
    put(s, "abc", 45, 5, 30000, /*seen*/ 25, /*updatedMs*/ 1000);
    auto st = tk.update(s, true, /*now*/ 2000);   // eff age ~26s <= 30 -> tracked
    CHECK(st.hasTarget);
    st = tk.update(s, true, /*now*/ 11000);       // eff age 25+10=35s > 30 -> dropped
    CHECK(!st.hasTarget);
  }
  return t::summary("tracker");
}
