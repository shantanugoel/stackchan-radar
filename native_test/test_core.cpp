// test_core.cpp — host unit tests for geo + pointing + aircraft (pure modules).
#include "test_util.h"
#include "geo.h"
#include "pointing.h"
#include "aircraft.h"
#include "heading.h"

static void test_geo() {
  using namespace geo;
  // Angle wrapping
  CHECK_NEAR(wrap360(370), 10, 1e-9);
  CHECK_NEAR(wrap360(-10), 350, 1e-9);
  CHECK_NEAR(wrap180(190), -170, 1e-9);
  CHECK_NEAR(wrap180(-190), 170, 1e-9);
  // Smallest signed difference must be wrap-safe across 0/360.
  CHECK_NEAR(angleDiff(359, 1), 2, 1e-9);
  CHECK_NEAR(angleDiff(1, 359), -2, 1e-9);
  CHECK_NEAR(angleDiff(0, 180), 180, 1e-9);
  CHECK_NEAR(angleDiff(0, 181), -179, 1e-9);

  // Distance + bearing vs values verified against the live API sample.
  double d = distanceNm(51.47, -0.45, 51.512984, -1.090851);
  CHECK_NEAR(d, 24.07, 0.1);
  double b = bearingDeg(51.47, -0.45, 51.512984, -1.090851);
  CHECK_NEAR(b, 276.4, 0.5);

  // Elevation: plane at 31150 ft, 24.069 NM ground range -> ~12 deg.
  CHECK_NEAR(elevationDeg(31150, 24.069), 12.0, 0.3);
  CHECK_NEAR(elevationDeg(0, 10), 0, 1e-9);
  CHECK(elevationDeg(100000, 0.0001) <= 90.0 + 1e-9);  // clamps

  // Polar to screen: North up, East right (cx=160, cy=120, r=100).
  auto n = polarToScreen(0,   1.0, 160, 120, 100);
  CHECK_NEAR(n.x, 160, 1e-6); CHECK(n.y < 120);          // straight up
  auto e = polarToScreen(90,  1.0, 160, 120, 100);
  CHECK(e.x > 160); CHECK_NEAR(e.y, 120, 1e-6);          // to the right
  auto s = polarToScreen(180, 0.5, 160, 120, 100);
  CHECK_NEAR(s.x, 160, 1e-6); CHECK_NEAR(s.y, 170, 1e-6);// half range down
}

static void test_pointing() {
  using namespace pointing;
  PointingConfig c;  // homeHeading 0, center 90, 0..180, sign +1, horizon 60, up 20, fs 45
  // Reachable forward-ish target
  auto a = solve(45, 30000, 20, c);
  CHECK(a.reachable);
  CHECK_NEAR(a.panOffsetDeg, 45, 1e-6);
  CHECK_NEAR(a.panDeg, 135, 1e-6);
  // Edge of travel (exactly reachable)
  auto w = solve(270, 30000, 20, c);
  CHECK(w.reachable);
  CHECK_NEAR(w.panDeg, 0, 1e-6);
  // Behind / out of pan range -> not reachable, clamped (but flagged)
  auto back = solve(200, 30000, 20, c);  // offset -160 -> panRaw -70
  CHECK(!back.reachable);
  CHECK_NEAR(back.panDeg, 0, 1e-6);
  auto fwdOver = solve(100, 30000, 20, c); // offset 100 -> panRaw 190
  CHECK(!fwdOver.reachable);
  CHECK_NEAR(fwdOver.panDeg, 180, 1e-6);

  // Tilt mapping: elev 0 -> horizon, elev>=fullscale -> up, midpoint -> mid.
  PointingConfig fc; fc.homeElevFt = 0;
  auto level = solve(0, 0, 10, fc);            // elev 0
  CHECK_NEAR(level.tiltDeg, 60, 1e-6);
  // Force elev ~45: alt so that atan2(alt, 10nm*6076.115)=45 -> alt=horiz
  double horizFt = 10 * geo::kFtPerNm;
  auto up = solve(0, horizFt, 10, fc);          // elev ~45 -> tiltUp 20
  CHECK_NEAR(up.tiltDeg, 20, 0.5);
  // Tilt hard clamp respected even with extreme config
  PointingConfig clampCfg; clampCfg.tiltUpDeg = -50; // illegal low
  auto cl = solve(0, horizFt, 10, clampCfg);
  CHECK(cl.tiltDeg >= 5.0 - 1e-9);

  // Target selection + hysteresis
  Candidate cs[3] = {
    {"AAA", 10.0, true, true},
    {"BBB",  8.0, true, true},
    {"CCC",  6.0, true, true},
  };
  CHECK(selectTarget(cs, 3, nullptr, 3.0) == 2);     // nearest = CCC
  // Current AAA(10); nearest CCC(6); margin 3 -> 6+3=9 < 10 -> switch to CCC.
  CHECK(selectTarget(cs, 3, "AAA", 3.0) == 2);
  // Large margin keeps the sticky target: 6+10=16 !< 10 -> keep AAA.
  CHECK(selectTarget(cs, 3, "AAA", 10.0) == 0);
  // Current target invalid -> pick nearest valid
  Candidate cs2[2] = {{"AAA", 10.0, false, true}, {"BBB", 8.0, true, true}};
  CHECK(selectTarget(cs2, 2, "AAA", 3.0) == 1);
  // Unreachable excluded
  Candidate cs3[2] = {{"AAA", 4.0, true, false}, {"BBB", 9.0, true, true}};
  CHECK(selectTarget(cs3, 2, nullptr, 3.0) == 1);
  // Nothing trackable
  Candidate cs4[1] = {{"AAA", 4.0, false, false}};
  CHECK(selectTarget(cs4, 1, nullptr, 3.0) == -1);

  // stepToward: deadband, snap, rate-limit
  CHECK_NEAR(stepToward(50, 50.4, 5, 1.0), 50, 1e-9);   // within deadband
  CHECK_NEAR(stepToward(50, 53, 5, 1.0), 53, 1e-9);     // within maxStep -> snap
  CHECK_NEAR(stepToward(50, 80, 5, 1.0), 55, 1e-9);     // rate limited +5
  CHECK_NEAR(stepToward(50, 20, 5, 1.0), 45, 1e-9);     // rate limited -5
}

static void test_store() {
  AircraftStore s;
  CHECK(s.count() == 0);
  Aircraft* a = s.upsert("aaa111");
  CHECK(a != nullptr);
  a->distNm = 12; a->updatedMs = 1000; a->used = true;
  Aircraft* a2 = s.upsert("aaa111");      // same hex -> same slot
  CHECK(a2 == a);
  CHECK(s.count() == 1);
  Aircraft* b = s.upsert("bbb222");
  b->distNm = 5; b->updatedMs = 1000; b->used = true;
  CHECK(s.count() == 2);
  CHECK(s.nearestIndex() >= 0);
  CHECK(s.at(s.nearestIndex())->distNm == 5);
  // Age out the older one
  s.ageOut(/*now*/ 5000, /*ttl*/ 1000);   // both updated at 1000, now 5000 -> both stale
  CHECK(s.count() == 0);

  // Capacity guard
  AircraftStore full;
  char hex[8];
  for (int i = 0; i < full.capacity(); ++i) {
    std::snprintf(hex, sizeof(hex), "h%05d", i);
    CHECK(full.upsert(hex) != nullptr);
  }
  CHECK(full.upsert("overflow") == nullptr);  // full -> null, dropped gracefully
}

static void test_heading() {
  using namespace heading;
  // Level device (az = 1g). Field along +X -> North -> heading 0.
  CHECK_NEAR(tiltCompensatedHeading(0, 0, 1, 1, 0, 0), 0, 1e-6);
  // Field along +Y -> heading 270 (mounting handled by offset in compass.cpp).
  CHECK_NEAR(tiltCompensatedHeading(0, 0, 1, 0, 1, 0), 270, 1e-6);
  // Field along -X -> heading 180.
  CHECK_NEAR(tiltCompensatedHeading(0, 0, 1, -1, 0, 0), 180, 1e-6);
  // Pitched forward 30deg but field still magnetic-North-ish: tilt compensation
  // should keep heading near 0 (within a few degrees) rather than swinging wildly.
  {
    double p = geo::deg2rad(30);
    double ax = -std::sin(p), az = std::cos(p);           // gravity tilts into X
    double mx = std::cos(p), mz = std::sin(p), my = 0.0;   // field tilts with it
    CHECK_NEAR(tiltCompensatedHeading(ax, 0, az, mx, my, mz), 0, 2.0);
  }

  // bodyFromImu: face heading 100, pan 120 (center 90, sign +1) -> offset 30 -> body 70.
  CHECK_NEAR(bodyFromImu(100, 120, 90, 1.0), 70, 1e-9);
  CHECK_NEAR(bodyFromImu(100, 60, 90, 1.0), 130, 1e-9);   // head turned the other way
  CHECK_NEAR(bodyFromImu(5, 120, 90, 1.0), 335, 1e-9);    // wraps below 0

  // lowpass: wrap-safe across 0/360.
  CHECK_NEAR(lowpass(350, 10, 0.5), 0, 1e-9);
  CHECK_NEAR(lowpass(10, 350, 0.5), 0, 1e-9);
  CHECK_NEAR(lowpass(100, 100, 0.1), 100, 1e-9);
}

int main() {
  test_geo();
  test_pointing();
  test_store();
  test_heading();
  return t::summary("core");
}
