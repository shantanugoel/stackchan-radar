// test_parser.cpp — host test for adsb_parser using the real captured adsb.fi
// sample and a few hand-crafted edge cases. Uses the vendored ArduinoJson.
#define ARDUINOJSON_ENABLE_STD_STREAM 1
#define ARDUINOJSON_ENABLE_STD_STRING 1
#include <fstream>
#include <string>
#include "test_util.h"
#include "adsb_parser.h"

static Aircraft* find(AircraftStore& s, const char* hex) {
  for (int i = 0; i < s.capacity(); ++i) {
    Aircraft* a = s.at(i);
    if (a && a->used && std::strcmp(a->hex, hex) == 0) return a;
  }
  return nullptr;
}

static void test_real_sample() {
  std::ifstream f("native_test/fixtures/adsb_sample.json");
  CHECK(f.good());
  AircraftStore store;
  adsb::ParseContext ctx;
  ctx.homeLat = 51.47; ctx.homeLon = -0.45; ctx.maxDistNm = 100.0;

  adsb::ParseResult r = adsb::parse(f, store, /*nowMs*/ 1000, ctx);
  CHECK(r.ok);
  CHECK(r.error == nullptr);
  std::printf("  sample: seen=%d accepted=%d stored=%d\n", r.seen, r.accepted, store.count());
  CHECK(r.seen == 102);
  CHECK(r.accepted >= store.capacity());   // all 102 valid; nearest 100 retained
  CHECK(store.count() == store.capacity());

  // Nearest contact (dst 0.116) must be retained by the eviction policy.
  Aircraft* nearest = find(store, "42584b");
  CHECK(nearest != nullptr);
  if (nearest) CHECK_NEAR(nearest->distNm, 0.116, 0.05);
  // The two farthest (24.931, 24.921 NM) must have been evicted; max kept <= 24.6.
  double maxKept = 0;
  for (int i = 0; i < store.capacity(); ++i)
    if (store.at(i)->used && store.at(i)->distNm > maxKept) maxKept = store.at(i)->distNm;
  CHECK(maxKept <= 24.6);

  // Spot-check a known aircraft from the fixture (first record: 407e4e).
  Aircraft* a = find(store, "407e4e");
  CHECK(a != nullptr);
  if (a) {
    CHECK(std::strcmp(a->flight, "EXS6GY") == 0);  // trailing spaces trimmed
    CHECK(a->hasAlt);
    CHECK(!a->onGround);
    CHECK_NEAR(a->altFt, 31150, 1);                // integer alt_baro parsed
    CHECK_NEAR(a->bearingDeg, 276.5, 0.6);         // API dir
    CHECK_NEAR(a->distNm, 24.069, 0.1);            // API dst
    CHECK_NEAR(a->trackDeg, 162.14, 0.5);
    CHECK_NEAR(a->gsKt, 472.8, 1.0);
  }
}

static void test_edge_cases() {
  // alt_baro=="ground", a normal one, one missing hex (skip), one with no pos.
  const std::string json = R"({"ac":[
    {"hex":"abc123","flight":"GRND1   ","alt_baro":"ground","dir":90,"dst":1.5,"lat":51.5,"lon":-0.4},
    {"hex":"def456","flight":"AAL1","alt_baro":36000,"dir":45.0,"dst":12.3,"track":88.0,"gs":410},
    {"flight":"NOHEX","alt_baro":1000,"dir":10,"dst":2},
    {"hex":"0b0b0b","alt_baro":1000}
  ]})";

  AircraftStore store;
  adsb::ParseContext ctx; ctx.homeLat = 51.47; ctx.homeLon = -0.45; ctx.maxDistNm = 100;
  adsb::ParseResult r = adsb::parse(json, store, 2000, ctx);
  CHECK(r.ok);
  CHECK(r.seen == 4);
  CHECK(r.accepted == 2);  // ground + normal accepted; no-hex and no-pos skipped

  Aircraft* g = find(store, "abc123");
  CHECK(g != nullptr);
  if (g) {
    CHECK(g->onGround);
    CHECK(g->hasAlt);
    CHECK_NEAR(g->altFt, 0, 1e-9);
    CHECK(std::strcmp(g->flight, "GRND1") == 0);
  }
  Aircraft* n = find(store, "def456");
  CHECK(n != nullptr);
  if (n) { CHECK(!n->onGround); CHECK_NEAR(n->altFt, 36000, 1e-9); }
  CHECK(find(store, "0b0b0b") == nullptr);

  // Range filter: a far contact is dropped.
  const std::string far = R"({"ac":[{"hex":"fa0001","dir":0,"dst":250,"alt_baro":40000}]})";
  AircraftStore s2; adsb::ParseContext c2; c2.maxDistNm = 60;
  adsb::ParseResult r2 = adsb::parse(far, s2, 3000, c2);
  CHECK(r2.ok); CHECK(r2.seen == 1); CHECK(r2.accepted == 0);

  // Fallback bearing/distance when dir/dst are absent but lat/lon present.
  const std::string ll = R"({"ac":[{"hex":"c0ff0a","lat":51.512984,"lon":-1.090851,"alt_baro":30000}]})";
  AircraftStore s3; adsb::ParseContext c3; c3.homeLat=51.47; c3.homeLon=-0.45; c3.maxDistNm=100;
  adsb::ParseResult r3 = adsb::parse(ll, s3, 4000, c3);
  CHECK(r3.accepted == 1);
  Aircraft* lf = find(s3, "c0ff0a");
  CHECK(lf != nullptr);
  if (lf) { CHECK(lf->hasPos); CHECK_NEAR(lf->bearingDeg, 276.4, 0.6); CHECK_NEAR(lf->distNm, 24.07, 0.2); }

  // Malformed hex id is rejected (z is not a hex digit); valid neighbour kept.
  const std::string badhex = R"({"ac":[
    {"hex":"zztop1","dir":0,"dst":3,"alt_baro":10000},
    {"hex":"00beef","dir":0,"dst":3,"alt_baro":10000},
    {"hex":"~abcdefx","dir":0,"dst":3,"alt_baro":10000}
  ]})";
  AircraftStore s5; adsb::ParseResult r5 = adsb::parse(badhex, s5, 6000, ctx);
  CHECK(r5.seen == 3); CHECK(r5.accepted == 1);
  CHECK(find(s5, "zztop1") == nullptr);
  CHECK(find(s5, "00beef") != nullptr);
  CHECK(find(s5, "~abcdef") == nullptr);   // overlong id must NOT be truncated to valid

  // Negative seen_pos is sanitized to "very stale" so it can't masquerade as fresh.
  const std::string negseen = R"({"ac":[{"hex":"a1a1a1","dir":0,"dst":3,"alt_baro":10000,"seen_pos":-5}]})";
  AircraftStore s6; adsb::ParseResult r6 = adsb::parse(negseen, s6, 7000, ctx);
  CHECK(r6.accepted == 1);
  Aircraft* ns = find(s6, "a1a1a1");
  CHECK(ns != nullptr);
  if (ns) CHECK(ns->seenPos > 1e8);   // forced stale

  // Out-of-range lat/lon with no dir/dst -> cannot be placed -> rejected.
  const std::string badll = R"({"ac":[{"hex":"b2b2b2","lat":999,"lon":-0.4,"alt_baro":10000}]})";
  AircraftStore s7; adsb::ParseResult r7 = adsb::parse(badll, s7, 8000, ctx);
  CHECK(r7.seen == 1); CHECK(r7.accepted == 0);

  // Malformed JSON -> error, not crash.
  AircraftStore s4; adsb::ParseResult r4 = adsb::parse(std::string("{not json"), s4, 5000, ctx);
  CHECK(!r4.ok); CHECK(r4.error != nullptr);
}

int main() {
  test_real_sample();
  test_edge_cases();
  return t::summary("parser");
}
