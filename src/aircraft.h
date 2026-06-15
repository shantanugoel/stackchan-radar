// aircraft.h — fixed-capacity aircraft store. Pure C++ (host-testable).
// Sanitized, copied-out fields only; no dynamic strings, no Arduino types.
// When full, admission keeps the NEAREST contacts (evicts the farthest), which
// matches the "track the nearest plane" goal and bounds memory/render cost.
#pragma once
#include <cstdint>
#include <cstring>
#include <cmath>

#ifndef RADAR_MAX_AIRCRAFT
#define RADAR_MAX_AIRCRAFT 100
#endif

struct Aircraft {
  char     hex[8]    = {0};   // ICAO 24-bit hex id (lowercase), e.g. "407e4e"
  char     flight[10] = {0};  // trimmed callsign, e.g. "EXS6GY"
  double   lat = 0, lon = 0;  // last known position
  double   altFt = 0;         // barometric altitude in feet (0 if on ground)
  double   gsKt = 0;          // ground speed, knots
  double   trackDeg = 0;      // aircraft heading/track over ground (for the blip arrow)
  double   bearingDeg = 0;    // bearing FROM home TO aircraft (API "dir")
  double   distNm = 0;        // distance from home (API "dst")
  double   seenPos = 0;       // seconds since last positional update (API "seen_pos")
  bool     onGround = false;
  bool     hasAlt = false;    // altitude is known/valid
  bool     hasPos = false;    // bearing+distance are known/valid
  uint32_t updatedMs = 0;     // local millis() at last update
  bool     used = false;      // slot occupied
};

class AircraftStore {
 public:
  int      capacity() const { return RADAR_MAX_AIRCRAFT; }
  int      count() const { return count_; }
  Aircraft* at(int i) { return (i >= 0 && i < RADAR_MAX_AIRCRAFT) ? &items_[i] : nullptr; }
  const Aircraft* at(int i) const { return (i >= 0 && i < RADAR_MAX_AIRCRAFT) ? &items_[i] : nullptr; }

  void clear() {
    for (auto& a : items_) a = Aircraft{};
    count_ = 0;
  }

  // Find existing slot by hex, or claim a free one. Returns nullptr if full.
  Aircraft* upsert(const char* hex) {
    if (!hex || !hex[0]) return nullptr;
    int firstFree = -1;
    for (int i = 0; i < RADAR_MAX_AIRCRAFT; ++i) {
      if (items_[i].used) {
        if (hexEq(items_[i].hex, hex)) return &items_[i];
      } else if (firstFree < 0) {
        firstFree = i;
      }
    }
    if (firstFree < 0) return nullptr;
    return claim(firstFree, hex);
  }

  // Find existing slot by hex; else a free slot; else, if newDistNm is closer
  // than the farthest stored contact, evict and reuse that slot. Returns nullptr
  // only when full and every stored contact is nearer than newDistNm.
  Aircraft* admit(const char* hex, double newDistNm) {
    if (!hex || !hex[0]) return nullptr;
    int firstFree = -1, farIdx = -1;
    double farDist = -1.0;
    for (int i = 0; i < RADAR_MAX_AIRCRAFT; ++i) {
      if (items_[i].used) {
        if (hexEq(items_[i].hex, hex)) return &items_[i];
        if (items_[i].distNm > farDist) { farDist = items_[i].distNm; farIdx = i; }
      } else if (firstFree < 0) {
        firstFree = i;
      }
    }
    if (firstFree >= 0) return claim(firstFree, hex);
    if (farIdx >= 0 && newDistNm < farDist) {  // evict the farthest, keep nearest set
      Aircraft& a = items_[farIdx];
      a = Aircraft{};
      setHex(a, hex);
      a.used = true;
      return &a;  // count_ unchanged (swap one used for another)
    }
    return nullptr;
  }

  // Remove contacts not updated within ttlMs of nowMs.
  void ageOut(uint32_t nowMs, uint32_t ttlMs) {
    for (auto& a : items_) {
      if (a.used && (uint32_t)(nowMs - a.updatedMs) > ttlMs) {
        a = Aircraft{};
        --count_;
      }
    }
  }

  // Index of the nearest used contact (any), or -1.
  int nearestIndex() const {
    int idx = -1; double best = 1e18;
    for (int i = 0; i < RADAR_MAX_AIRCRAFT; ++i) {
      if (items_[i].used && items_[i].distNm < best) { best = items_[i].distNm; idx = i; }
    }
    return idx;
  }

 private:
  static bool hexEq(const char* a, const char* b) {
    return std::strncmp(a, b, sizeof(Aircraft::hex)) == 0;
  }
  static void setHex(Aircraft& a, const char* hex) {
    size_t n = 0;
    while (hex[n] && n < sizeof(a.hex) - 1) { a.hex[n] = hex[n]; ++n; }
    a.hex[n] = '\0';
  }
  Aircraft* claim(int i, const char* hex) {
    Aircraft& a = items_[i];
    a = Aircraft{};
    setHex(a, hex);
    a.used = true;
    ++count_;
    return &a;
  }

  Aircraft items_[RADAR_MAX_AIRCRAFT];
  int      count_ = 0;
};
