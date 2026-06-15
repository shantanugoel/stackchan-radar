// test_admit.cpp — verifies the "keep nearest, evict farthest" admission policy
// using a deliberately tiny store capacity.
#define RADAR_MAX_AIRCRAFT 3
#include "test_util.h"
#include "aircraft.h"

static Aircraft* add(AircraftStore& s, const char* hex, double dist) {
  Aircraft* a = s.admit(hex, dist);
  if (a) { a->distNm = dist; a->used = true; a->updatedMs = 1; }
  return a;
}

int main() {
  AircraftStore store;
  CHECK(add(store, "a", 10) != nullptr);
  CHECK(add(store, "b", 20) != nullptr);
  CHECK(add(store, "c", 30) != nullptr);
  CHECK(store.count() == 3);

  // Full now. A closer contact (5) evicts the farthest (c@30).
  CHECK(add(store, "d", 5) != nullptr);
  CHECK(store.count() == 3);
  bool hasC = false, hasD = false;
  for (int i = 0; i < store.capacity(); ++i) {
    if (!store.at(i)->used) continue;
    if (std::strcmp(store.at(i)->hex, "c") == 0) hasC = true;
    if (std::strcmp(store.at(i)->hex, "d") == 0) hasD = true;
  }
  CHECK(!hasC);   // farthest evicted
  CHECK(hasD);    // nearer admitted

  // A farther contact than all stored is rejected (nullptr), set unchanged.
  CHECK(store.admit("e", 999) == nullptr);
  CHECK(store.count() == 3);

  // Re-admitting an existing hex returns the same slot (update, no growth).
  Aircraft* d1 = store.admit("d", 5);
  Aircraft* d2 = store.admit("d", 7);
  CHECK(d1 == d2);
  CHECK(store.count() == 3);

  return t::summary("admit");
}
