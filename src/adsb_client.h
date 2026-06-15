// adsb_client.h — network transport for adsb.fi (HTTPS GET only). Parsing lives
// in adsb_parser.h; this class just fetches and streams the body into it.
#pragma once
#include <cstdint>
#include "aircraft.h"

class AdsbClient {
 public:
  struct Result {
    bool ok = false;       // HTTP 200 and parsed without fatal error
    int  httpCode = 0;     // HTTP status (or negative HTTPClient error)
    int  seen = 0;         // aircraft in the response
    int  accepted = 0;     // contacts admitted to the store
  };

  void begin(double homeLat, double homeLon, int fetchNm, double maxDistNm);

  // Fetch once and merge results into `store`. `nowMs` timestamps the contacts.
  Result fetch(AircraftStore& store, uint32_t nowMs);

 private:
  double homeLat_ = 0, homeLon_ = 0;
  int    fetchNm_ = 60;
  double maxDistNm_ = 100.0;
};
