// adsb_client.cpp — HTTPS GET against opendata.adsb.fi and stream-parse.
//
// Data source: adsb.fi open data (https://adsb.fi) — personal, non-commercial
// use, 1 request/second public limit. We send a descriptive User-Agent, force
// HTTP/1.0 so the body is un-chunked for the streaming JSON parser, and never
// buffer the whole (>100 KB) response in RAM.
#include "adsb_client.h"
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <esp_heap_caps.h>
#include "config.h"
#include "adsb_parser.h"

namespace {
// Routes ArduinoJson's document into PSRAM (falls back to internal RAM) so the
// parse buffer never competes with TLS buffers on the internal heap.
struct PsramAllocator : ArduinoJson::Allocator {
  void* allocate(size_t n) override {
    void* p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM);
    return p ? p : heap_caps_malloc(n, MALLOC_CAP_8BIT);
  }
  void deallocate(void* p) override { heap_caps_free(p); }
  void* reallocate(void* p, size_t n) override {
    void* q = heap_caps_realloc(p, n, MALLOC_CAP_SPIRAM);
    return q ? q : heap_caps_realloc(p, n, MALLOC_CAP_8BIT);
  }
};
PsramAllocator g_psramAlloc;
}  // namespace

void AdsbClient::begin(double homeLat, double homeLon, int fetchNm, double maxDistNm) {
  homeLat_ = homeLat;
  homeLon_ = homeLon;
  fetchNm_ = fetchNm;
  maxDistNm_ = maxDistNm;
}

AdsbClient::Result AdsbClient::fetch(AircraftStore& store, uint32_t nowMs) {
  Result res;
  if (WiFi.status() != WL_CONNECTED) { res.httpCode = -1000; return res; }

  char url[160];
  snprintf(url, sizeof(url),
           "https://opendata.adsb.fi/api/v3/lat/%.5f/lon/%.5f/dist/%d",
           homeLat_, homeLon_, fetchNm_);

  WiFiClientSecure client;
  // adsb.fi uses a standard public TLS cert. For a simple personal device we
  // skip cert validation; pin a root CA here if you want full verification.
  client.setInsecure();
  client.setTimeout(HTTP_TIMEOUT_MS / 1000);

  HTTPClient http;
  http.setReuse(false);
  if (!http.begin(client, url)) { res.httpCode = -1001; return res; }
  http.setUserAgent("stackchan-radar/1.0 (+https://github.com/) personal-noncommercial");
  http.setConnectTimeout(HTTP_TIMEOUT_MS);
  http.setTimeout(HTTP_TIMEOUT_MS);
  http.useHTTP10(true);  // un-chunked body -> clean stream for ArduinoJson

  res.httpCode = http.GET();
  if (res.httpCode == HTTP_CODE_OK) {
    adsb::ParseContext ctx;
    ctx.homeLat = homeLat_;
    ctx.homeLon = homeLon_;
    ctx.maxDistNm = maxDistNm_;
    adsb::ParseResult pr = adsb::parse(http.getStream(), store, nowMs, ctx, &g_psramAlloc);
    res.ok = pr.ok;
    res.seen = pr.seen;
    res.accepted = pr.accepted;
  }
  http.end();
  return res;
}
