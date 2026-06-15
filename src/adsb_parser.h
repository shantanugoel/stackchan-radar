// adsb_parser.h — robust, defensive parsing of adsb.fi /v3 responses into the
// AircraftStore. Pure parsing/validation (no networking) so it can be unit-tested
// on the host against real captured JSON. Works with any input ArduinoJson can
// read: an Arduino Stream (device) or a std::istream / std::string (host tests).
#pragma once
#include <cstdint>
#include <cstring>
#include <cctype>
#include <cmath>
#include <ArduinoJson.h>
#include "aircraft.h"
#include "geo.h"

namespace adsb {

struct ParseContext {
  double homeLat   = 0.0;    // used only as fallback when API omits dir/dst
  double homeLon   = 0.0;
  double maxDistNm = 100.0;  // drop contacts farther than this
};

struct ParseResult {
  bool        ok       = false;
  int         seen     = 0;   // aircraft objects in the JSON
  int         accepted = 0;   // contacts stored after filtering
  const char* error    = nullptr;
};

// Copy src into dst[0..dstSize-1], trimming leading/trailing spaces, NUL-terminated.
inline void copyTrimmed(char* dst, size_t dstSize, const char* src) {
  if (!dst || dstSize == 0) return;
  dst[0] = '\0';
  if (!src) return;
  while (*src == ' ') ++src;
  size_t end = std::strlen(src);
  while (end > 0 && (src[end - 1] == ' ')) --end;
  size_t n = end < dstSize - 1 ? end : dstSize - 1;
  std::memcpy(dst, src, n);
  dst[n] = '\0';
}

inline bool finiteNum(JsonVariantConst v, double& out) {
  // Accept any JSON number (integer or floating point), reject null/strings/NaN.
  if (v.isNull()) return false;
  if (!v.is<double>() && !v.is<long long>() && !v.is<int>()) return false;
  double d = v.as<double>();
  if (!std::isfinite(d)) return false;
  out = d;
  return true;
}

inline void buildFilter(JsonDocument& filter) {
  JsonObject ac = filter["ac"].add<JsonObject>();
  ac["hex"]      = true;
  ac["flight"]   = true;
  ac["lat"]      = true;
  ac["lon"]      = true;
  ac["alt_baro"] = true;
  ac["gs"]       = true;
  ac["track"]    = true;
  ac["dir"]      = true;
  ac["dst"]      = true;
  ac["seen_pos"] = true;
}

// Valid Mode-S id: 1-6 hex digits, with an optional leading '~' (non-ICAO/TIS-B).
inline bool isHexId(const char* s) {
  if (!s) return false;
  if (*s == '~') ++s;
  size_t n = std::strlen(s);
  if (n < 1 || n > 6) return false;
  for (size_t i = 0; i < n; ++i) {
    char c = s[i];
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F')))
      return false;
  }
  return true;
}

// Parse one aircraft JSON object into `out`. Returns true if it is a usable,
// placeable contact (valid id + position) within range.
inline bool parseOne(JsonObjectConst v, const ParseContext& ctx, Aircraft& out) {
  const char* hex = v["hex"].is<const char*>() ? v["hex"].as<const char*>() : nullptr;
  if (!hex || !hex[0]) return false;

  Aircraft a;  // fresh; preserve nothing
  // Validate the FULL trimmed id before storing, so an overlong id can't be
  // truncated into a valid-looking one (e.g. "~abcdefx" -> "~abcdef").
  char raw[16];
  copyTrimmed(raw, sizeof(raw), hex);
  for (char* p = raw; *p; ++p) *p = (char)std::tolower((unsigned char)*p);
  if (!isHexId(raw)) return false;
  size_t hn = 0;
  while (raw[hn] && hn < sizeof(a.hex) - 1) { a.hex[hn] = raw[hn]; ++hn; }
  a.hex[hn] = '\0';

  if (v["flight"].is<const char*>())
    copyTrimmed(a.flight, sizeof(a.flight), v["flight"].as<const char*>());

  // Altitude: number (feet), or the string "ground", or absent.
  JsonVariantConst alt = v["alt_baro"];
  double altNum;
  if (alt.is<const char*>()) {
    const char* s = alt.as<const char*>();
    if (s && std::strcmp(s, "ground") == 0) { a.onGround = true; a.altFt = 0; a.hasAlt = true; }
  } else if (finiteNum(alt, altNum)) {
    a.altFt = altNum; a.hasAlt = true;
  }

  double d;
  if (finiteNum(v["gs"], d))    a.gsKt = d;
  if (finiteNum(v["track"], d)) a.trackDeg = geo::wrap360(d);
  // Position age: must be a finite, non-negative number; otherwise treat as stale.
  double sp;
  a.seenPos = (finiteNum(v["seen_pos"], sp) && sp >= 0.0) ? sp : 1e9;

  // Validate lat/lon ranges before they can be stored or used as a fallback.
  double latv, lonv;
  const bool haveLat = finiteNum(v["lat"], latv) && latv >= -90.0  && latv <= 90.0;
  const bool haveLon = finiteNum(v["lon"], lonv) && lonv >= -180.0 && lonv <= 180.0;
  if (haveLat) a.lat = latv;
  if (haveLon) a.lon = lonv;
  const bool haveLatLon = haveLat && haveLon;

  // Position relative to home: prefer API-provided dir/dst, else compute it.
  double dir, dst;
  const bool haveDir = finiteNum(v["dir"], dir);
  const bool haveDst = finiteNum(v["dst"], dst) && dst >= 0.0;

  if (haveDir && haveDst) {
    a.bearingDeg = geo::wrap360(dir);
    a.distNm     = dst;
    a.hasPos     = true;
  } else if (haveLatLon) {
    a.bearingDeg = geo::bearingDeg(ctx.homeLat, ctx.homeLon, a.lat, a.lon);
    a.distNm     = geo::distanceNm(ctx.homeLat, ctx.homeLon, a.lat, a.lon);
    a.hasPos     = true;
  } else {
    return false;  // cannot place on the scope
  }

  if (!(a.distNm >= 0.0) || a.distNm > ctx.maxDistNm) return false;
  out = a;
  return true;
}

template <typename TInput>
ParseResult parse(TInput&& input, AircraftStore& store, uint32_t nowMs,
                  const ParseContext& ctx, ArduinoJson::Allocator* alloc = nullptr) {
  ParseResult res;
  JsonDocument filter;
  buildFilter(filter);

  // On device, `alloc` routes the (filtered) document into PSRAM so it never
  // competes with the TLS buffers on the internal heap. On host it is null and
  // the default allocator is used.
  JsonDocument doc = alloc ? JsonDocument(alloc) : JsonDocument();
  DeserializationError err = deserializeJson(
      doc, input, DeserializationOption::Filter(filter),
      DeserializationOption::NestingLimit(6));
  if (err) { res.error = err.c_str(); return res; }

  JsonArrayConst ac = doc["ac"].as<JsonArrayConst>();
  if (ac.isNull()) { res.ok = true; return res; }  // valid response, no aircraft

  for (JsonObjectConst v : ac) {
    res.seen++;
    Aircraft parsed;
    if (!parseOne(v, ctx, parsed)) continue;
    Aircraft* slot = store.admit(parsed.hex, parsed.distNm);
    if (!slot) continue;  // store full of nearer contacts -> drop this farther one
    parsed.used = true;
    parsed.updatedMs = nowMs;
    *slot = parsed;
    res.accepted++;
  }
  res.ok = true;
  return res;
}

}  // namespace adsb
