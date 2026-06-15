// main.cpp — StackChan Radar firmware entry point.
//
// Ties the modules together: poll adsb.fi, keep an aircraft store, render the
// retro radar, and (optionally) point the physical head at the nearest plane.
//
// Controls:
//   - short tap  : toggle head-tracking (boots OFF)
//   - long press : start IMU magnetometer figure-8 calibration (AUTO/READOUT modes)
//
// Data: adsb.fi open data (personal, non-commercial). Attribution shown on-screen.
#include <Arduino.h>
#include <M5Unified.h>
#include <WiFi.h>

#include "config.h"
#include "secrets.h"
#include "aircraft.h"
#include "tracker.h"
#include "servo_ctl.h"
#include "adsb_client.h"
#include "radar.h"
#include "compass.h"
#include "heading.h"

namespace {
AircraftStore g_store;
Tracker       g_tracker;
ServoCtl      g_servo;
AdsbClient    g_adsb;
Radar         g_radar;
RadarNet      g_net;
Compass       g_compass;

bool     g_tracking      = TRACKING_DEFAULT_ON;
bool     g_radarOk       = false;
uint32_t g_lastFrameMs   = 0;
uint32_t g_lastFetchMs   = 0;
uint32_t g_fetchBackoff  = 0;
uint32_t g_lastWifiTryMs = 0;

double   g_autoHeading     = HOME_HEADING_DEG;  // filtered body heading estimate
bool     g_autoHeadingInit = false;
uint32_t g_pressStartMs    = 0;
bool     g_pressActive     = false;

Tracker::Config makeTrackerConfig() {
  Tracker::Config c;
  c.point.homeHeadingDeg   = HOME_HEADING_DEG;
  c.point.panCenterDeg     = SERVO_X_CENTER_DEG;
  c.point.panMinDeg        = SERVO_X_MIN_DEG;
  c.point.panMaxDeg        = SERVO_X_MAX_DEG;
  c.point.panSign          = SERVO_X_SIGN;
  c.point.homeElevFt       = HOME_ELEV_FT;
  c.point.tiltHorizonDeg   = SERVO_Y_HORIZON_DEG;
  c.point.tiltUpDeg        = SERVO_Y_UP_DEG;
  c.point.elevFullScaleDeg = ELEV_FULL_SCALE_DEG;
  c.point.tiltMinDeg       = SERVO_Y_MIN_DEG;
  c.point.tiltMaxDeg       = SERVO_Y_MAX_DEG;
  c.maxTrackNm     = MAX_TRACK_NM;
  c.minAltFt       = MIN_TRACK_ALT_FT;
  c.maxSeenSec     = MAX_SEEN_SEC;
  c.switchMarginNm = SWITCH_MARGIN_NM;
  c.maxStepDeg     = SERVO_MAX_STEP_DEG;
  c.deadbandDeg    = SERVO_DEADBAND_DEG;
  c.neutralPanDeg  = SERVO_X_CENTER_DEG;
  c.neutralTiltDeg = SERVO_Y_HORIZON_DEG;
  return c;
}

void splash(const char* msg) {
  M5.Display.fillScreen(M5.Display.color565(0, 6, 0));
  M5.Display.setTextColor(M5.Display.color565(60, 255, 90));
  M5.Display.setTextSize(2);
  M5.Display.setCursor(10, 40);
  M5.Display.print("STACKCHAN RADAR");
  M5.Display.setTextSize(1);
  M5.Display.setCursor(10, 80);
  M5.Display.print(msg);
}

void connectWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 12000) {
    delay(250);
  }
}
}  // namespace

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  M5.Display.setRotation(1);
  M5.Display.setBrightness(180);

  splash("Booting...");
  g_servo.begin();              // attaches + commands a safe pose immediately

  splash("Connecting WiFi...");
  connectWifi();

  g_tracker.begin(makeTrackerConfig());
  g_compass.begin();
  // Fetch/keep contacts out to whichever is larger: the display ring or the
  // tracking range (so the scope isn't starved when MAX_TRACK_NM < RADAR_RANGE_NM).
  const double storeRangeNm =
      RADAR_RANGE_NM > MAX_TRACK_NM ? RADAR_RANGE_NM : MAX_TRACK_NM;
  g_adsb.begin(HOME_LAT, HOME_LON, API_FETCH_NM, storeRangeNm);

  g_net.headingMode = HEADING_MODE;

  g_radarOk = g_radar.begin();
  if (!g_radarOk) {
    // No scope -> don't move the head blind; keep tracking disabled.
    g_tracking = false;
    splash("ERROR: display sprite alloc failed (PSRAM?)");
    delay(3000);
  }
  g_lastFrameMs = millis();
}

void loop() {
  M5.update();
  const uint32_t now = millis();
  const int kHeadingMode = HEADING_MODE;

  // Input (every loop, before the frame limiter so nothing is dropped):
  //   short tap  -> toggle tracking;  long press -> start IMU calibration.
  {
    auto td = M5.Touch.getDetail();
    const bool imuMode = (kHeadingMode != HEADING_MODE_MANUAL) && g_compass.available();
    if (td.wasPressed()) { g_pressStartMs = now; g_pressActive = true; }
    if (g_pressActive && !td.isPressed()) {
      g_pressActive = false;
      const uint32_t dur = now - g_pressStartMs;
      if (g_compass.calibrating()) {
        // ignore input while calibrating
      } else if (dur >= 800 && imuMode) {
        g_compass.startCalibration(MAG_CALIB_SECONDS * 1000, now);
      } else if (g_radarOk) {
        g_tracking = !g_tracking;
      }
    }
  }

  // Frame limiter — keeps sweep/servo cadence consistent.
  if (now - g_lastFrameMs < (uint32_t)(1000 / RADAR_TARGET_FPS)) {
    delay(2);
    return;
  }
  g_lastFrameMs = now;

  // IMU compass: derive the body heading and (in AUTO) feed it to the tracker.
  if (kHeadingMode != HEADING_MODE_MANUAL && g_compass.available()) {
    g_compass.update();
    if (g_compass.magValid()) {
      const double body = heading::bodyFromImu(g_compass.faceHeadingDeg(),
                                               g_servo.lastPan(),
                                               SERVO_X_CENTER_DEG, SERVO_X_SIGN);
      if (!g_autoHeadingInit) { g_autoHeading = body; g_autoHeadingInit = true; }
      else g_autoHeading = heading::lowpass(g_autoHeading, body, HEADING_FILTER_ALPHA);
      if (kHeadingMode == HEADING_MODE_AUTO) g_tracker.setHomeHeading(g_autoHeading);
    }
  }
  g_compass.service(now);  // finalizes calibration when its timer expires

  // WiFi keep-alive.
  if (WiFi.status() != WL_CONNECTED && now - g_lastWifiTryMs > 5000) {
    g_lastWifiTryMs = now;
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
  g_net.wifiUp = (WiFi.status() == WL_CONNECTED);
  g_net.rssi   = g_net.wifiUp ? WiFi.RSSI() : 0;

  // Poll adsb.fi on schedule (with exponential backoff on failure).
  if (g_net.wifiUp && now - g_lastFetchMs >= POLL_INTERVAL_MS + g_fetchBackoff) {
    g_lastFetchMs = now;
    AdsbClient::Result r = g_adsb.fetch(g_store, now);
    g_net.httpCode = r.httpCode;
    if (r.ok && r.httpCode == 200) {
      g_net.lastFetchOk = true;
      g_net.lastUpdateMs = now;
      g_fetchBackoff = 0;
    } else {
      g_net.lastFetchOk = false;
      g_fetchBackoff = g_fetchBackoff ? std::min<uint32_t>(g_fetchBackoff * 2, 30000) : 3000;
    }
  }

  // Expire stale contacts every frame so the scope reflects reality.
  g_store.ageOut(now, AIRCRAFT_TTL_MS);
  g_net.contacts = g_store.count();
  g_net.tracking = g_tracking;
  g_net.magValid = g_compass.magValid();
  g_net.calibrating = g_compass.calibrating();
  g_net.calibSecLeft = g_compass.secondsLeft(now);
  g_net.headingDeg = (kHeadingMode != HEADING_MODE_MANUAL && g_compass.magValid())
                         ? g_autoHeading : g_tracker.homeHeading();

  // While calibrating, freeze the head and show the calibration screen.
  if (g_compass.calibrating()) {
    g_radar.render(g_store, Tracker::Status{}, g_net, now);
    return;
  }

  // Control: select/track target and move the head (servo layer re-clamps).
  Tracker::Status st = g_tracker.update(g_store, g_tracking, now);
  const bool atNeutral =
      std::fabs(st.panDeg - SERVO_X_CENTER_DEG) < 0.6 &&
      std::fabs(st.tiltDeg - SERVO_Y_HORIZON_DEG) < 0.6;
  if (g_tracking || !atNeutral) {
    g_servo.writePanTilt(st.panDeg, st.tiltDeg);
  }

  g_radar.render(g_store, st, g_net, now);
}
