// main.cpp — StackChan Radar firmware entry point.
//
// Ties the modules together: poll adsb.fi, keep an aircraft store, render the
// retro radar, and (optionally) point the physical head at the nearest plane.
//
// Controls:
//   - top head touch: toggle head-tracking (boots OFF)
//   - screen top tap : cycle heading mode
//   - screen long press: start IMU magnetometer figure-8 calibration (AUTO/READOUT modes)
//
// Data: adsb.fi open data (personal, non-commercial). Attribution shown on-screen.
#include <Arduino.h>
#include <M5Unified.h>
#include <WiFi.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "config.h"
#include "secrets.h"
#if SERVO_BACKEND_STACKCHAN
#include <M5StackChan.h>
#endif
#include "aircraft.h"
#include "tracker.h"
#include "servo_ctl.h"
#include "adsb_client.h"
#include "radar.h"
#include "compass.h"
#include "heading.h"
#include "track_announcer.h"

namespace {
AircraftStore g_store;
Tracker       g_tracker;
ServoCtl      g_servo;
AdsbClient    g_adsb;
Radar         g_radar;
RadarNet      g_net;
Compass       g_compass;
TrackAnnouncer g_announcer;

bool     g_tracking      = TRACKING_DEFAULT_ON;
bool     g_radarOk       = false;
uint32_t g_lastFrameMs   = 0;
uint32_t g_lastFetchMs   = 0;
uint32_t g_fetchBackoff  = 0;
uint32_t g_lastWifiTryMs = 0;

SemaphoreHandle_t g_fetchMutex = nullptr;
TaskHandle_t      g_fetchTask  = nullptr;
AircraftStore     g_fetchStore;
AdsbClient::Result g_fetchResult;
uint32_t          g_fetchStartedMs = 0;
bool              g_fetchActive = false;  // background task is running
bool              g_fetchReady  = false;  // result is waiting to be adopted

double   g_autoHeading     = HOME_HEADING_DEG;  // filtered body heading estimate
bool     g_autoHeadingInit = false;
uint32_t g_pressStartMs    = 0;
bool     g_pressActive     = false;
bool     g_pressVoid       = false;  // ignore a press that began during calibration
int16_t  g_pressY          = 0;      // press location (to pick a touch zone)
int      g_headingMode     = HEADING_MODE;  // runtime-switchable; default from config.h
Preferences g_prefs;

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
  c.minDwellMs     = TRACK_MIN_DWELL_MS;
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

// Apply the current heading mode: in MANUAL/READOUT the tracker uses the fixed
// HOME_HEADING_DEG; in AUTO it is overwritten by the IMU estimate each frame.
void applyHeadingMode() {
  g_net.headingMode = g_headingMode;
  g_autoHeadingInit = false;  // re-snap the filter on the next sample
  if (g_headingMode != HEADING_MODE_AUTO) g_tracker.setHomeHeading(HOME_HEADING_DEG);
}

// Cycle MANUAL -> AUTO -> READOUT -> ... and persist the choice to flash (NVS).
void cycleHeadingMode() {
  g_headingMode = (g_headingMode + 1) % 3;
  g_prefs.putUChar("hmode", (uint8_t)g_headingMode);
  applyHeadingMode();
}

void adsbFetchTask(void*) {
  const uint32_t startedMs = g_fetchStartedMs;
  AdsbClient::Result r = g_adsb.fetch(g_fetchStore, startedMs);

  if (g_fetchMutex) xSemaphoreTake(g_fetchMutex, portMAX_DELAY);
  g_fetchResult = r;
  g_fetchActive = false;
  g_fetchReady = true;
  g_fetchTask = nullptr;
  if (g_fetchMutex) xSemaphoreGive(g_fetchMutex);

  vTaskDelete(nullptr);
}

bool startAdsbFetch(uint32_t nowMs) {
  if (!g_fetchMutex) return false;

  xSemaphoreTake(g_fetchMutex, portMAX_DELAY);
  if (g_fetchActive || g_fetchReady) {
    xSemaphoreGive(g_fetchMutex);
    return false;
  }

  g_fetchStore = g_store;  // task works on a snapshot; render keeps using g_store
  g_fetchResult = AdsbClient::Result{};
  g_fetchStartedMs = nowMs;
  g_fetchActive = true;
  xSemaphoreGive(g_fetchMutex);

  BaseType_t ok = xTaskCreatePinnedToCore(
      adsbFetchTask, "adsb_fetch", 12288, nullptr, 1, &g_fetchTask, 0);
  if (ok == pdPASS) return true;

  xSemaphoreTake(g_fetchMutex, portMAX_DELAY);
  g_fetchActive = false;
  g_fetchTask = nullptr;
  xSemaphoreGive(g_fetchMutex);
  return false;
}

bool adoptAdsbFetch() {
  if (!g_fetchMutex) return false;

  xSemaphoreTake(g_fetchMutex, portMAX_DELAY);
  if (!g_fetchReady) {
    xSemaphoreGive(g_fetchMutex);
    return false;
  }

  const AdsbClient::Result r = g_fetchResult;
  const uint32_t startedMs = g_fetchStartedMs;
  if (r.ok && r.httpCode == 200) {
    g_store = g_fetchStore;
  }
  g_fetchReady = false;
  xSemaphoreGive(g_fetchMutex);

  g_net.httpCode = r.httpCode;
  if (r.ok && r.httpCode == 200) {
    g_net.lastFetchOk = true;
    g_net.lastUpdateMs = startedMs;
    g_fetchBackoff = 0;
  } else {
    g_net.lastFetchOk = false;
    g_fetchBackoff = g_fetchBackoff ? std::min<uint32_t>(g_fetchBackoff * 2, 30000) : 3000;
  }
  return true;
}
}  // namespace

void setup() {
#if SERVO_BACKEND_STACKCHAN
  M5StackChan.begin();
#else
  auto cfg = M5.config();
  M5.begin(cfg);
#endif
  M5.Display.setRotation(1);
  M5.Display.setBrightness(180);

  splash("Booting...");
  g_servo.begin();              // attaches + commands a safe pose immediately
  g_announcer.begin();
  g_fetchMutex = xSemaphoreCreateMutex();

  splash("Connecting WiFi...");
  connectWifi();

  g_tracker.begin(makeTrackerConfig());
  g_compass.begin();
  // Fetch/keep contacts out to whichever is larger: the display ring or the
  // tracking range (so the scope isn't starved when MAX_TRACK_NM < RADAR_RANGE_NM).
  const double storeRangeNm =
      RADAR_RANGE_NM > MAX_TRACK_NM ? RADAR_RANGE_NM : MAX_TRACK_NM;
  g_adsb.begin(HOME_LAT, HOME_LON, API_FETCH_NM, storeRangeNm);

  // Heading mode is runtime-switchable (tap the heading readout) and remembered
  // across reboots; config.h HEADING_MODE is just the factory default.
  g_prefs.begin("scradar", false);
  int saved = g_prefs.getUChar("hmode", (uint8_t)HEADING_MODE);
  g_headingMode = (saved >= 0 && saved <= 2) ? saved : HEADING_MODE;
  applyHeadingMode();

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
#if SERVO_BACKEND_STACKCHAN
  M5StackChan.update();
#else
  M5.update();
#endif
  const uint32_t now = millis();

  // Input (every loop, before the frame limiter so nothing is dropped):
  //   top head touch                 -> toggle tracking
  //   short tap on the top HUD strip -> cycle heading mode
  //   long press on screen           -> start IMU calibration (in AUTO/READOUT)
#if SERVO_BACKEND_STACKCHAN
  if (g_radarOk && !g_compass.calibrating() && M5StackChan.TouchSensor.wasClicked()) {
    g_tracking = !g_tracking;
  }
#endif
  {
    auto td = M5.Touch.getDetail();
    const bool imuMode = (g_headingMode != HEADING_MODE_MANUAL) && g_compass.available();
    if (td.wasPressed()) {
      g_pressStartMs = now;
      g_pressActive  = true;
      g_pressVoid    = g_compass.calibrating();  // a press begun during cal is ignored
      g_pressY       = td.y;
    }
    if (g_pressActive && !td.isPressed()) {
      g_pressActive = false;
      const uint32_t dur = now - g_pressStartMs;
      if (g_pressVoid || g_compass.calibrating()) {
        // ignore: press overlapped a calibration
      } else if (dur >= 800) {
        if (imuMode) {            // long press starts calibration (only if it can)
          g_tracking = false;     // don't auto-resume tracking when cal ends
          g_compass.startCalibration(MAG_CALIB_SECONDS * 1000, now);
        }
      } else if (g_pressY < 16) {  // short tap on the heading/HUD strip -> cycle mode
        cycleHeadingMode();
#if !SERVO_BACKEND_STACKCHAN
      } else if (g_radarOk) {      // PWM fallback: short tap on the scope -> toggle tracking
        g_tracking = !g_tracking;
#endif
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
  if (g_headingMode != HEADING_MODE_MANUAL && g_compass.available()) {
    g_compass.update();
    // Do NOT feed the filter while calibrating (the user is rotating the device
    // and M5Unified is actively adjusting offsets).
    if (!g_compass.calibrating() && g_compass.magValid()) {
      const double body = heading::bodyFromImu(g_compass.faceHeadingDeg(),
                                               g_servo.lastPan(),
                                               SERVO_X_CENTER_DEG, SERVO_X_SIGN);
      if (!g_autoHeadingInit) { g_autoHeading = body; g_autoHeadingInit = true; }
      else g_autoHeading = heading::lowpass(g_autoHeading, body, HEADING_FILTER_ALPHA);
      if (g_headingMode == HEADING_MODE_AUTO) g_tracker.setHomeHeading(g_autoHeading);
    }
  }
  const bool wasCalibrating = g_compass.calibrating();
  g_compass.service(now);  // finalizes calibration when its timer expires
  if (wasCalibrating && !g_compass.calibrating()) {
    g_autoHeadingInit = false;  // snap cleanly to the first post-calibration sample
  }

  // Heading/calibration HUD state.
  g_net.headingMode = g_headingMode;
  g_net.tracking = g_tracking;
  g_net.magValid = g_compass.magValid();
  g_net.calibrating = g_compass.calibrating();
  g_net.calibSecLeft = g_compass.secondsLeft(now);
  g_net.headingDeg = (g_headingMode != HEADING_MODE_MANUAL && g_compass.magValid())
                         ? g_autoHeading : g_tracker.homeHeading();

  // While calibrating: freeze the head and show the calibration screen — and do
  // it BEFORE any (blocking) network work so calibration stays responsive.
  if (g_compass.calibrating()) {
    g_radar.render(g_store, Tracker::Status{}, g_net, now);
    return;
  }

  // WiFi keep-alive.
  if (WiFi.status() != WL_CONNECTED && now - g_lastWifiTryMs > 5000) {
    g_lastWifiTryMs = now;
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
  g_net.wifiUp = (WiFi.status() == WL_CONNECTED);
  g_net.rssi   = g_net.wifiUp ? WiFi.RSSI() : 0;

  // Poll adsb.fi on schedule (with exponential backoff on failure).
  adoptAdsbFetch();
  if (g_net.wifiUp && now - g_lastFetchMs >= POLL_INTERVAL_MS + g_fetchBackoff) {
    if (startAdsbFetch(now)) g_lastFetchMs = now;
  }

  // Expire stale contacts every frame so the scope reflects reality.
  g_store.ageOut(now, AIRCRAFT_TTL_MS);
  g_net.contacts = g_store.count();

  // Control: select/track target and move the head (servo layer re-clamps).
  Tracker::Status st = g_tracker.update(g_store, g_tracking, now);
  const bool atNeutral =
      std::fabs(st.panDeg - SERVO_X_CENTER_DEG) < 0.6 &&
      std::fabs(st.tiltDeg - SERVO_Y_HORIZON_DEG) < 0.6;
  if (g_tracking || !atNeutral) {
    g_servo.writePanTilt(st.panDeg, st.tiltDeg);
  }

  g_radar.render(g_store, st, g_net, now);
  if (st.hasTarget && st.targetChanged) {
    g_announcer.announce(st.targetFlight, st.targetHex);
  }
}
