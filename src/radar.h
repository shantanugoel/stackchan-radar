// radar.h — retro green-phosphor radar renderer (M5Canvas sprite in PSRAM).
#pragma once
#include <M5Unified.h>
#include <cstdint>
#include "aircraft.h"
#include "tracker.h"

struct RadarNet {
  bool     wifiUp = false;
  int      rssi = 0;
  int      contacts = 0;
  bool     tracking = false;
  bool     lastFetchOk = false;
  uint32_t lastUpdateMs = 0;   // millis() of last successful fetch
  int      httpCode = 0;
  // Heading source state (IMU compass feature).
  int      headingMode = 0;    // 0=MANUAL, 1=AUTO, 2=READOUT
  double   headingDeg = 0;     // heading currently shown (in-use or live IMU)
  bool     magValid = false;   // IMU magnetometer producing data
  bool     calibrating = false;
  int      calibSecLeft = 0;
};

class Radar {
 public:
  bool begin();  // allocate sprite; false if PSRAM alloc failed
  void render(AircraftStore& store, const Tracker::Status& tk,
              const RadarNet& net, uint32_t nowMs);

 private:
  uint16_t phosphor(float b) const;             // brightness 0..1 -> 565 green
  void drawGrid();
  void drawSweep();
  void drawBlips(AircraftStore& store, const Tracker::Status& tk, uint32_t nowMs);
  void drawTarget(AircraftStore& store, const Tracker::Status& tk);
  void drawHud(AircraftStore& store, const Tracker::Status& tk,
               const RadarNet& net, uint32_t nowMs);
  void drawCrt();
  void drawCalib(const RadarNet& net);

  M5Canvas canvas_{&M5.Display};
  bool   ready_ = false;
  float  cx_ = 160, cy_ = 114, r_ = 98;
  float  sweepDeg_ = 0;
  uint32_t lastFrameMs_ = 0;
  float  flicker_ = 1.0f;
};
