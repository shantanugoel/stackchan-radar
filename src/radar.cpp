// radar.cpp — the look: phosphor scope, comet sweep, glowing blips, target
// reticle, CRT scanlines/noise, and a status HUD. Drawn to an off-screen PSRAM
// sprite each frame and pushed in one shot for flicker-free animation.
#include "radar.h"
#include <Arduino.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "config.h"
#include "geo.h"

using geo::wrap180;
using geo::clampd;

static float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

uint16_t Radar::phosphor(float b) const {
  b = clampf(b * flicker_, 0.0f, 1.0f);
  // Classic CRT P1 phosphor: dominant green, a touch of red/blue for warmth.
  uint8_t g = (uint8_t)(b * 255.0f);
  uint8_t r = (uint8_t)(b * 70.0f);
  uint8_t bl = (uint8_t)(b * 40.0f);
  return canvas_.color565(r, g, bl);
}

bool Radar::begin() {
  const int W = M5.Display.width();
  const int H = M5.Display.height();
  cx_ = W * 0.5f;
  const int topH = 14, botH = 26;
  cy_ = topH + (H - topH - botH) * 0.5f;
  r_  = std::min(W * 0.5f - 4.0f, (H - topH - botH) * 0.5f - 2.0f);

  canvas_.setColorDepth(16);
  canvas_.setPsram(true);
  if (!canvas_.createSprite(W, H)) {
    ready_ = false;
    return false;
  }
  canvas_.setTextWrap(false);
  ready_ = true;
  lastFrameMs_ = millis();
  return true;
}

void Radar::drawGrid() {
  const uint16_t dim  = phosphor(0.22f);
  const uint16_t mid  = phosphor(0.40f);
  const uint16_t edge = phosphor(0.65f);

  // Range rings + NM labels (along the NE diagonal to dodge the crosshairs).
  canvas_.setTextSize(1);
  for (int k = 1; k <= 4; ++k) {
    float frac = k / 4.0f;
    float rr = r_ * frac;
    canvas_.drawCircle(cx_, cy_, rr, k == 4 ? edge : dim);
    char lbl[8];
    snprintf(lbl, sizeof(lbl), "%d", (int)lroundf(RADAR_RANGE_NM * frac));
    float lx = cx_ + rr * 0.7071f + 2;
    float ly = cy_ - rr * 0.7071f - 2;
    canvas_.setTextColor(mid);
    canvas_.drawString(lbl, (int)lx, (int)ly);
  }

  // Crosshair (N-S, E-W) and 45-degree bearing spokes.
  canvas_.drawLine(cx_ - r_, cy_, cx_ + r_, cy_, dim);
  canvas_.drawLine(cx_, cy_ - r_, cx_, cy_ + r_, dim);
  for (int a = 45; a < 360; a += 90) {
    float rad = geo::deg2rad(a);
    canvas_.drawLine(cx_, cy_, cx_ + r_ * sinf(rad), cy_ - r_ * cosf(rad), phosphor(0.14f));
  }

  // Compass labels.
  canvas_.setTextColor(edge);
  canvas_.drawString("N", (int)cx_ - 2, (int)(cy_ - r_ - 11));
  canvas_.drawString("S", (int)cx_ - 2, (int)(cy_ + r_ + 2));
  canvas_.drawString("W", (int)(cx_ - r_ - 9), (int)cy_ - 3);
  canvas_.drawString("E", (int)(cx_ + r_ + 3), (int)cy_ - 3);

  canvas_.fillCircle(cx_, cy_, 1, edge);  // centre = home
}

void Radar::drawSweep() {
  // Comet-tail sweep: a bright leading edge with a fading trail behind it.
  const int trail = 26;
  const float step = 2.4f;
  for (int k = trail; k >= 0; --k) {
    float a = sweepDeg_ - k * step;
    float rad = geo::deg2rad(a);
    float b = 0.85f * (1.0f - (float)k / (trail + 1));
    canvas_.drawLine(cx_, cy_,
                     cx_ + r_ * sinf(rad), cy_ - r_ * cosf(rad),
                     phosphor(b * b));
  }
  // Leading edge, extra crisp.
  float rad = geo::deg2rad(sweepDeg_);
  canvas_.drawLine(cx_, cy_, cx_ + r_ * sinf(rad), cy_ - r_ * cosf(rad), phosphor(1.0f));
}

void Radar::drawBlips(AircraftStore& store, const Tracker::Status& tk, uint32_t nowMs) {
  for (int i = 0; i < store.capacity(); ++i) {
    const Aircraft* a = store.at(i);
    if (!a || !a->used || !a->hasPos) continue;
    float frac = a->distNm / RADAR_RANGE_NM;
    if (frac > 1.0f) continue;  // beyond scope

    geo::ScreenPt p = geo::polarToScreen(a->bearingDeg, frac, cx_, cy_, r_);

    // Phosphor persistence: brightest just after the sweep passes the bearing.
    float da = fabsf((float)wrap180(sweepDeg_ - a->bearingDeg));
    float glow = clampf(1.0f - da / (float)PHOSPHOR_PERSIST_DEG, 0.0f, 1.0f);
    float effSeen = (float)a->seenPos + (float)(uint32_t)(nowMs - a->updatedMs) / 1000.0f;
    float recency = clampf(1.0f - effSeen / (float)MAX_SEEN_SEC, 0.35f, 1.0f);
    float b = (0.40f + 0.60f * glow) * recency;

    bool isTarget = tk.hasTarget && std::strncmp(a->hex, tk.targetHex, sizeof(a->hex)) == 0;
    uint16_t col = isTarget ? canvas_.color565(255, 80, 40) /* amber target */
                            : phosphor(b);

    // Heading vector (where the aircraft is going).
    if (a->gsKt > 5) {
      float hr = geo::deg2rad(a->trackDeg);
      canvas_.drawLine(p.x, p.y, p.x + 6 * sinf(hr), p.y - 6 * cosf(hr), phosphor(b * 0.7f));
    }
    canvas_.fillCircle(p.x, p.y, a->onGround ? 1 : 2, col);
    if (glow > 0.6f && !a->onGround)
      canvas_.drawCircle(p.x, p.y, 3, phosphor(b * 0.5f));  // fresh-paint halo
  }

  // Label the nearest few contacts (selection sort over a small N).
  bool labelled[RADAR_MAX_AIRCRAFT] = {false};
  for (int n = 0; n < LABEL_NEAREST_N; ++n) {
    int best = -1; double bd = 1e18;
    for (int i = 0; i < store.capacity(); ++i) {
      const Aircraft* a = store.at(i);
      if (!a || !a->used || !a->hasPos || labelled[i]) continue;
      if (a->distNm / RADAR_RANGE_NM > 1.0) continue;
      if (a->distNm < bd) { bd = a->distNm; best = i; }
    }
    if (best < 0) break;
    labelled[best] = true;
    const Aircraft* a = store.at(best);
    geo::ScreenPt p = geo::polarToScreen(a->bearingDeg, a->distNm / RADAR_RANGE_NM, cx_, cy_, r_);
    char lbl[20];
    const char* id = a->flight[0] ? a->flight : a->hex;
    if (a->onGround)      snprintf(lbl, sizeof(lbl), "%s GND", id);
    else if (a->hasAlt)   snprintf(lbl, sizeof(lbl), "%s F%03d", id, (int)lround(a->altFt / 100.0));
    else                  snprintf(lbl, sizeof(lbl), "%s", id);
    canvas_.setTextColor(phosphor(0.7f));
    canvas_.drawString(lbl, (int)p.x + 4, (int)p.y - 3);
  }
}

void Radar::drawTarget(AircraftStore& store, const Tracker::Status& tk) {
  if (!tk.hasTarget) return;
  for (int i = 0; i < store.capacity(); ++i) {
    const Aircraft* a = store.at(i);
    if (!a || !a->used) continue;
    if (std::strncmp(a->hex, tk.targetHex, sizeof(a->hex)) != 0) continue;
    if (a->distNm / RADAR_RANGE_NM > 1.0) return;
    geo::ScreenPt p = geo::polarToScreen(a->bearingDeg, a->distNm / RADAR_RANGE_NM, cx_, cy_, r_);
    uint16_t amber = canvas_.color565(255, 110, 40);
    // Lock line from centre + corner-bracket reticle.
    canvas_.drawLine(cx_, cy_, p.x, p.y, canvas_.color565(120, 50, 20));
    int s = 7;
    canvas_.drawLine(p.x - s, p.y - s, p.x - s + 3, p.y - s, amber);
    canvas_.drawLine(p.x - s, p.y - s, p.x - s, p.y - s + 3, amber);
    canvas_.drawLine(p.x + s, p.y - s, p.x + s - 3, p.y - s, amber);
    canvas_.drawLine(p.x + s, p.y - s, p.x + s, p.y - s + 3, amber);
    canvas_.drawLine(p.x - s, p.y + s, p.x - s + 3, p.y + s, amber);
    canvas_.drawLine(p.x - s, p.y + s, p.x - s, p.y + s - 3, amber);
    canvas_.drawLine(p.x + s, p.y + s, p.x + s - 3, p.y + s, amber);
    canvas_.drawLine(p.x + s, p.y + s, p.x + s, p.y + s - 3, amber);
    return;
  }
}

void Radar::drawHud(AircraftStore& store, const Tracker::Status& tk,
                    const RadarNet& net, uint32_t nowMs) {
  const int W = M5.Display.width();
  const int H = M5.Display.height();
  const uint16_t hi  = phosphor(0.85f);
  const uint16_t lo  = phosphor(0.55f);
  canvas_.setTextSize(1);

  // Top bar: title, live heading + source, range.
  canvas_.setTextColor(hi);
  canvas_.drawString("STACKCHAN RADAR", 3, 3);
  const char* hmode = net.headingMode == 1 ? "AUT"
                    : net.headingMode == 2 ? "IMU" : "MAN";
  char hdg[20];
  if (net.headingMode != 0 && !net.magValid)
    snprintf(hdg, sizeof(hdg), "HDG --- %s", hmode);   // IMU mode but no mag yet
  else
    snprintf(hdg, sizeof(hdg), "HDG %03d %s", (int)lround(geo::wrap360(net.headingDeg)), hmode);
  canvas_.setTextColor(lo);
  canvas_.drawString(hdg, W / 2 - 36, 3);
  char rng[20];
  snprintf(rng, sizeof(rng), "RNG %dNM", (int)RADAR_RANGE_NM);
  canvas_.drawString(rng, W - 56, 3);
  canvas_.drawFastHLine(0, 13, W, phosphor(0.3f));

  // Bottom block: two rows.
  canvas_.drawFastHLine(0, H - 26, W, phosphor(0.3f));
  char line[56];

  // Row 1: contacts + current target details.
  if (tk.hasTarget) {
    const char* id = tk.targetFlight[0] ? tk.targetFlight : tk.targetHex;
    snprintf(line, sizeof(line), "CT %d  TGT %s %.0fNM BRG%03d EL%02d",
             net.contacts, id, tk.distNm, (int)lround(geo::wrap360(tk.bearingDeg)),
             (int)lround(tk.elevDeg));
  } else {
    int near = store.nearestIndex();
    if (near >= 0) {
      const Aircraft* a = store.at(near);
      const char* id = a->flight[0] ? a->flight : a->hex;
      snprintf(line, sizeof(line), "CT %d  NEAR %s %.0fNM BRG%03d",
               net.contacts, id, a->distNm, (int)lround(geo::wrap360(a->bearingDeg)));
    } else {
      snprintf(line, sizeof(line), "CT %d  NO CONTACTS", net.contacts);
    }
  }
  canvas_.setTextColor(hi);
  canvas_.drawString(line, 3, H - 23);

  // Row 2: attribution (required) + link health + tracking state.
  canvas_.setTextColor(lo);
  canvas_.drawString("DATA: ADSB.FI", 3, H - 11);

  char net2[28];
  uint32_t age = net.lastUpdateMs ? (nowMs - net.lastUpdateMs) / 1000 : 999;
  if (net.wifiUp) snprintf(net2, sizeof(net2), "WIFI %d  %lus", net.rssi, (unsigned long)age);
  else            snprintf(net2, sizeof(net2), "WIFI --");
  canvas_.drawString(net2, W / 2 - 30, H - 11);

  // Tracking pill (amber when ON).
  if (net.tracking) {
    canvas_.setTextColor(canvas_.color565(255, 140, 40));
    canvas_.drawString(tk.reachable || !tk.hasTarget ? "TRK ON" : "TRK ON*", W - 44, H - 11);
  } else {
    canvas_.setTextColor(lo);
    canvas_.drawString("TRK OFF", W - 44, H - 11);
  }
}

void Radar::drawCrt() {
  const int W = M5.Display.width();
  const int H = M5.Display.height();
#if CRT_NOISE
  for (int i = 0; i < 18; ++i) {
    int x = random(W), y = random((int)(cy_ - r_), (int)(cy_ + r_));
    canvas_.drawPixel(x, y, phosphor(0.10f + 0.06f * (random(100) / 100.0f)));
  }
#endif
#if CRT_SCANLINES
  uint16_t dark = canvas_.color565(0, 18, 0);
  for (int y = 14; y < H - 26; y += 4) canvas_.drawFastHLine(0, y, W, dark);
#endif
}

void Radar::drawCalib(const RadarNet& net) {
  const int W = M5.Display.width();
  const int H = M5.Display.height();
  canvas_.fillRect(0, 0, W, H, canvas_.color565(0, 6, 0));
  const uint16_t amber = canvas_.color565(255, 140, 40);
  const uint16_t hi = phosphor(0.85f);
  // Spinning ring to invite a figure-8 rotation.
  for (int a = 0; a < 360; a += 18) {
    float r1 = geo::deg2rad(a + (millis() / 6) % 360);
    canvas_.drawLine(cx_, cy_, cx_ + r_ * 0.7f * sinf(r1), cy_ - r_ * 0.7f * cosf(r1), phosphor(0.25f));
  }
  canvas_.setTextSize(2);
  canvas_.setTextColor(amber);
  canvas_.drawString("CALIBRATING", cx_ - 66, cy_ - 40);
  canvas_.setTextSize(1);
  canvas_.setTextColor(hi);
  canvas_.drawString("Rotate StackChan slowly in a", cx_ - 84, cy_ - 8);
  canvas_.drawString("figure-8 until this finishes", cx_ - 84, cy_ + 4);
  char t[20];
  snprintf(t, sizeof(t), "%d s", net.calibSecLeft);
  canvas_.setTextSize(2);
  canvas_.drawString(t, cx_ - 12, cy_ + 24);
}

void Radar::render(AircraftStore& store, const Tracker::Status& tk,
                   const RadarNet& net, uint32_t nowMs) {
  if (!ready_) return;
  uint32_t now = millis();
  float dt = (now - lastFrameMs_) / 1000.0f;
  if (dt < 0 || dt > 1.0f) dt = 0.0f;
  lastFrameMs_ = now;

  if (net.calibrating) {           // dedicated full-screen calibration view
    drawCalib(net);
    drawCrt();
    canvas_.pushSprite(0, 0);
    return;
  }

  sweepDeg_ = (float)geo::wrap360(sweepDeg_ + SWEEP_DEG_PER_SEC * dt);
  // Subtle CRT brightness flicker.
  flicker_ = 0.93f + 0.07f * (random(100) / 100.0f);

  canvas_.fillScreen(canvas_.color565(0, 6, 0));  // very dark green-black
  drawGrid();
  drawSweep();
  drawBlips(store, tk, nowMs);
  drawTarget(store, tk);
  drawHud(store, tk, net, nowMs);
  drawCrt();
  canvas_.pushSprite(0, 0);
}
