// servo_ctl.cpp — ESP32Servo-backed implementation with defensive clamping.
#include "servo_ctl.h"
#include <Arduino.h>
#include <ESP32Servo.h>
#include <cmath>
#include "config.h"

namespace {
Servo g_panServo;
Servo g_tiltServo;

double clampd(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
}  // namespace

void ServoCtl::begin() {
  // ESP32Servo needs LEDC timers allocated before attach.
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  g_panServo.setPeriodHertz(50);
  g_tiltServo.setPeriodHertz(50);
  g_panServo.attach(SERVO_X_PIN, SERVO_MIN_US, SERVO_MAX_US);
  g_tiltServo.attach(SERVO_Y_PIN, SERVO_MIN_US, SERVO_MAX_US);
  attached_ = true;
  // Command an explicit safe pose immediately on power-up.
  lastPan_  = SERVO_X_CENTER_DEG;
  lastTilt_ = clampd(SERVO_Y_HORIZON_DEG, SERVO_Y_MIN_DEG, SERVO_Y_MAX_DEG);
  g_panServo.write((int)lround(lastPan_));
  g_tiltServo.write((int)lround(lastTilt_));
}

void ServoCtl::writePanTilt(double panDeg, double tiltDeg) {
  if (!attached_) return;
  // Reject non-finite commands outright — hold the last good pose.
  if (!std::isfinite(panDeg) || !std::isfinite(tiltDeg)) return;

  // Final, authoritative safety clamps (defense in depth vs. tracker math).
  panDeg  = clampd(panDeg,  SERVO_X_MIN_DEG, SERVO_X_MAX_DEG);
  tiltDeg = clampd(tiltDeg, SERVO_Y_MIN_DEG, SERVO_Y_MAX_DEG);

  lastPan_  = panDeg;
  lastTilt_ = tiltDeg;
  g_panServo.write((int)lround(panDeg));
  g_tiltServo.write((int)lround(tiltDeg));
}

void ServoCtl::release() {
  if (!attached_) return;
  g_panServo.detach();
  g_tiltServo.detach();
  attached_ = false;
}
