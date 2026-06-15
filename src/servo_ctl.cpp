// servo_ctl.cpp — physical head output with defensive clamping.
#include "servo_ctl.h"
#include "config.h"
#include <Arduino.h>
#include <cmath>

#if SERVO_BACKEND_STACKCHAN
#include <M5StackChan.h>
#else
#include <ESP32Servo.h>
#endif

namespace {
#if !SERVO_BACKEND_STACKCHAN
Servo g_panServo;
Servo g_tiltServo;
#endif

double clampd(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

#if SERVO_BACKEND_STACKCHAN
int stackChanYaw10(double panDeg) {
  const double yawDeg = clampd(panDeg - SERVO_X_CENTER_DEG, -128.0, 128.0);
  return (int)lround(yawDeg * 10.0);
}

int stackChanPitch10(double tiltDeg) {
  const double denom = SERVO_Y_HORIZON_DEG - SERVO_Y_UP_DEG;
  double pitchDeg = 0.0;
  if (std::fabs(denom) > 1e-6) {
    pitchDeg = (SERVO_Y_HORIZON_DEG - tiltDeg) * 90.0 / denom;
  }
  pitchDeg = clampd(pitchDeg, 0.0, 90.0);
  return (int)lround(pitchDeg * 10.0);
}
#endif
}  // namespace

void ServoCtl::begin() {
#if SERVO_BACKEND_STACKCHAN
  attached_ = true;
  lastPan_  = SERVO_X_CENTER_DEG;
  lastTilt_ = clampd(SERVO_Y_HORIZON_DEG, SERVO_Y_MIN_DEG, SERVO_Y_MAX_DEG);
  M5StackChan.setServoPowerEnabled(true);
  M5StackChan.Motion.setAutoAngleSyncEnabled(false);
  M5StackChan.Motion.setAutoTorqueReleaseEnabled(false);
  M5StackChan.Motion.setTorqueEnabled(true);
  M5StackChan.Motion.goHome(STACKCHAN_SERVO_SPEED);
#else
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
#endif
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
#if SERVO_BACKEND_STACKCHAN
  M5StackChan.Motion.move(stackChanYaw10(panDeg),
                          stackChanPitch10(tiltDeg),
                          STACKCHAN_SERVO_SPEED);
#else
  g_panServo.write((int)lround(panDeg));
  g_tiltServo.write((int)lround(tiltDeg));
#endif
}

void ServoCtl::release() {
  if (!attached_) return;
#if SERVO_BACKEND_STACKCHAN
  M5StackChan.Motion.setTorqueEnabled(false);
  M5StackChan.setServoPowerEnabled(false);
#else
  g_panServo.detach();
  g_tiltServo.detach();
#endif
  attached_ = false;
}
