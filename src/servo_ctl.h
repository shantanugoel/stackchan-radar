// servo_ctl.h — physical servo output layer. Final safety clamps, NaN/Inf
// rejection, and graceful detach live here. This is the ONLY place that moves
// the head; the tilt axis is hard-limited to protect the StackChan hardware.
#pragma once

class ServoCtl {
 public:
  void begin();                              // attach servos, go to a safe pose
  void writePanTilt(double panDeg, double tiltDeg);  // clamps + writes
  void release();                            // detach (head goes limp, saves power)
  bool attached() const { return attached_; }
  double lastPan() const { return lastPan_; }
  double lastTilt() const { return lastTilt_; }

 private:
  bool   attached_ = false;
  double lastPan_  = 90.0;
  double lastTilt_ = 60.0;
};
