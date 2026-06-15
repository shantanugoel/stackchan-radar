// AudioOutput.h — minimal ESP8266Audio-compatible interface used by ESP8266SAM.
//
// The full ESP8266Audio package currently pulls I2S backends that do not build
// against this CoreS3 Arduino platform. ESP8266SAM only needs this base class;
// TrackAnnouncer provides the concrete M5Unified speaker implementation.
#pragma once

#include <cstdint>

class AudioOutput {
 public:
  virtual ~AudioOutput() = default;

  virtual bool begin() { return true; }
  virtual bool ConsumeSample(int16_t sample[2]) = 0;
  virtual void flush() {}
  virtual bool stop() { return true; }

  virtual bool SetRate(int hz) {
    hertz = hz;
    return true;
  }

  virtual bool SetChannels(int chan) {
    channels = chan;
    return true;
  }

  virtual bool SetBitsPerSample(int bits) {
    bps = bits;
    return true;
  }

 protected:
  int hertz = 44100;
  int channels = 2;
  int bps = 16;
};
