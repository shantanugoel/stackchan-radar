// track_announcer.cpp — offline SAM speech through M5Unified's Speaker.
#include "track_announcer.h"
#include "config.h"

#if TRACK_ANNOUNCE_ENABLED
#include <Arduino.h>
#include <M5Unified.h>
#include <AudioOutput.h>
#include <ESP8266SAM.h>
#include <cctype>
#include <cstdio>
#include <cstring>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

namespace {
static constexpr uint8_t kSpeakerChannel = 7;
static constexpr size_t  kPhraseLen      = 128;

SemaphoreHandle_t g_mutex = nullptr;
TaskHandle_t      g_task  = nullptr;
char              g_pendingPhrase[kPhraseLen] = {0};
bool              g_hasPending = false;

class AudioOutputM5Speaker : public AudioOutput {
 public:
  explicit AudioOutputM5Speaker(m5::Speaker_Class* speaker,
                                uint8_t channel = kSpeakerChannel)
      : speaker_(speaker), channel_(channel) {}

  bool begin() override {
    triIndex_ = 0;
    bufferIndex_ = 0;
    return speaker_ && speaker_->begin();
  }

  bool ConsumeSample(int16_t sample[2]) override {
    if (bufferIndex_ + 1 < kBufferSize) {
      buffers_[triIndex_][bufferIndex_++] = sample[0];
      buffers_[triIndex_][bufferIndex_++] = sample[1];
      return true;
    }
    flush();
    return false;
  }

  void flush() override {
    if (!speaker_ || bufferIndex_ == 0) return;
    while (speaker_->isPlaying(channel_) >= 2) {
      delay(1);
    }
    speaker_->playRaw(buffers_[triIndex_], bufferIndex_, hertz, true, 1, channel_);
    triIndex_ = (triIndex_ + 1) % 3;
    bufferIndex_ = 0;
  }

  bool stop() override {
    flush();
    if (speaker_) speaker_->stop(channel_);
    return true;
  }

 private:
  static constexpr size_t kBufferSize = 1536;
  m5::Speaker_Class* speaker_ = nullptr;
  uint8_t channel_ = kSpeakerChannel;
  int16_t buffers_[3][kBufferSize] = {};
  size_t triIndex_ = 0;
  size_t bufferIndex_ = 0;
};

const char* letterWord(char c) {
  switch (c) {
    case 'A': return "ay";
    case 'B': return "bee";
    case 'C': return "see";
    case 'D': return "dee";
    case 'E': return "ee";
    case 'F': return "eff";
    case 'G': return "gee";
    case 'H': return "aitch";
    case 'I': return "eye";
    case 'J': return "jay";
    case 'K': return "kay";
    case 'L': return "ell";
    case 'M': return "em";
    case 'N': return "en";
    case 'O': return "oh";
    case 'P': return "pee";
    case 'Q': return "cue";
    case 'R': return "are";
    case 'S': return "ess";
    case 'T': return "tee";
    case 'U': return "you";
    case 'V': return "vee";
    case 'W': return "double you";
    case 'X': return "ex";
    case 'Y': return "why";
    case 'Z': return "zee";
    default: return "";
  }
}

const char* digitWord(char c) {
  switch (c) {
    case '0': return "zero";
    case '1': return "one";
    case '2': return "two";
    case '3': return "three";
    case '4': return "four";
    case '5': return "five";
    case '6': return "six";
    case '7': return "seven";
    case '8': return "eight";
    case '9': return "nine";
    default: return "";
  }
}

bool appendWord(char* out, size_t outSize, const char* word) {
  if (!out || outSize == 0 || !word || !word[0]) return true;
  size_t len = std::strlen(out);
  const size_t wordLen = std::strlen(word);
  const size_t sep = (len > 0 && out[len - 1] != ' ') ? 1 : 0;
  if (len + sep + wordLen >= outSize) return false;
  if (sep) out[len++] = ' ';
  std::memcpy(out + len, word, wordLen + 1);
  return true;
}

void trimCopy(char* out, size_t outSize, const char* in) {
  if (!out || outSize == 0) return;
  out[0] = '\0';
  if (!in) return;
  while (*in && std::isspace((unsigned char)*in)) ++in;
  size_t end = std::strlen(in);
  while (end > 0 && std::isspace((unsigned char)in[end - 1])) --end;
  size_t n = end < outSize - 1 ? end : outSize - 1;
  for (size_t i = 0; i < n; ++i) {
    out[i] = (char)std::toupper((unsigned char)in[i]);
  }
  out[n] = '\0';
}

bool spokenIdentifier(char* out, size_t outSize,
                      const char* callsign, const char* fallbackHex) {
  if (!out || outSize == 0) return false;
  out[0] = '\0';

  char id[16];
  trimCopy(id, sizeof(id), callsign);
  if (!id[0]) trimCopy(id, sizeof(id), fallbackHex);
  if (!id[0]) return false;

  for (size_t i = 0; id[i]; ++i) {
    const unsigned char ch = (unsigned char)id[i];
    if (std::isalpha(ch)) {
      if (!appendWord(out, outSize, letterWord((char)ch))) break;
    } else if (std::isdigit(ch)) {
      if (!appendWord(out, outSize, digitWord((char)ch))) break;
    } else if (std::isspace(ch)) {
      const size_t len = std::strlen(out);
      if (len > 0 && len < outSize - 1 && out[len - 1] != ' ') {
        out[len] = ' ';
        out[len + 1] = '\0';
      }
    }
  }
  return out[0] != '\0';
}

void speechTask(void*) {
  static AudioOutputM5Speaker out(&M5.Speaker, kSpeakerChannel);
  static ESP8266SAM sam;
  sam.SetVoice(ESP8266SAM::VOICE_SAM);

  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    for (;;) {
      char phrase[kPhraseLen];
      phrase[0] = '\0';

      xSemaphoreTake(g_mutex, portMAX_DELAY);
      if (g_hasPending) {
        std::strncpy(phrase, g_pendingPhrase, sizeof(phrase) - 1);
        phrase[sizeof(phrase) - 1] = '\0';
        g_hasPending = false;
      }
      xSemaphoreGive(g_mutex);

      if (!phrase[0]) break;

      M5.Speaker.setVolume(TRACK_ANNOUNCE_VOLUME);
      sam.Say(&out, phrase);
      out.flush();
    }
  }
}
}  // namespace
#endif

void TrackAnnouncer::begin() {
#if TRACK_ANNOUNCE_ENABLED
  M5.Speaker.begin();
  M5.Speaker.setVolume(TRACK_ANNOUNCE_VOLUME);
  if (!g_mutex) g_mutex = xSemaphoreCreateMutex();
  if (g_mutex && !g_task) {
    xTaskCreate(speechTask, "track_speech", 8192, nullptr, 1, &g_task);
  }
#endif
}

void TrackAnnouncer::announce(const char* callsign, const char* fallbackHex) {
#if TRACK_ANNOUNCE_ENABLED
  char spoken[96];
  if (!spokenIdentifier(spoken, sizeof(spoken), callsign, fallbackHex)) return;

  char phrase[kPhraseLen];
  std::snprintf(phrase, sizeof(phrase), "Now tracking %s", spoken);

  if (!g_mutex || !g_task) return;
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  std::strncpy(g_pendingPhrase, phrase, sizeof(g_pendingPhrase) - 1);
  g_pendingPhrase[sizeof(g_pendingPhrase) - 1] = '\0';
  g_hasPending = true;
  xSemaphoreGive(g_mutex);
  xTaskNotifyGive(g_task);
#else
  (void)callsign;
  (void)fallbackHex;
#endif
}
