// track_announcer.h — small speech bridge for "Now tracking ..." announcements.
#pragma once

class TrackAnnouncer {
 public:
  void begin();
  void announce(const char* callsign, const char* fallbackHex);
};
