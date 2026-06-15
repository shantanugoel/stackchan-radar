// config.h — all user-tunable settings in one place. No secrets here
// (WiFi credentials live in the git-ignored secrets.h). Pure #defines so this
// header stays dependency-free; main.cpp turns these into runtime configs.
#pragma once

// ======================= LOCATION =======================
// Your home position (decimal degrees) — the centre of the radar.
#define HOME_LAT           51.4700
#define HOME_LON           -0.4500
#define HOME_ELEV_FT       0.0      // your altitude above sea level (feet)

// Compass heading (deg) the face looks at when the pan servo is centred.
// 0=North, 90=East, 180=South, 270=West. Match how StackChan physically sits.
#define HOME_HEADING_DEG   0.0

// ======================= RANGES =========================
#define RADAR_RANGE_NM     60.0     // outer ring distance drawn on screen
#define API_FETCH_NM       60       // radius requested from adsb.fi (max 250)
#define MAX_TRACK_NM       60.0     // farthest plane the head will track
#define MIN_TRACK_ALT_FT   500.0    // ignore ground clutter / very low contacts
#define MAX_SEEN_SEC       30.0     // ignore positions older than this

// ======================= POLLING ========================
// adsb.fi public limit is 1 request/sec; we stay well within it.
#define POLL_INTERVAL_MS   5000UL
#define HTTP_TIMEOUT_MS    6000
#define AIRCRAFT_TTL_MS    20000UL  // drop a contact not refreshed within this

// ======================= SERVOS =========================
// IMPORTANT: verify these GPIOs for your StackChan body before enabling tracking.
// Official CoreS3 StackChan commonly uses GPIO1 (pan) / GPIO2 (tilt). Other
// community builds use 13/14 or 33/32. Wrong pins just mean no movement.
#define SERVO_X_PIN        1        // pan  (horizontal)
#define SERVO_Y_PIN        2        // tilt (vertical)

#define SERVO_X_CENTER_DEG 90.0     // pan angle pointing straight ahead
#define SERVO_X_MIN_DEG    0.0      // pan mechanical/usable minimum
#define SERVO_X_MAX_DEG    180.0    // pan mechanical/usable maximum
#define SERVO_X_SIGN       1.0      // set -1 if pan turns the wrong way

// Tilt mapping. Y is SAFETY-LIMITED to [5,85] in hardware regardless of these.
#define SERVO_Y_HORIZON_DEG 60.0    // tilt angle when looking at the horizon (elev 0)
#define SERVO_Y_UP_DEG      20.0    // tilt angle when looking up at ELEV_FULL_SCALE
#define ELEV_FULL_SCALE_DEG 45.0    // elevation that maps to fully-up
#define SERVO_Y_MIN_DEG    5.0      // hard safety floor — never command below
#define SERVO_Y_MAX_DEG    85.0     // hard safety ceiling — never command above

#define SERVO_MIN_US       500      // pulse width at 0 deg
#define SERVO_MAX_US       2400     // pulse width at 180 deg

// ======================= MOTION =========================
#define SWITCH_MARGIN_NM   3.0      // hysteresis: rival must be this much closer
#define SERVO_MAX_STEP_DEG 4.0      // per control tick (lower = slower/smoother)
#define SERVO_DEADBAND_DEG 0.7      // ignore sub-degree jitter

// Tracking is OFF at boot for safety. Tap the screen to toggle it.
#define TRACKING_DEFAULT_ON false

// ======================= AESTHETIC ======================
#define SWEEP_DEG_PER_SEC  90.0     // radar sweep speed
#define RADAR_TARGET_FPS   24
#define PHOSPHOR_PERSIST_DEG 150.0  // how long a blip glows after the sweep passes
#define CRT_SCANLINES      1        // 1 = draw scanline overlay
#define CRT_NOISE          1        // 1 = draw faint radar noise speckle
#define LABEL_NEAREST_N    4        // label this many nearest contacts
