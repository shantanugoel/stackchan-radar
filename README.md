# StackChan Radar 📡

A super-retro, green-phosphor **air-traffic radar** for the
[M5Stack StackChan](https://docs.m5stack.com/en/StackChan) desktop robot
(CoreS3 / ESP32-S3). It pulls live aircraft positions from the
[**adsb.fi**](https://adsb.fi) open-data network and paints every plane near
your home on a CRT-style radar scope — sweep line, phosphor blips, range rings,
the works.

Flip on **head-tracking** and StackChan physically **pans and tilts its face to
point at the nearest plane overhead**, holding the lock until that aircraft
leaves range or a closer one takes over.

![StackChan Radar scope preview](docs/preview.png)

> *Preview rendered by `tools/generate_preview.py` from a real captured adsb.fi
> response (102 aircraft near London), using the same polar math and layout as
> the firmware. On-device it animates: the sweep rotates and blips flare as it
> passes. Regenerate with `python tools/generate_preview.py`.*

> **Data:** aircraft data comes from **adsb.fi** open data. Personal,
> non-commercial use only, rate-limited to 1 request/second. The on-screen HUD
> credits `DATA: ADSB.FI` as required by their terms. Consider
> [feeding adsb.fi](https://adsb.fi) if you find this useful.

---

## Features

- **Retro CRT radar** on the 320×240 LCD: rotating comet-tail sweep, glowing
  blips with phosphor persistence (they flare as the sweep passes), concentric
  range rings + NM labels, N/E/S/W compass, scanlines, vignette flicker and
  faint radar noise.
- **Live ADS-B** from `adsb.fi` `/v3` endpoint, centred on your home position.
- **Per-contact detail**: callsign, flight level, heading vector; the nearest
  few contacts are labelled to avoid clutter.
- **Toggleable head-tracking** (tap the top head touch panel): smooth, rate-limited pan/tilt
  toward the nearest *reachable* aircraft, with **hysteresis** and a configurable
  target dwell time so the head doesn't twitch between close targets.
- **Tracking announcements**: StackChan says `Now tracking <callsign>` whenever
  it locks a new aircraft.
- **Hardware-safe**: the tilt servo is hard-clamped to 5–85°, NaN/∞ servo
  commands are rejected, and tracking boots **OFF**.
- **Robust networking**: streaming JSON parse (never buffers the >100 KB
  response), polite polling with exponential backoff, WiFi auto-reconnect.
- **Host-tested core**: the geometry, target-selection, servo math and the
  ADS-B parser are pure C++ and covered by unit tests that run on your PC.

---

## Hardware

- **M5Stack StackChan** (SKU K151) built around **M5Stack CoreS3**
  (ESP32-S3, 8 MB PSRAM, 320×240 ILI9342C LCD, FT6336U touch, WiFi).
- Official body serial servos: **X = pan/yaw** on the 360-degree feedback servo,
  **Y = tilt/pitch** on the 90-degree feedback servo.
- Top-mounted three-zone touch panel for tracking on/off.

> ⚠️ **Servo safety.** Per M5Stack, the Y (tilt) servo must stay within
> **5–85°** or it can stall and be permanently damaged. This firmware clamps Y
> to that range in the servo driver itself. Never force the head by hand while
> powered.

### Servo backend

The default `SERVO_BACKEND_STACKCHAN=1` is for the official K151/K151-R body. It
uses the M5Stack StackChan BSP, which enables servo power through the body IO
expander and drives the servos over the body UART (`G6/G7`).

Set `SERVO_BACKEND_STACKCHAN=0` only for community bodies wired to plain PWM
hobby servos, then set `SERVO_X_PIN` / `SERVO_Y_PIN` in `include/config.h`.
Wrong backend or pins mean the radar still works but the head will not move.

---

## Setup

### 1. Add WiFi + your home location (kept private)

Your location lives in the **git-ignored** `include/secrets.h` so it is never
committed. Copy the template and edit it:

```bash
cp include/secrets.example.h include/secrets.h
# edit include/secrets.h  (git-ignored — never committed)
```

```c
#define WIFI_SSID         "your-wifi-ssid"
#define WIFI_PASSWORD     "your-wifi-password"
#define HOME_LAT          51.4700   // your latitude  (decimal degrees)
#define HOME_LON          -0.4500   // your longitude (decimal degrees)
#define HOME_ELEV_FT      0.0       // your ground elevation above sea level (feet)
#define HOME_HEADING_DEG  0.0       // compass heading the face looks at when centred
```

**Finding each value:**

- **Lat / lon** — right-click your home in Google Maps; the `lat, lon` is shown
  (copy it). This is the centre of the radar.
- **Elevation** — your *ground* height above sea level in feet. Use
  [freemaptools elevation finder](https://www.freemaptools.com/elevation-finder.htm)
  (it gives metres → multiply by 3.281) or Google Earth. It's only a small
  correction (aircraft are thousands of feet up), so `0` is fine for most people.
  The CoreS3 has **no GPS or barometer**, so this can't be read automatically.
- **Heading** — the compass direction StackChan's face points when the **pan
  servo is home/centred**. Open a phone compass app, point it the way the face looks
  (head centred), and read the bearing (0 = N, 90 = E, 180 = S, 270 = W). Or
  simply aim the face at North and use `0`. This is the key tracking parameter:
  the stock StackChan backend can track targets roughly within ±128° of this
  heading (PWM fallback with a standard 180° servo is ±90°); others are shown on
  the scope but skipped for tracking (HUD shows `TRK ON*` when the best target is
  out of pan reach).

Other non-private tunables (ranges, poll interval, servo pins/limits, tracking
dwell time, announcement volume, sweep speed, CRT effects) are in
`include/config.h`.

### 2. Heading source — manual, auto (IMU), or readout helper

How the firmware knows which way the face points (`HEADING_MODE` in
`include/config.h`):

| Mode | What it does |
| --- | --- |
| `HEADING_MODE_AUTO` *(default)* | Continuously derives the body heading from the **9-axis IMU magnetometer** — no manual value needed. The IMU is in the moving head, so the firmware backs out the live pan offset to estimate the body heading and low-pass filters it (open-loop, so there's no servo↔compass oscillation). |
| `HEADING_MODE_MANUAL` | Uses `HOME_HEADING_DEG` from `secrets.h`. Most predictable; no IMU involved. |
| `HEADING_MODE_READOUT` | Tracks using the manual value **but shows the live IMU heading** on the HUD so you can measure the right number and paste it into `secrets.h`. |

The HUD shows `HDG nnn AUT/MAN/IMU`. **Tap the heading readout (top strip) to
cycle the mode at runtime** — MANUAL → AUTO → READOUT — and the choice is saved
to flash (so `HEADING_MODE` in `config.h` is just the power-on default). In any
IMU mode, **long-press the screen** to run a **figure-8 magnetometer
calibration** (rotate StackChan slowly for a few seconds; the result is saved to
flash and reloaded on boot).

Because the magnetometer's absolute orientation/sign depends on the build and is
disturbed by the servos/speaker, two trims are provided: `HEADING_OFFSET_DEG`
(constant correction) and `HEADING_INVERT`. Use `READOUT` mode to dial them in,
then switch to `AUTO`. If you'd rather not bother, set `HEADING_MODE_MANUAL` and
measure once with a phone compass.

### 3. Build & flash (PlatformIO)

```bash
pio run                 # build
pio run -t upload       # flash over USB-C
pio device monitor      # serial logs @ 115200
```

### 4. Use it

- The scope starts sweeping as soon as WiFi connects and data arrives.
- **Short tap the top head touch panel** toggles head-tracking
  (`TRK OFF` ↔ `TRK ON`). When switched off, the head eases back to front/home.
- When tracking locks a new aircraft, StackChan announces the callsign. The
  default minimum lock time before switching to another reachable target is 30s
  (`TRACK_MIN_DWELL_MS`).
- **Short tap on the heading readout** (top strip) cycles the heading mode
  (MANUAL → AUTO → READOUT), remembered across reboots.
- **Long press** starts IMU magnetometer calibration (in AUTO/READOUT modes).
- The bottom HUD shows contact count, the tracked/nearest target
  (callsign, distance, bearing, elevation), WiFi state, and the data source;
  the top HUD shows the live heading + source.

---

## Host unit tests (no hardware required)

The pure logic — geodesy, pointing/servo math, hysteresis, the aircraft store
and the ADS-B parser — is tested on your PC against a **real captured adsb.fi
response** (`native_test/fixtures/adsb_sample.json`).

```bash
./native_test/run.sh
```

```
[core]    160 passed, 0 failed
[admit]    12 passed, 0 failed
[tracker]  20 passed, 0 failed
[parser]   50 passed, 0 failed
```

---

## How it works

```
adsb.fi /v3 ──HTTPS──▶ adsb_client ──stream──▶ adsb_parser ──▶ AircraftStore
                                                                    │
                                          ┌─────────────────────────┤
                                          ▼                         ▼
                                     radar (LCD)              tracker (pure)
                                                                    │ pan/tilt
                                                                    ▼
                                                         servo_ctl (clamp 5–85°)
```

- **`src/geo.h`** — haversine distance, bearing, elevation, angle wrapping,
  polar→screen mapping. Pure, unit-tested.
- **`src/pointing.h`** — bearing→pan with reachability, elevation→tilt with a
  hard safety clamp, nearest-target selection with hysteresis, rate-limited
  deadbanded stepping. Pure, unit-tested.
- **`src/aircraft.h`** — fixed-capacity store that keeps the *nearest* contacts
  (evicts the farthest when full). Pure, unit-tested.
- **`src/adsb_parser.h`** — defensive, filtered streaming JSON parse
  (handles `alt_baro:"ground"`, missing fields, `dir`/`dst` fallback to
  lat/lon). Pure, unit-tested.
- **`src/tracker.h`** — stateful controller wiring it together. Pure, tested.
- **`src/track_announcer.*`** — non-blocking speech queue for target-change
  announcements through the built-in M5 speaker.
- **`src/heading.h`** — tilt-compensated IMU compass math + body-heading estimate
  (backs out the pan offset) + wrap-safe low-pass. Pure, unit-tested.
- **`src/compass.*`** — M5Unified IMU wrapper: magnetometer heading + figure-8
  calibration saved to NVS (device).
- **`src/adsb_client.*`, `src/servo_ctl.*`, `src/radar.*`, `src/main.cpp`** —
  the device layer (networking, servos, rendering, orchestration).

Key tunables (ranges, poll interval, servo limits, sweep speed, CRT effects)
all live in `include/config.h`.

---

## Credits & licence

- Aircraft data: **[adsb.fi](https://adsb.fi)** open data (personal,
  non-commercial). Please respect their [terms](https://github.com/adsbfi/opendata).
- Built for the wonderful **[StackChan](https://github.com/m5stack/StackChan)**
  community by M5Stack and contributors.

Released under the MIT License — see `LICENSE`.