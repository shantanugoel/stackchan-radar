// secrets.example.h — copy this file to "secrets.h" and fill in your details.
//   cp include/secrets.example.h include/secrets.h
// secrets.h is git-ignored so your WiFi credentials AND home location are never
// committed (keeping your location private).
#pragma once

// ---- WiFi ----
#define WIFI_SSID     "your-wifi-ssid"
#define WIFI_PASSWORD "your-wifi-password"

// ---- Home location (kept private; never committed) ----
// Latitude / longitude in decimal degrees — the centre of the radar.
//   Find them: right-click your home in Google Maps -> the lat,lon is shown.
#define HOME_LAT          51.4700
#define HOME_LON          -0.4500

// Your GROUND elevation above sea level, in feet (a small correction; 0 is fine
// for most people since aircraft are thousands of feet up).
//   Find it: https://www.freemaptools.com/elevation-finder.htm (metres x 3.281),
//   or Google Earth. The CoreS3 has no GPS/barometer, so this can't be auto-read.
#define HOME_ELEV_FT      0.0

// Compass heading (deg) the face looks at when the PAN servo is centred.
// 0=North, 90=East, 180=South, 270=West.
//   Find it: open a phone compass app, point it the way StackChan's face looks
//   (with the head centred) and read the bearing. Or just aim the face North = 0.
#define HOME_HEADING_DEG  0.0
