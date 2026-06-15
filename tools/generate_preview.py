#!/usr/bin/env python3
"""Render a faithful preview of the StackChan Radar scope to docs/preview.png.

Uses the SAME polar mapping as src/geo.h and the SAME layout/colours as
src/radar.cpp, driven by the real captured adsb.fi sample. This is a visual
approximation of the on-device look (the device uses a 6px font at 320x240).
"""
import json, math, os, random
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FIXTURE = os.path.join(ROOT, "native_test/fixtures/adsb_sample.json")
OUT = os.path.join(ROOT, "docs/preview.png")

HOME_LAT, HOME_LON = 51.47, -0.45
RANGE_NM = 30.0          # preview ring range (fills the scope nicely for this sample)
SWEEP_DEG = 63.0         # frozen sweep position for the still
PERSIST = 150.0
random.seed(7)

BASE_W, BASE_H = 320, 240
SS = 6                                  # supersample for smooth anti-aliasing
OUT_SCALE = 4                           # final image is BASE * OUT_SCALE
W, H = BASE_W * SS, BASE_H * SS
TOPH, BOTH = 14 * SS, 26 * SS
CX = W * 0.5
CY = TOPH + (H - TOPH - BOTH) * 0.5
R = min(W * 0.5 - 4 * SS, (H - TOPH - BOTH) * 0.5 - 2 * SS)

def font(px):
    for path in ("/usr/share/fonts/TTF/DejaVuSansMono-Bold.ttf",
                 "/usr/share/fonts/dejavu/DejaVuSansMono-Bold.ttf",
                 "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf"):
        if os.path.exists(path):
            return ImageFont.truetype(path, px)
    return ImageFont.load_default()

F_SM, F_MD, F_LG = font(8 * SS), font(9 * SS), font(11 * SS)

def green(b, flicker=1.0):
    b = max(0.0, min(1.0, b * flicker))
    return (int(b * 70), int(b * 255), int(b * 40))

AMBER = (255, 110, 40)

def polar(brg, frac):
    a = math.radians(brg)
    r = max(0.0, min(1.0, frac)) * R
    return CX + r * math.sin(a), CY - r * math.cos(a)

def wrap180(d):
    d = math.fmod(d, 360.0)
    if d < 0: d += 360.0
    if d > 180: d -= 360.0
    return d

img = Image.new("RGB", (W, H), (0, 6, 0))
d = ImageDraw.Draw(img)

# ---- range rings + NM labels (NE diagonal) ----
for k in range(1, 5):
    frac = k / 4.0
    rr = R * frac
    col = green(0.65) if k == 4 else green(0.22)
    d.ellipse([CX - rr, CY - rr, CX + rr, CY + rr], outline=col, width=max(1, SS // 2))
    lx, ly = CX + rr * 0.7071 + 2 * SS, CY - rr * 0.7071 - 2 * SS
    d.text((lx, ly), str(int(round(RANGE_NM * frac))), font=F_SM, fill=green(0.40))

# ---- crosshair + 45-degree spokes ----
d.line([CX - R, CY, CX + R, CY], fill=green(0.22), width=max(1, SS // 2))
d.line([CX, CY - R, CX, CY + R], fill=green(0.22), width=max(1, SS // 2))
for a in range(45, 360, 90):
    rad = math.radians(a)
    d.line([CX, CY, CX + R * math.sin(rad), CY - R * math.cos(rad)], fill=green(0.14), width=max(1, SS // 2))

# ---- compass ----
for txt, (x, y) in [("N", (CX, CY - R - 11 * SS)), ("S", (CX, CY + R + 2 * SS)),
                    ("W", (CX - R - 9 * SS, CY - 3 * SS)), ("E", (CX + R + 3 * SS, CY - 3 * SS))]:
    d.text((x - 3 * SS, y), txt, font=F_MD, fill=green(0.7))

# ---- sweep comet (bright leading edge, fading trail) ----
trail, step = 26, 2.4
for k in range(trail, -1, -1):
    a = SWEEP_DEG - k * step
    rad = math.radians(a)
    b = 0.85 * (1.0 - k / (trail + 1))
    d.line([CX, CY, CX + R * math.sin(rad), CY - R * math.cos(rad)], fill=green(b * b), width=max(1, SS // 2))
rad = math.radians(SWEEP_DEG)
d.line([CX, CY, CX + R * math.sin(rad), CY - R * math.cos(rad)], fill=green(1.0), width=SS)
d.ellipse([CX - SS, CY - SS, CX + SS, CY + SS], fill=green(0.65))

# ---- load aircraft ----
ac = json.load(open(FIXTURE))["ac"]
contacts = []
for a in ac:
    if "dir" not in a or "dst" not in a:
        continue
    contacts.append(dict(hex=a["hex"], flight=(a.get("flight") or "").strip(),
                         brg=a["dir"], dst=a["dst"], alt=a.get("alt_baro"),
                         trk=a.get("track", 0), gs=a.get("gs", 0)))
onscope = [c for c in contacts if c["dst"] / RANGE_NM <= 1.0]
target = min(onscope, key=lambda c: c["dst"])  # nearest = tracked

# ---- blips ----
for c in onscope:
    x, y = polar(c["brg"], c["dst"] / RANGE_NM)
    da = abs(wrap180(SWEEP_DEG - c["brg"]))
    glow = max(0.0, min(1.0, 1.0 - da / PERSIST))
    b = 0.40 + 0.60 * glow
    is_t = c is target
    col = AMBER if is_t else green(b)
    if isinstance(c["gs"], (int, float)) and c["gs"] > 5:
        hr = math.radians(c["trk"])
        d.line([x, y, x + 6 * SS * math.sin(hr), y - 6 * SS * math.cos(hr)], fill=green(b * 0.7), width=max(1, SS // 2))
    if glow > 0.6:  # fresh-paint bloom
        d.ellipse([x - 5 * SS, y - 5 * SS, x + 5 * SS, y + 5 * SS], outline=green(b * 0.5), width=max(1, SS // 2))
    rd = 2 * SS
    d.ellipse([x - rd, y - rd, x + rd, y + rd], fill=col)

# ---- nearest-4 labels ----
for c in sorted(onscope, key=lambda c: c["dst"])[:4]:
    x, y = polar(c["brg"], c["dst"] / RANGE_NM)
    ident = c["flight"] or c["hex"]
    if isinstance(c["alt"], (int, float)):
        lbl = f"{ident} F{int(round(c['alt']/100)):03d}"
    elif c["alt"] == "ground":
        lbl = f"{ident} GND"
    else:
        lbl = ident
    d.text((x + 4 * SS, y - 4 * SS), lbl, font=F_SM, fill=green(0.7))

# ---- target reticle + lock line ----
tx, ty = polar(target["brg"], target["dst"] / RANGE_NM)
d.line([CX, CY, tx, ty], fill=(120, 50, 20), width=max(1, SS // 2))
s = 7 * SS
for (ox, oy) in [(-s, -s), (s, -s), (-s, s), (s, s)]:
    d.line([tx + ox, ty + oy, tx + ox - (3 * SS if ox > 0 else -3 * SS), ty + oy], fill=AMBER, width=max(1, SS // 2))
    d.line([tx + ox, ty + oy, tx + ox, ty + oy - (3 * SS if oy > 0 else -3 * SS)], fill=AMBER, width=max(1, SS // 2))

# ---- HUD ----
d.text((3 * SS, 3 * SS), "STACKCHAN RADAR", font=F_MD, fill=green(0.85))
d.text((W - 64 * SS, 3 * SS), f"RNG {int(RANGE_NM)}NM", font=F_MD, fill=green(0.55))
d.line([0, 13 * SS, W, 13 * SS], fill=green(0.3), width=max(1, SS // 2))
d.line([0, H - 26 * SS, W, H - 26 * SS], fill=green(0.3), width=max(1, SS // 2))
tident = target["flight"] or target["hex"]
el = math.degrees(math.atan2((target["alt"] if isinstance(target["alt"], (int, float)) else 0),
                             max(target["dst"], 0.01) * 6076.115))
row1 = f"CT {len(onscope)}  TGT {tident} {target['dst']:.0f}NM BRG{int(round(target['brg'])):03d} EL{int(round(el)):02d}"
d.text((3 * SS, (H - 23 * SS)), row1, font=F_MD, fill=green(0.85))
d.text((3 * SS, (H - 11 * SS)), "DATA: ADSB.FI", font=F_SM, fill=green(0.55))
d.text((W // 2 - 30 * SS, H - 11 * SS), "WIFI -52  3s", font=F_SM, fill=green(0.55))
d.text((W - 44 * SS, H - 11 * SS), "TRK ON", font=F_SM, fill=AMBER)

# ---- downsample for anti-aliasing, then CRT overlay ----
img = img.resize((BASE_W * OUT_SCALE, BASE_H * OUT_SCALE), Image.LANCZOS)
W2, H2 = img.size
top2, bot2 = 14 * OUT_SCALE, 26 * OUT_SCALE
ov = ImageDraw.Draw(img)
# noise speckle inside the scope band
for _ in range(110):
    x = random.randint(0, W2 - 1)
    y = random.randint(top2, H2 - bot2)
    ov.point((x, y), fill=green(0.10 + 0.06 * random.random()))
# gentle CRT scanlines (alpha-dim alternating rows, not harsh black bars)
line = Image.new("RGBA", (W2, 1), (0, 0, 0, 70))
for y in range(top2, H2 - bot2, 3):
    img.paste((0, 0, 0), (0, y, W2, y + 1), line)
# subtle vignette
vig = Image.new("L", (W2, H2), 0)
vd = ImageDraw.Draw(vig)
vd.ellipse([-W2 * 0.25, -H2 * 0.25, W2 * 1.25, H2 * 1.25], fill=255)
vig = vig.point(lambda p: max(150, p))
black = Image.new("RGB", (W2, H2), (0, 0, 0))
img = Image.composite(img, black, vig)

os.makedirs(os.path.dirname(OUT), exist_ok=True)
img.save(OUT)
print(f"wrote {OUT}  ({img.size[0]}x{img.size[1]})  contacts on scope: {len(onscope)}")
