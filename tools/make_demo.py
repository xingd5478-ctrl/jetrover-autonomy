# -*- coding: utf-8 -*-
"""Create a 30-second data-replay GIF for nav_eval_run11.

Requires Pillow, numpy, pandas. The GIF is a replay of real navigation logs,
not a screen recording of the robot.
"""
from pathlib import Path
import math
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFont, ImageFilter

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
MAP = ROOT / "maps" / "room_20261226.pgm"
TRAJ = ROOT / "data" / "nav_eval_run11_traj.csv"
CSV = ROOT / "data" / "nav_eval_run11.csv"
OUT = ROOT / "assets" / "nav_demo.gif"
POSTER = ROOT / "assets" / "nav_route.png"

FONT = "C:/Windows/Fonts/segoeui.ttf"
FONT_B = "C:/Windows/Fonts/segoeuib.ttf"
FONT_MONO = "C:/Windows/Fonts/consola.ttf"


def f(size, bold=False, mono=False):
    p = FONT_MONO if mono else (FONT_B if bold else FONT)
    return ImageFont.truetype(p, size)


W, H = 1000, 630
BG = (6, 16, 30)
PANEL = (9, 25, 44)
INK = (226, 242, 255)
MUTED = (133, 170, 199)
CYAN = (34, 211, 238)
AMBER = (245, 158, 11)
GREEN = (74, 222, 128)
RED = (248, 113, 113)
GRID = (18, 42, 65)

# ---------- map crop ----------
src = Image.open(MAP).convert("L")
# crop world approx x[-1,5], y[-2,2.5]
crop = src.crop((280, 220, 520, 400))
arr = np.array(crop)
map_rgb = np.zeros((*arr.shape, 3), dtype=np.uint8)
free = arr > 240
unknown = (arr > 100) & (arr <= 240)
occ = arr <= 100
map_rgb[free] = (10, 30, 50)
map_rgb[unknown] = (6, 17, 29)
map_rgb[occ] = (150, 205, 235)
map_img = Image.fromarray(map_rgb).resize((600, 450), Image.Resampling.LANCZOS)

# world -> panel coordinates
MX, MY, MW, MH = 35, 105, 600, 450
# crop x: [-1, 5], y: [2.5, -2.0]
def w2p(x, y):
    px = (x + 1.0) / 6.0 * MW
    py = (2.5 - y) / 4.5 * MH
    return MX + px, MY + py


def draw_map_base():
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    img.paste(map_img, (MX, MY))
    d.rectangle([MX, MY, MX + MW, MY + MH], outline=(30, 64, 94), width=2)
    # grid every 1 m
    for x in range(-1, 6):
        p0 = w2p(x, -2.0)
        p1 = w2p(x, 2.5)
        d.line([p0, p1], fill=GRID, width=1)
    for y in range(-2, 3):
        p0 = w2p(-1, y)
        p1 = w2p(5, y)
        d.line([p0, p1], fill=GRID, width=1)
    # title
    d.text((38, 28), "JETROVER AUTONOMY", font=f(38, True), fill=INK)
    d.text((40, 70), "ROS1 Melodic  ·  Jetson Nano  ·  G4 2D LiDAR  ·  AMCL + move_base / DWA",
           font=f(16), fill=MUTED)
    # footer
    d.text((40, 588), "30-second replay of nav_eval_run11 (real navigation logs, not a screen recording)",
           font=f(14), fill=MUTED)
    d.text((40, 607), "AMCL pose is the evaluation reference; no independent motion-capture ground truth.",
           font=f(12), fill=(91, 123, 150))
    return img


# ---------- data ----------
df = pd.read_csv(TRAJ)
df = df.sort_values("t")
amcl = df[df.src == "amcl"].reset_index(drop=True)
odom = df[df.src == "odom"].reset_index(drop=True)
if len(amcl) and len(odom):
    dx = amcl.iloc[0].x - odom.iloc[0].x
    dy = amcl.iloc[0].y - odom.iloc[0].y
    odom["x"] += dx
    odom["y"] += dy

goals = [(1.5, 0.30), (2.6, 0.35), (1.5, 0.30), (0.8, 0.25)]
# target yaw 0, but labels only
summary = pd.read_json(ROOT / "data" / "nav_eval_summary.json", typ="series")
# use run11 rows for current goal timing
r11 = pd.read_csv(CSV)
start_t = float(df.t.min())
end_t = float(df.t.max())
cum = np.cumsum(r11.elapsed_s.values)
# goals cumulative time approximate
cum = np.concatenate(([0.0], cum))


def at_time(g, t):
    rows = g[g.t <= t]
    if len(rows) == 0:
        rows = g.iloc[:1]
    return float(rows.iloc[-1].x), float(rows.iloc[-1].y)


def path(g, t):
    rows = g[g.t <= t]
    return [(float(x), float(y)) for x, y in zip(rows.x, rows.y)]


def draw_map_overlay(base, t, final=False):
    img = base.copy()
    d = ImageDraw.Draw(img)
    # goals and start
    for i, (gx, gy) in enumerate(goals, 1):
        px, py = w2p(gx, gy)
        active = (i <= 4 and t >= (cum[i-1] if i-1 < len(cum) else 999) and t < (cum[i] if i < len(cum) else 999))
        color = AMBER if active else (96, 130, 156)
        d.ellipse([px-11, py-11, px+11, py+11], outline=color, width=3, fill=(10, 30, 50))
        d.text((px+14, py-20), f"G{i}", font=f(16, True), fill=color)
    sx, sy = w2p(0.8, 0.25)
    d.ellipse([sx-8, sy-8, sx+8, sy+8], fill=GREEN)
    d.text((sx+12, sy+8), "START", font=f(12, True), fill=GREEN)

    # paths
    o_pts = [w2p(x, y) for x, y in path(odom, t)]
    a_pts = [w2p(x, y) for x, y in path(amcl, t)]
    if len(o_pts) > 1:
        d.line(o_pts, fill=(120, 80, 24), width=5)
        d.line(o_pts, fill=AMBER, width=2)
    if len(a_pts) > 1:
        d.line(a_pts, fill=(11, 85, 100), width=7)
        d.line(a_pts, fill=CYAN, width=3)
    # current robot
    ax, ay = at_time(amcl, t)
    ox, oy = at_time(odom, t)
    x, y = w2p(ax, ay)
    d.ellipse([x-13, y-13, x+13, y+13], fill=(10, 30, 50), outline=CYAN, width=3)
    d.ellipse([x-5, y-5, x+5, y+5], fill=CYAN)
    # current state
    cur_goal = 1
    for i in range(1, 5):
        if t >= cum[i-1]:
            cur_goal = i
    # stats panel
    sx0 = 665
    cards = [
        ("TARGETS", "38 / 40", "95.0%", GREEN),
        ("FULL MISSIONS", "8 / 10", "80.0%", AMBER),
        ("ENDPOINT ERROR", "0.150 m", "mean, 10 runs", CYAN),
        ("ODOM DRIFT", "0.58 m", "4.6 m loop", RED),
    ]
    d.text((sx0, 108), "10 × 4 WAYPOINT RUNS", font=f(15, True), fill=MUTED)
    for i, (label, val, sub, col) in enumerate(cards):
        y0 = 140 + i * 76
        d.rounded_rectangle([sx0, y0, 960, y0 + 62], radius=10, fill=PANEL, outline=(24, 54, 82))
        d.text((sx0 + 14, y0 + 8), label, font=f(11, True), fill=MUTED)
        d.text((sx0 + 14, y0 + 25), val, font=f(24, True), fill=col)
        d.text((sx0 + 145, y0 + 35), sub, font=f(11), fill=MUTED)
    # dynamic
    d.rounded_rectangle([sx0, 455, 960, 565], radius=10, fill=PANEL, outline=(24, 54, 82))
    d.text((sx0 + 14, 466), "LIVE REPLAY", font=f(11, True), fill=MUTED)
    d.text((sx0 + 14, 485), f"Goal {cur_goal}/4   ·   {max(0, t):05.1f} s", font=f(22, True), fill=INK)
    status = "MISSION COMPLETE" if final else ("AMCL corrected / odom drifting" if t > 10 else "tracking...")
    d.text((sx0 + 14, 520), status, font=f(14, True), fill=GREEN if final else CYAN)
    d.text((sx0 + 14, 543), "trajectory: AMCL (cyan) + odom (amber, start-aligned)", font=f(11), fill=MUTED)
    # legend
    d.text((40, 560), "AMCL", font=f(12, True), fill=CYAN)
    d.line([90, 570, 125, 570], fill=CYAN, width=3)
    d.text((145, 560), "odom (start-aligned)", font=f(12, True), fill=AMBER)
    d.line([260, 570, 295, 570], fill=AMBER, width=3)
    return img


base = draw_map_base()
# static poster final
poster = draw_map_overlay(base, end_t, final=True)
poster.save(POSTER)

# 30s GIF: 60 frames, 500 ms each
frames = []
for i in range(60):
    # hold the last 2 frames at final
    p = min(1.0, i / 58.0)
    t = start_t + (end_t - start_t) * p
    frames.append(draw_map_overlay(base, t, final=(i >= 57)))
frames[0].save(
    OUT, save_all=True, append_images=frames[1:], duration=500, loop=0,
    optimize=True, disposal=2, palette=Image.Palette.ADAPTIVE,
)
print("wrote", OUT, OUT.stat().st_size)
print("wrote", POSTER, POSTER.stat().st_size)
