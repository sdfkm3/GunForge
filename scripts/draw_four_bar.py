"""Render the 0.1.5 trigger -> sear four-bar geometry and known stuck pose.

Run from the repository root:
    python scripts/draw_four_bar.py
Outputs docs/four-bar-link.png.
"""

from __future__ import annotations

import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs" / "four-bar-link.png"

# Current 0.1.5 link-mode parameters (RealtimeFireMechanism.hpp).
T = (-0.85, 0.66)
S = (-1.85, 0.70)
TRIGGER_REST = -1.02
TRIGGER_PULLED = -1.42
TRIGGER_LENGTH = 0.40
TRIGGER_RADIUS = 0.30
SEAR_REST = 0.868
SEAR_PULLED = -0.20
SEAR_LENGTH = 0.70
SEAR_RADIUS = -0.194
HAMMER_PIVOT = (-1.35, 1.00)
HAMMER_COCKED = 2.08

# Measured early-release stuck state:
# GunForgeRealtimeLab.exe --sear-link --early-release-steps 2 --trace-link
STUCK_TRIGGER = -1.2420
STUCK_SEAR = 0.4762

W, H = 2200, 1510
BG = "#0f1319"
PANEL = "#171c24"
GRID = "#222a35"
TEXT = "#e6edf3"
MUTED = "#94a3b8"
BLUE = "#4aa3df"
YELLOW = "#f2c14e"
ORANGE = "#e38b3c"
MAGENTA = "#e36bd8"
GREEN = "#5df2a1"
RED = "#ff5a5f"
GREY = "#77838f"


def font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    path = r"C:\Windows\Fonts\msyhbd.ttc" if bold else r"C:\Windows\Fonts\msyh.ttc"
    return ImageFont.truetype(path, size)


def polar(origin: tuple[float, float], radius: float, angle: float) -> tuple[float, float]:
    return (origin[0] + radius * math.cos(angle), origin[1] + radius * math.sin(angle))


def distance(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


TRIGGER_REST_TIP = polar(T, TRIGGER_LENGTH, TRIGGER_REST)
TRIGGER_PULLED_TIP = polar(T, TRIGGER_LENGTH, TRIGGER_PULLED)
SEAR_REST_TIP = polar(S, SEAR_LENGTH, SEAR_REST)
SEAR_PULLED_TIP = polar(S, SEAR_LENGTH, SEAR_PULLED)
A_REST = polar(T, TRIGGER_RADIUS, TRIGGER_REST)
A_PULLED = polar(T, TRIGGER_RADIUS, TRIGGER_PULLED)
B_REST = polar(S, SEAR_RADIUS, SEAR_REST)
B_PULLED = polar(S, SEAR_RADIUS, SEAR_PULLED)
LINK = distance(A_REST, B_REST)
assert abs(distance(A_PULLED, B_PULLED) - LINK) < 0.002
A_STUCK = polar(T, TRIGGER_RADIUS, STUCK_TRIGGER)
B_STUCK = polar(S, SEAR_RADIUS, STUCK_SEAR)
assert abs(distance(A_STUCK, B_STUCK) - LINK) < 0.01

# Plot mapping: world x in [-2.15, -0.55], y in [0.2, 1.42].
PLOT_LEFT, PLOT_TOP = 74.0, 142.0
SCALE = 525.0
PLOT_RIGHT, PLOT_BOTTOM = 1062, 852


def P(point: tuple[float, float]) -> tuple[float, float]:
    return (
        PLOT_LEFT + (point[0] + 2.15) * SCALE,
        PLOT_TOP + (1.42 - point[1]) * SCALE,
    )


img = Image.new("RGB", (W, H), BG)
draw = ImageDraw.Draw(img)


def text(x: float, y: float, value: str, size: int = 22, fill: str = TEXT,
         bold: bool = False, anchor: str = "la") -> None:
    draw.text((x, y), value, font=font(size, bold), fill=fill, anchor=anchor)


def panel(box: tuple[int, int, int, int], fill: str = PANEL, outline: str = "#2a3441") -> None:
    draw.rounded_rectangle(box, radius=18, fill=fill, outline=outline, width=2)


def thick_line(layer: ImageDraw.ImageDraw, p1, p2, fill, width: int) -> None:
    layer.line([P(p1), P(p2)], fill=fill, width=width)
    r = width / 2
    for p in (P(p1), P(p2)):
        layer.ellipse([p[0] - r, p[1] - r, p[0] + r, p[1] + r], fill=fill)


def dashed(draw_obj: ImageDraw.ImageDraw, p1, p2, fill: str, width: int = 5,
           dash: int = 18, gap: int = 11) -> None:
    x1, y1 = p1
    x2, y2 = p2
    length = math.hypot(x2 - x1, y2 - y1)
    if length <= 0:
        return
    ux, uy = (x2 - x1) / length, (y2 - y1) / length
    cursor = 0.0
    while cursor < length:
        end = min(length, cursor + dash)
        draw_obj.line(
            [(x1 + ux * cursor, y1 + uy * cursor), (x1 + ux * end, y1 + uy * end)],
            fill=fill, width=width,
        )
        cursor += dash + gap


def marker(point: tuple[float, float], color: str, radius: int = 9,
           filled: bool = True, ring: bool = False, width: int = 4) -> None:
    x, y = P(point)
    if filled:
        draw.ellipse([x - radius, y - radius, x + radius, y + radius], fill=color)
    else:
        draw.ellipse([x - radius, y - radius, x + radius, y + radius],
                     outline=color, width=width)
    if ring:
        draw.ellipse([x - radius - 5, y - radius - 5, x + radius + 5, y + radius + 5],
                     outline=color, width=2)


def diamond(point: tuple[float, float], color: str, radius: int = 12) -> None:
    x, y = P(point)
    draw.polygon([(x, y - radius), (x + radius, y), (x, y + radius), (x - radius, y)],
                 fill="#10151c", outline=color)
    draw.line([(x, y - radius), (x + radius, y), (x, y + radius), (x - radius, y), (x, y - radius)],
              fill=color, width=4)


def label(x: int, y: int, lines: list[str], color: str = TEXT, size: int = 20,
          bg: str = "#131922", border: str = "#354354", bold_first: bool = True) -> tuple[int, int, int, int]:
    f = font(size, False)
    fb = font(size, True)
    spacing = 6
    # measure mixed first-bold line manually
    widths = []
    heights = []
    for i, line in enumerate(lines):
        ff = fb if (i == 0 and bold_first) else f
        box = draw.textbbox((0, 0), line, font=ff)
        widths.append(box[2] - box[0])
        heights.append(box[3] - box[1])
    tw = max(widths) if widths else 0
    th = sum(heights) + spacing * (len(lines) - 1) if lines else 0
    pad_x, pad_y = 12, 9
    box = (x, y, x + tw + pad_x * 2, y + th + pad_y * 2)
    draw.rounded_rectangle(box, radius=10, fill=bg, outline=border, width=2)
    cy = y + pad_y
    for i, line in enumerate(lines):
        ff = fb if (i == 0 and bold_first) else f
        draw.text((x + pad_x, cy), line, font=ff, fill=(color if i == 0 and bold_first else TEXT))
        cy += heights[i] + spacing
    return box


# Titles and panels.
text(44, 20, "GunForge 四连杆：扳机 → 阻铁（实验模式 0.1.5）", 38, TEXT, True)
text(46, 72, "T/S = 固定枢轴   A/B = 连杆铰点   L = 刚性距离约束   θ = 绕 +Z 的绝对角度（弧度）",
     21, MUTED)
panel((40, 106, 1150, 872))
panel((1170, 106, 2160, 872))
panel((40, 890, 650, 1470))
panel((670, 890, 1380, 1470))
panel((1400, 890, 2160, 1470))

# Grid.
for i in range(17):
    x = -2.15 + i * 0.10
    draw.line([P((x, 0.2)), P((x, 1.42))], fill=GRID, width=1)
for i in range(13):
    y = 0.2 + i * 0.10
    draw.line([P((-2.15, y)), P((-0.55, y))], fill=GRID, width=1)
for x_tick in (-2.0, -1.5, -1.0, -0.6):
    px, _ = P((x_tick, 0.2))
    text(px, 824, f"{x_tick:.1f}", 17, MUTED, anchor="ma")
for y_tick in (0.4, 0.7, 1.0, 1.3):
    _, py = P((-2.15, y_tick))
    text(67, py, f"{y_tick:.1f}", 17, MUTED, anchor="ra")
text(82, 868, "世界 X（右） / Y（上），单位与 Jolt 场景相同", 17, MUTED, anchor="la")

# Ghost layers: thick bars, link rods, hammer reference.
ghost = Image.new("RGBA", (W, H), (0, 0, 0, 0))
gd = ImageDraw.Draw(ghost)

# Hammer at Cocked (reference).
hammer_tip = polar(HAMMER_PIVOT, 0.50, HAMMER_COCKED)
thick_line(gd, HAMMER_PIVOT, hammer_tip, (119, 131, 143, 100), 24)

# Trigger: rest (solid) / pulled target (ghost).
thick_line(gd, T, TRIGGER_REST_TIP, (74, 163, 223, 235), 42)
thick_line(gd, T, TRIGGER_PULLED_TIP, (242, 193, 78, 135), 42)

# Sear: rest (solid) / pulled target (ghost).
thick_line(gd, S, SEAR_REST_TIP, (227, 139, 60, 235), 36)
thick_line(gd, S, SEAR_PULLED_TIP, (227, 107, 216, 135), 36)

# Link rods.
gd.line([P(A_REST), P(B_REST)], fill=GREEN, width=7)
for p in (A_REST, B_REST):
    x, y = P(p)
    gd.ellipse([x - 6, y - 6, x + 6, y + 6], fill=GREEN)
dashed(gd, P(A_PULLED), P(B_PULLED), MAGENTA, width=5)
dashed(gd, P(A_STUCK), P(B_STUCK), RED, width=5, dash=10, gap=7)

img = Image.alpha_composite(img.convert("RGBA"), ghost).convert("RGB")
draw = ImageDraw.Draw(img)

# Pivots and pins.
diamond(T, BLUE, 15)
diamond(S, ORANGE, 15)
diamond(HAMMER_PIVOT, GREY, 10)

for point, color, filled, ring in (
    (A_REST, YELLOW, True, True),
    (A_PULLED, YELLOW, False, False),
    (B_REST, GREEN, True, True),
    (B_PULLED, MAGENTA, False, False),
):
    marker(point, color, radius=10 if filled else 8, filled=filled, ring=ring)
marker(A_STUCK, RED, radius=8, filled=False, width=4)
marker(B_STUCK, RED, radius=8, filled=False, width=4)

# Labels and leader lines.
label(800, 245, ["T 扳机枢轴", "(-0.850, 0.660)"], BLUE, 20)
draw.line([P(T), (800, 315)], fill=BLUE, width=2)

label(64, 382, ["S 阻铁枢轴  (-1.850, 0.700)"], ORANGE, 20)
draw.line([P(S), (233, 433)], fill=ORANGE, width=2)

label(890, 606, ["A 扳机销  r=+0.300", "实心 rest / 空心 pulled"], YELLOW, 18)
draw.line([P(A_REST), (890, 630)], fill=YELLOW, width=2)

label(64, 678, ["B 阻铁销  r=-0.194", "实心 rest / 空心 pulled"], GREEN, 18)
draw.line([P(B_REST), (233, 678)], fill=GREEN, width=2)

label(390, 740, ["L = 1.2909  固定长度"], GREEN, 20)
draw.line([P(((A_REST[0] + B_REST[0]) / 2, (A_REST[1] + B_REST[1]) / 2)), (475, 740)],
          fill=GREEN, width=2)

label(430, 124, ["击锤 Cocked（灰色参考）"], GREY, 18)
draw.line([P(hammer_tip), (500, 150)], fill=GREY, width=2)

label(58, 164, ["红虚线：提前松扳机卡住", "θt=-1.242  θs=+0.476"], RED, 18)
draw.line([P(B_STUCK), (330, 225)], fill=RED, width=2)

# Right parameter panel.
text(1204, 126, "参数（0.1.5 当前值）", 29, TEXT, True)
params = [
    ("T  扳机枢轴", "(-0.850, 0.660)"),
    ("    θt", "rest -1.020  →  pulled target -1.420 rad"),
    ("    杆长 / 质量", "0.40 / 0.15 kg；铰链限位 [-1.480, -0.960]"),
    ("S  阻铁枢轴", "(-1.850, 0.700)"),
    ("    θs", "rest +0.868  →  pulled target -0.200 rad"),
    ("    杆长 / 质量", "0.70 / 1.00 kg；铰链限位 [-0.260, +0.928]"),
    ("A  扳机连杆销", "半径 +0.300 沿扳机杆 +X"),
    ("    rest → pulled", "(-0.693, 0.404) → (-0.805, 0.363)"),
    ("B  阻铁连杆销", "半径 -0.194 沿阻铁杆 +X（反向曲柄尾）"),
    ("    rest → pulled", "(-1.975, 0.552) → (-2.040, 0.739)"),
    ("固定连杆 L", f"|A-B| = {LINK:.4f}；由 rest 姿态计算，pulled 相等"),
    ("约束", "DistanceConstraint: minDistance=maxDistance=L"),
]
y = 178
for key, value in params:
    text(1204, y, key, 21, TEXT, True)
    text(1535, y, value, 20, "#cbd5e1")
    y += 42 if not key.startswith("    ") else 37

draw.rounded_rectangle((1204, 738, 2135, 850), radius=14, fill="#111821", outline="#324151", width=2)
text(1224, 752, "固定长度方程", 19, MUTED, True)
text(1224, 785, "| T + a·u(θt) − S − b·u(θs) |  =  L", 28, TEXT, True)
text(1224, 823, "a = +0.300,  b = -0.194,  u(θ) = (cos θ, sin θ),  L = 1.2909", 19, MUTED)

# Bottom legend panel.
text(68, 914, "图例", 28, TEXT, True)
legend = [
    (BLUE, "扳机 rest  θt = -1.020（实心粗杆）"),
    (YELLOW, "扳机 pulled target  θt = -1.420（半透明粗杆）"),
    (ORANGE, "阻铁 rest  θs = +0.868（实心粗杆）"),
    (MAGENTA, "阻铁 pulled target  θs = -0.200（半透明粗杆）"),
    (GREEN, "连杆 rest（实线，正常装配支路）"),
    (MAGENTA, "连杆 pulled target（虚线）"),
    (RED, "提前松扳机卡住姿态（点状红虚线）"),
    (GREY, "击锤 Cocked 2.08 参考杆"),
]
ly = 968
for color, value in legend:
    draw.line([(74, ly + 12), (130, ly + 12)], fill=color, width=7)
    text(148, ly, value, 21, TEXT)
    ly += 39
text(68, 1430, "角度 rad；世界坐标同 Jolt 场景；scripts/draw_four_bar.py", 17, MUTED)

# Bottom middle: current link mode behavior.
text(700, 914, "0.1.5 link mode 当前行为", 27, TEXT, True)
lines = [
    ("--sear-link：仅 CLI 实验；主程序/--contact 仍用稳定模式。", TEXT),
    ("Cocking：扳机舵机经连杆拉离 → 锤到 Cocked", TEXT),
    ("→ 松开回位 → 阻铁真实接触 → HammerCocked。", TEXT),
    ("Pulling/Held：阻铁舵机 OFF；指尖力矩 → 扳机", TEXT),
    ("→ 刚性连杆 → 阻铁。", TEXT),
    ("TriggerBreak：击锤—阻铁 OnContactRemoved。", TEXT),
    ("待机 Cocked / 回程：阻铁舵机保持/回位辅助。", TEXT),
    ("正常射击 + 空等 0.5 s：PASS。", GREEN),
    ("", TEXT),
    ("拉动阶段 sear 角由四连杆约束决定，不是代码指定。", YELLOW),
]
ly = 968
for value, color in lines:
    text(700, ly, value, 19, color)
    ly += 34

# Bottom right: known stuck branch.
text(1430, 914, "已知卡点：提前松扳机", 27, RED, True)
lines = [
    ("复现（Debug）：", TEXT),
    ("GunForgeRealtimeLab.exe --sear-link", YELLOW),
    ("    --early-release-steps 2 --trace-link", YELLOW),
    ("", TEXT),
    ("结果：hammer=Cocked 2.1000", TEXT),
    ("      trigger=Returning -1.2420，sear=0.4762", TEXT),
    ("      hammer/sear contacts added=1，removed=0", TEXT),
    ("      无 TriggerBreak / HammerStruck；4 s 后仍 Returning", TEXT),
    ("", TEXT),
    ("期望：松开后 trigger/sear 回 rest 支路，hammer 保持 Cocked。", GREEN),
    ("轨迹：docs/traces/link-early-release-stuck.txt", MUTED),
    ("      docs/traces/link-success.txt", MUTED),
]
ly = 968
for value, color in lines:
    if value.strip().startswith("GunForgeRealtimeLab.exe") or value.startswith("    --early"):
        text(1430, ly, value, 18, color)
        ly += 31
    else:
        text(1430, ly, value, 19, color)
        ly += 33 if value else 18

OUT.parent.mkdir(parents=True, exist_ok=True)
img.save(OUT)
print(OUT)
