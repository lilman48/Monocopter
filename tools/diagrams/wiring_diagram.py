"""Draws docs/images/wiring.png: python tools/diagrams/wiring_diagram.py"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyBboxPatch  # noqa: E402

OUT = Path(__file__).resolve().parents[2] / "docs" / "images" / "wiring.png"

POWER = "#d62728"
GND = "#333333"
FIVE = "#ff7f0e"
SIG = "#1f77b4"
I2C = "#2ca02c"
SPI = "#9467bd"

fig, ax = plt.subplots(figsize=(16, 10.5))
ax.set_xlim(0, 160)
ax.set_ylim(0, 105)
ax.axis("off")


def box(x, y, w, h, title, lines=(), color="#f2f4f7", edge="#444"):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.4,rounding_size=1.5",
                                fc=color, ec=edge, lw=1.6))
    ax.text(x + w / 2, y + h - 2.2, title, ha="center", va="top", fontsize=11, weight="bold")
    for i, t in enumerate(lines):
        ax.text(x + 1.2, y + h - 6.2 - i * 2.6, t, ha="left", va="top", fontsize=8.2,
                family="monospace")


def wire(pts, color, label=None, lw=2.2, at=0.5, dy=0.9):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=color, lw=lw, solid_capstyle="round")
    if label:
        i = max(0, min(len(pts) - 2, int(at * (len(pts) - 1))))
        (x0, y0), (x1, y1) = pts[i], pts[i + 1]
        ax.text((x0 + x1) / 2, (y0 + y1) / 2 + dy, label, color=color, fontsize=8.2,
                ha="center", va="bottom", weight="bold",
                bbox=dict(fc="white", ec="none", pad=0.2))


# Regions
ax.add_patch(FancyBboxPatch((2, 50), 156, 52, boxstyle="round,pad=0.3", fc="#fbfbfd", ec="#b8c0cc",
                            lw=1, ls="--"))
ax.text(4, 100, "POD (above the duct)", fontsize=10, color="#667", weight="bold")
ax.add_patch(FancyBboxPatch((2, 2), 156, 44, boxstyle="round,pad=0.3", fc="#fbfbfd", ec="#b8c0cc",
                            lw=1, ls="--"))
ax.text(4, 44, "DUCT AND LEGS (wires run down the pylons)", fontsize=10, color="#667",
        weight="bold")

box(6, 72, 26, 22, "4S LiPo 1500 mAh", ["14.8 V nominal", "16.8 V full", "XT60"],
    color="#e8eefc")
box(40, 78, 30, 16, "UBEC 5 V / 5 A", ["in: battery", "out: 5 V servo + logic"], color="#fff3e6")
box(84, 55, 44, 40, "Teensy 4.1", [
    "VIN   <- 5 V via Schottky diode, -> receiver",
    "0/1   Serial1 <-> receiver (CRSF)",
    "2-5   PWM -> servos 1-4 (200 Hz)",
    "10-13 SPI   -> PMW3901 (CS 10)",
    "15    -> BNO085 RST",
    "16/17 Wire1 -> VL53L1X",
    "18/19 Wire  -> BNO085",
    "22/23 DShot600 -> ESC M1/M2",
    "41    A17 <- battery divider",
    "33    -> buzzer (optional)",
    "SD    built-in: flight logs",
], color="#e9f6ec")
box(136, 80, 20, 14, "ELRS receiver", ["CRSF 420k", "5 V from VIN"], color="#f3eefc")
box(136, 58, 20, 16, "BNO085 IMU", ["I2C 0x4A", "under core", "plate, on axis"],
    color="#f3eefc")
box(40, 56, 30, 14, "Voltage divider", ["10 k over 1.5 k", "16.8 V -> 2.19 V"])

box(6, 8, 34, 26, "4-in-1 ESC 35 A", ["20x20, in the hub", "M1 -> upper motor (CW)",
                                       "M2 -> lower motor (CCW)", "M3, M4 unused"],
    color="#e8eefc")
box(48, 8, 22, 22, "Motors", ["2207 2400-2600 KV", "upper: CW prop", "lower: CCW prop,",
                               "mounted flipped"])
box(78, 8, 34, 22, "Servos 1-4", ["EMAX ES08MD II", "vane i at (i-1)*90 deg", "5 V from UBEC",
                                   "signal: pins 2,3,4,5"], color="#fff3e6")
box(120, 8, 36, 26, "Leg-1 sensor pod", ["VL53L1X range (Wire1)", "PMW3901 flow (SPI)",
                                          "both look straight down", "3.3 V from Teensy"],
    color="#f3eefc")

# Power
wire([(32, 86), (40, 86)], POWER, "BAT+")
wire([(19, 72), (19, 50), (23, 50), (23, 34)], POWER, "BAT+ / BAT- (pylons 1 & 3)", at=0.0)
wire([(32, 76), (36, 76), (36, 63), (40, 63)], POWER, "BAT+", at=0.6)
wire([(40, 19), (48, 19)], POWER, "3 ph x2", lw=1.8)
wire([(70, 86), (78, 86), (78, 88), (84, 88)], FIVE, "5 V", at=0.0)
wire([(70, 81), (76, 81), (76, 40), (95, 40), (95, 30)], FIVE, "5 V servo bus (pylons 2 & 4)", at=0.7)
wire([(106, 95), (106, 98), (146, 98), (146, 94)], FIVE, "VIN (after the diode, also on USB)", at=0.5)
# Signals
wire([(70, 63), (84, 63)], SIG, "A17", dy=-3)
wire([(128, 89), (136, 89)], SIG, "UART", dy=0.5)
wire([(128, 66), (136, 66)], I2C, "I2C", dy=0.5)
wire([(100, 55), (100, 30)], SIG, "PWM x4", at=0.5)
wire([(90, 55), (90, 46), (30, 46), (30, 34)], SIG, "DShot x2", at=0.5)
wire([(120, 55), (120, 48), (138, 48), (138, 34)], SPI, "SPI + I2C (Wire1)", at=0.5)

ax.text(80, 0.6, "All grounds common. Teensy VIN fed through a Schottky diode so USB and battery "
        "can be connected together. Props OFF for every bench test.",
        ha="center", fontsize=9, style="italic", color="#444")
ax.set_title("Monocopter wiring", fontsize=15, weight="bold")
OUT.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(OUT, dpi=110, bbox_inches="tight")
print(f"wrote {OUT}")
