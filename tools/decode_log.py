"""Decode and plot a flight log from the Teensy's microSD card.

    python tools/decode_log.py LOG00001.BIN              # summary + plot PNG
    python tools/decode_log.py LOG00001.BIN --csv out.csv

The record layout mirrors firmware/lib/core/src/log_format.h (version 1).
Records with a bad CRC (e.g. the last one, cut off when the battery was
unplugged) are skipped and counted.
"""

from __future__ import annotations

import argparse
import struct
from pathlib import Path

import numpy as np

MAGIC = 0x4D43
VERSION = 1
# magic, version, state, mode, stop_reason, rc_lq, flags, t_us,
# x[13], u[5], sp[4], range, vbat, throttle, sticks[4], loop_us, crc
FMT = "<HBBBBBBI" + "13f5f4f" + "fff" + "4f" + "HH"
SIZE = struct.calcsize(FMT)
assert SIZE == 132, SIZE

STATE_NAMES = ["x", "y", "z", "vx", "vy", "vz", "roll", "pitch", "yaw", "p", "q", "r", "omega"]
FLIGHT_STATES = ["DISARMED", "ARMED", "FAILSAFE_LAND", "KILLED"]
MODES = ["ATTITUDE", "ALT_HOLD", "POS_HOLD"]


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def decode(raw: bytes) -> tuple[dict[str, np.ndarray], int]:
    """Returns (columns, number of skipped records). Re-synchronises on the
    magic number, so a corrupted record costs only itself."""
    rows, skipped, i = [], 0, 0
    magic = struct.pack("<H", MAGIC)
    while i + SIZE <= len(raw):
        if raw[i:i + 2] != magic:
            j = raw.find(magic, i + 1)
            if j < 0:
                break
            skipped += 1
            i = j
            continue
        chunk = raw[i:i + SIZE]
        rec = struct.unpack(FMT, chunk)
        if rec[1] != VERSION or crc16_ccitt(chunk[:-2]) != rec[-1]:
            skipped += 1
            i += 2
            continue
        rows.append(rec)
        i += SIZE
    if not rows:
        return {}, skipped
    a = np.array(rows, dtype=float)
    cols = {"state": a[:, 2], "mode": a[:, 3], "stop": a[:, 4], "rc_lq": a[:, 5],
            "flags": a[:, 6], "t": (a[:, 7] - a[0, 7]) * 1e-6}
    for k, name in enumerate(STATE_NAMES):
        cols[name] = a[:, 8 + k]
    for k in range(4):
        cols[f"vane{k + 1}"] = a[:, 21 + k]
    cols["omega_cmd"] = a[:, 25]
    for k, name in enumerate(("sp_x", "sp_y", "sp_z", "sp_yaw")):
        cols[name] = a[:, 26 + k]
    cols["range"], cols["vbat"], cols["throttle"] = a[:, 30], a[:, 31], a[:, 32]
    for k, name in enumerate(("stick_roll", "stick_pitch", "stick_thr", "stick_yaw")):
        cols[name] = a[:, 33 + k]
    cols["loop_us"] = a[:, 37]
    return cols, skipped


def summary(c: dict[str, np.ndarray], skipped: int) -> str:
    if not c:
        return f"no valid records ({skipped} skipped)"
    lines = [
        f"{len(c['t'])} records over {c['t'][-1]:.1f} s ({skipped} skipped)",
        f"max height {c['z'].max():.2f} m, max tilt "
        f"{np.degrees(np.max(np.hypot(c['roll'], c['pitch']))):.1f} deg",
        f"battery {c['vbat'].max():.2f} -> {c['vbat'].min():.2f} V, "
        f"max loop time {c['loop_us'].max():.0f} us",
        "states seen: " + ", ".join(FLIGHT_STATES[int(s)] for s in np.unique(c["state"])),
        "modes seen: " + ", ".join(MODES[int(m)] for m in np.unique(c["mode"])),
    ]
    return "\n".join(lines)


def plot(c: dict[str, np.ndarray], path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = c["t"]
    fig, ax = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
    ax[0].plot(t, c["z"], label="height")
    ax[0].plot(t, c["sp_z"], "--", label="setpoint")
    ax[0].plot(t, c["range"], lw=0.6, alpha=0.6, label="raw range")
    ax[0].set_ylabel("m")
    for name in ("roll", "pitch", "yaw"):
        ax[1].plot(t, np.degrees(c[name]), label=name)
    ax[1].set_ylabel("deg")
    for k in range(4):
        ax[2].plot(t, np.degrees(c[f"vane{k + 1}"]), lw=0.8, label=f"vane {k + 1}")
    ax[2].set_ylabel("vane deg")
    ax[3].plot(t, c["throttle"], label="throttle")
    ax[3].plot(t, c["vbat"] / 16.8, label="battery / 16.8 V")
    ax[3].set_ylabel("0..1")
    ax[3].set_xlabel("time [s]")
    for a in ax:
        a.legend(loc="upper right", fontsize=8, ncol=4)
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=110)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("log", type=Path)
    ap.add_argument("--csv", type=Path)
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args(argv)
    c, skipped = decode(args.log.read_bytes())
    print(summary(c, skipped))
    if not c:
        return 1
    if args.csv:
        names = list(c)
        np.savetxt(args.csv, np.column_stack([c[n] for n in names]), delimiter=",",
                   header=",".join(names), comments="", fmt="%.6g")
        print(f"wrote {args.csv}")
    if not args.no_plot:
        out = args.log.with_suffix(".png")
        plot(c, out)
        print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
