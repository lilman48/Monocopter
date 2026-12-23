"""Printability check: in each part's print orientation, find downward-facing
surfaces steeper than the overhang limit that don't sit on the bed.

    cd cad/src && python printcheck.py            # report
    cd cad/src && python printcheck.py --strict   # exit 1 if a part needs supports
                                                  # that its print plan doesn't allow

Faces flagged here are either overhangs that need supports or short bridges.
Each part in PRINT_PLAN says how much supported/bridged area it is allowed
(e.g. hole tops and small bridges); anything above that is a failure.
"""

from __future__ import annotations

import math
import sys

import numpy as np

import assembly
from build import PRINT_PLAN, place_for_print

OVERHANG_LIMIT_DEG = 55.0   # steeper than this (from vertical) needs support (PETG, fan on)
BED_TOL_MM = 0.3


def overhang_area(shape, tol=0.2):
    verts, tris = shape.val().tessellate(tol, 0.2)
    P = np.array([(v.x, v.y, v.z) for v in verts])
    T = np.array(tris)
    a, b, c = P[T[:, 0]], P[T[:, 1]], P[T[:, 2]]
    n = np.cross(b - a, c - a)
    area = 0.5 * np.linalg.norm(n, axis=1)
    nz = n[:, 2] / np.maximum(2 * area, 1e-12)
    zmin = P[:, 2].min()
    zc = (a[:, 2] + b[:, 2] + c[:, 2]) / 3
    limit = -math.sin(math.radians(OVERHANG_LIMIT_DEG))
    bad = (nz < limit) & (zc > zmin + BED_TOL_MM)
    worst = np.unique(np.round(zc[bad] - zmin, 0)) if bad.any() else []
    return float(area[bad].sum()), worst


def main() -> int:
    items = {it.name: it for it in assembly.build()}
    failed = False
    print(f"{'part':28s}{'overhang mm2':>13s}{'allowed':>9s}  heights (mm above bed)")
    for name, plan in PRINT_PLAN.items():
        placed = place_for_print(items[name].shape, plan.rx, plan.ry, name)
        area, zs = overhang_area(placed)
        ok = area <= plan.allowed_overhang_mm2
        failed |= not ok
        zs_txt = ", ".join(f"{z:.0f}" for z in list(zs)[:8]) + (" ..." if len(zs) > 8 else "")
        print(f"{name:28s}{area:13.0f}{plan.allowed_overhang_mm2:9.0f}  "
              f"{'OK ' if ok else 'BAD'} {zs_txt}")
    if "--strict" in sys.argv and failed:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
