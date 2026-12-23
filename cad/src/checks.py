"""Fit checks: interference between parts, at neutral and full vane deflection,
plus the clearance numbers the design constraints ask for."""

from __future__ import annotations

import itertools

import assembly
from dims import D

# Parts that are meant to touch or nest (bolted joints, parts on their mounts).
EXPECTED = {
    frozenset(p) for p in [
        ("duct", "motor_hub"), ("motor_hub", "motor_hub_top"), ("motor_hub_top", "motor_upper"),
        ("motor_hub", "motor_lower"), ("esc_4in1", "motor_hub"),
        ("motor_upper", "prop_upper"), ("motor_lower", "prop_lower"),
        ("pod_shell", "pod_bowl"),
        ("core_plate", "avionics_box"), ("core_plate", "battery"), ("core_plate", "tether_eye"),
        ("avionics_box", "tether_eye"), ("pod_dome", "tether_eye"),
        ("avionics_box", "teensy41"), ("avionics_box", "receiver_bec"),
    ]
}


def _expected(a: str, b: str) -> bool:
    if frozenset((a, b)) in EXPECTED:
        return True
    pa, pb = a.split("_")[0], b.split("_")[0]
    pair = {pa, pb}
    same_station = a.split("_")[-1] == b.split("_")[-1]
    if pair == {"duct", "servo"} or pair == {"duct", "leg"} or pair == {"duct", "pylon"}:
        return True
    if pair == {"vane", "servo"} and same_station:
        return True  # horn bolts to the vane stub
    if pair == {"vane", "duct"}:
        return False
    if pair == {"sensor", "range"}:
        return True
    if pair == {"leg", "sensor"} and a.endswith("_1") or b.endswith("_1") and pair == {"leg", "sensor"}:
        return True
    if pair == {"pylon", "pod"}:
        return True
    return False


def interferences(deflect_deg: float, min_mm3: float = 1.0):
    items = assembly.build(vane_deflect_deg=deflect_deg)
    shapes = {it.name: it.shape.val() for it in items}
    bbs = {n: s.BoundingBox() for n, s in shapes.items()}
    hits = []
    for a, b in itertools.combinations(shapes, 2):
        A, B = bbs[a], bbs[b]
        if (A.xmax < B.xmin or B.xmax < A.xmin or A.ymax < B.ymin or B.ymax < A.ymin
                or A.zmax < B.zmin or B.zmax < A.zmin):
            continue
        if _expected(a, b):
            continue
        v = shapes[a].intersect(shapes[b]).Volume()
        if v > min_mm3:
            hits.append((a, b, v))
    return hits


# All four vanes together, and neighbours in opposite directions (worst case
# near the centre, where the inner tips are closest).
DEFLECTION_CASES = (0.0, 25.0, -25.0, (25.0, -25.0, 25.0, -25.0))


def clearances() -> list[tuple[str, float, str, str]]:
    d = D
    return [
        ("prop tip gap per side", d.tip_gap, "mm", ">= 1.5 (HARD)"),
        ("prop-to-prop spacing", d.z_prop_high - d.z_prop_low, "mm", ">= 20"),
        ("lower prop to vane leading edge", d.z_prop_low - d.z_vane_le, "mm", ">= 10"),
        ("vane tip to duct wall", d.duct_r - d.vane_r_out, "mm", "> 0"),
        ("vane trailing edge above floor", d.z_vane_te, "mm", ">= 30"),
        ("flow sensor above floor", d.z_sensor, "mm", ">= 80 (HARD)"),
        ("pod tail tip above inlet lip", d.z_pod_tip - d.z_lip_top, "mm", "> 0"),
        ("inlet curtain area / duct area",
         3.14159 * d.duct_id * (d.z_pod_band_bot - d.z_lip_top)
         / (3.14159 * d.duct_r ** 2), "-", ">= 1.5"),
    ]


if __name__ == "__main__":
    import sys

    total = 0
    for name, v, unit, req in clearances():
        print(f"{name:34s}{v:8.1f} {unit:3s} {req}")
    for deflect in DEFLECTION_CASES:
        hits = interferences(deflect)
        total += len(hits)
        print(f"vanes at {deflect}: {len(hits)} unexpected interference(s)")
        for a, b, v in hits:
            print(f"   {a} x {b}: {v:.1f} mm3")
    if "--strict" in sys.argv and total:
        raise SystemExit(1)
